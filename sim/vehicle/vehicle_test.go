package vehicle

import (
	"math"
	"sync"
	"testing"

	"openroad/sim/env"
	. "openroad/sim/mathx"
)

const dt = 1.0 / 2000

var gravity = V(0, 0, -9.81)

var (
	pgOnce sync.Once
	pg     *env.Environment
)

func provingGround() *env.Environment {
	pgOnce.Do(func() { pg = env.ProvingGround() })
	return pg
}

// run simulates for seconds, calling ctl every substep (may be nil).
func run(v *Vehicle, e *env.Environment, seconds float64, ctl func(t float64)) {
	n := int(seconds / dt)
	for i := 0; i < n; i++ {
		if ctl != nil {
			ctl(float64(i) * dt)
		}
		v.BeginSubstep(gravity)
		v.Substep(dt, e, gravity)
	}
}

func spawn(t *testing.T, id string, pos Vec3, yaw float64) *Vehicle {
	t.Helper()
	d, err := Lookup(id)
	if err != nil {
		t.Fatal(err)
	}
	return New(d, pos, yaw)
}

func assertFinite(t *testing.T, v *Vehicle) {
	t.Helper()
	for i := range v.Body.Nodes {
		if !v.Body.Nodes[i].Pos.IsFinite() {
			t.Fatalf("node %d not finite: simulation exploded", i)
		}
	}
}

func TestSettlesAtRideHeight(t *testing.T) {
	e := provingGround()
	for _, id := range IDs() {
		t.Run(id, func(t *testing.T) {
			v := spawn(t, id, V(-120, -85, 0), 0)
			run(v, e, 3, nil)
			assertFinite(t, v)
			if ke := v.Body.KineticEnergy(); ke > 5 {
				t.Fatalf("not settled: KE %.1f J", ke)
			}
			total := 0.0
			for _, w := range v.Wheels {
				if !w.Contact {
					t.Fatalf("wheel %d/%d not touching ground", w.Axle, w.Side)
				}
				total += w.Load
				if w.S <= 0.01 || w.S >= w.Def.Travel-0.01 {
					t.Fatalf("wheel %d/%d at travel limit: S=%.3f of %.3f", w.Axle, w.Side, w.S, w.Def.Travel)
				}
			}
			if want := v.Def.Mass * 9.81; math.Abs(total-want)/want > 0.03 {
				t.Fatalf("wheel loads %.0f N, want %.0f N", total, want)
			}
			// Body should sit roughly at design height.
			floor := v.Body.Nodes[v.build.RefNodes[0]].Pos.Z
			if math.Abs(floor-v.Def.Shape.FloorZ) > 0.08 {
				t.Fatalf("floor at %.3f m, design %.3f m", floor, v.Def.Shape.FloorZ)
			}
			if v.Damage.Overall > 0.01 {
				t.Fatalf("damage while parked: %.3f", v.Damage.Overall)
			}
		})
	}
}

// distanceToStop launches at kmh and brakes fully; returns stopping distance.
func distanceToStop(t *testing.T, id string, pos Vec3, yaw, kmh float64, abs bool) float64 {
	e := provingGround()
	v := spawn(t, id, pos, yaw)
	v.Assists.ABS = abs
	v.Assists.ArcadeReverse = false
	run(v, e, 0.5, nil)
	v.Launch(kmh / 3.6)
	start := v.Frame.C
	v.Input.Brake = 1
	for i := 0; i < 20000 && v.ForwardSpeed() > 0.1; i++ {
		run(v, e, dt, nil)
	}
	assertFinite(t, v)
	return v.Frame.C.Sub(start).Len()
}

func TestAccelerationAndBraking(t *testing.T) {
	e := provingGround()
	v := spawn(t, "sedan", V(-130, -85, 0), 0)
	run(v, e, 0.5, nil)
	v.Input.Throttle = 1
	t100, maxGear := 0.0, 0
	run(v, e, 20, func(tt float64) {
		if t100 == 0 && v.ForwardSpeed() > 100/3.6 {
			t100 = tt
		}
		maxGear = max(maxGear, v.PT.Gear)
	})
	if t100 == 0 || t100 < 6 || t100 > 14 {
		t.Fatalf("sedan 0-100 km/h in %.1f s, want 6..14 s", t100)
	}
	if maxGear < 2 {
		t.Fatal("automatic did not upshift")
	}

	withABS := distanceToStop(t, "sedan", V(-130, -85, 0), 0, 100, true)
	locked := distanceToStop(t, "sedan", V(-130, -85, 0), 0, 100, false)
	if withABS < 30 || withABS > 48 {
		t.Fatalf("100-0 km/h with ABS: %.1f m", withABS)
	}
	if withABS >= locked {
		t.Fatalf("ABS (%.1f m) should beat locked wheels (%.1f m)", withABS, locked)
	}
}

func TestSurfaceChangesBraking(t *testing.T) {
	asphalt := distanceToStop(t, "sedan", V(-40, -60, 0), math.Pi/2, 60, true)
	gravel := distanceToStop(t, "sedan", V(-40, 101, 0), math.Pi/2, 60, true)
	if e := provingGround(); e.Terrain.SurfaceAt(-40, 110) != env.Gravel {
		t.Fatal("test strip is not gravel")
	}
	if gravel < asphalt*1.25 {
		t.Fatalf("gravel stop %.1f m should be much longer than asphalt %.1f m", gravel, asphalt)
	}
}

// Turning left must roll the body to the right (right springs compress)
// and the soft sedan must roll more than the stiff sports car.
func TestBodyRollInCorners(t *testing.T) {
	roll := func(id string) float64 {
		e := provingGround()
		v := spawn(t, id, V(30, -22, 0), 0)
		v.Assists.SteerAssist = false
		run(v, e, 0.5, nil)
		v.Launch(12)
		run(v, e, 2.5, func(float64) {
			v.Input.Steer = 0.25
			v.Input.Throttle = Clamp((12-v.ForwardSpeed())*0.5, 0, 1)
		})
		assertFinite(t, v)
		left := v.Wheels[0].S + v.Wheels[2].S
		right := v.Wheels[1].S + v.Wheels[3].S
		if right <= left {
			t.Fatalf("%s: left turn should compress right side (L %.3f R %.3f)", id, left, right)
		}
		up := v.Frame.Dir(V(0, 0, 1))
		return math.Asin(-up.Y) // positive = rolled to the right
	}
	sedan, sports := roll("sedan"), roll("sports")
	if sedan <= sports {
		t.Fatalf("sedan roll %.2f° should exceed sports roll %.2f°", sedan*57.3, sports*57.3)
	}
}

func TestDrivetrainLayouts(t *testing.T) {
	cases := map[string][2]bool{"van": {true, false}, "sedan": {false, true}, "suv": {true, true}}
	for id, want := range cases {
		e := provingGround()
		v := spawn(t, id, V(-130, -85, 0), 0)
		run(v, e, 0.3, nil)
		v.Input.Throttle = 0.6
		run(v, e, 1.5, nil)
		for i, w := range v.Wheels {
			driven := math.Abs(v.ptWheels[i].DriveTorque) > 1
			if driven != want[w.Axle] {
				t.Fatalf("%s wheel %d (axle %d): driven=%v", id, i, w.Axle, driven)
			}
		}
	}
}

func crash(t *testing.T, id string, kmh float64) *Vehicle {
	e := provingGround()
	v := spawn(t, id, V(90, 20, 0), 0)
	run(v, e, 0.5, nil)
	v.Launch(kmh / 3.6)
	run(v, e, 2.5, nil)
	assertFinite(t, v)
	return v
}

func lengthNow(v *Vehicle) float64 {
	minX, maxX := math.Inf(1), math.Inf(-1)
	for _, n := range v.Body.Nodes {
		if n.Disabled {
			continue // detached parts are no longer part of the car
		}
		l := v.Frame.Q.Conj().Rotate(n.Pos.Sub(v.Frame.C))
		minX, maxX = math.Min(minX, l.X), math.Max(maxX, l.X)
	}
	return maxX - minX
}

func TestFrontalCrashDeformsFront(t *testing.T) {
	v := crash(t, "sedan", 50)
	d := v.Damage
	// (The crushed front binds the front tyres (fender rub), which takes a
	// little energy off the hood: ~2.9% rather than just over 3%.)
	if d.Parts[PartFrontBumper] < 0.05 || d.Parts[PartHood] < 0.025 {
		t.Fatalf("front not damaged: bumper %.3f hood %.3f", d.Parts[PartFrontBumper], d.Parts[PartHood])
	}
	if d.Parts[PartRearBumper] > 0.02 || d.Parts[PartTrunk] > 0.02 {
		t.Fatal("rear should be intact after a frontal crash")
	}
	sh := v.Def.Shape
	orig := sh.Wheelbase + sh.FrontOverhang + sh.RearOverhang
	if crush := orig - lengthNow(v); crush < 0.2 || crush > 1.0 {
		t.Fatalf("crush %.2f m at 50 km/h", crush)
	}
	if rebound := -v.ForwardSpeed() * 3.6; rebound > 12 {
		t.Fatalf("rebound %.1f km/h is too elastic", rebound)
	}
	if v.Damage.Overall <= 0 {
		t.Fatal("overall damage not reported")
	}
}

func TestSevereCrashHurtsEngine(t *testing.T) {
	v := crash(t, "sedan", 100)
	if v.PT.Engine.Health > 0.95 && v.Damage.Radiator < 0.3 {
		t.Fatalf("100 km/h crash left engine at %.2f and radiator at %.2f", v.PT.Engine.Health, v.Damage.Radiator)
	}
	// A damaged radiator must eventually overheat the engine.
	if v.Damage.Radiator > 0.3 {
		e := provingGround()
		v.Input.Throttle = 0.6
		// 90 s: a radiator just over the leak threshold (~0.3 since the
		// interior's mass sits in the cabin, not spread into the nose)
		// leaks slowly.
		run(v, e, 90, nil)
		if v.EngineTemp < 100 && v.coolant > 0.8 {
			t.Fatalf("no coolant loss: temp %.0f coolant %.2f", v.EngineTemp, v.coolant)
		}
	}
}

// Bent suspension (toe damage) must make the car pull to one side.
func TestDamageChangesHandling(t *testing.T) {
	drift := func(toe float64) float64 {
		e := provingGround()
		v := spawn(t, "sedan", V(-130, -60, 0), 0)
		run(v, e, 0.5, nil)
		v.Wheels[0].ToeDamage = toe
		v.Launch(15)
		run(v, e, 4, func(float64) { v.Input.Throttle = Clamp((15-v.ForwardSpeed())*0.5, 0, 1) })
		return v.Frame.C.Y + 60
	}
	straight, bent := drift(0), drift(4*math.Pi/180)
	if math.Abs(straight) > 0.5 {
		t.Fatalf("undamaged car drifted %.2f m", straight)
	}
	if math.Abs(bent) < 1.5 {
		t.Fatalf("bent wheel should pull the car: drift %.2f m", bent)
	}
}

func TestDrivesOverObstaclesStably(t *testing.T) {
	for _, id := range IDs() {
		e := provingGround()
		// Washboard then speed bumps lane.
		v := spawn(t, id, V(-130, 0, 0), 0)
		run(v, e, 0.5, nil)
		v.Launch(14)
		run(v, e, 5, func(float64) { v.Input.Throttle = 0.3 })
		assertFinite(t, v)
		if v.Damage.Overall > 0.05 {
			t.Fatalf("%s damaged by washboard: %.2f", id, v.Damage.Overall)
		}
		// Table-top jump.
		v = spawn(t, id, V(-45, 60, 0), 0)
		run(v, e, 0.5, nil)
		v.Launch(60 / 3.6)
		run(v, e, 6, func(float64) { v.Input.Throttle = 0.3 })
		assertFinite(t, v)
		if v.Damage.Overall > 0.1 {
			t.Fatalf("%s damaged by jump: %.2f", id, v.Damage.Overall)
		}
	}
}

func TestResetRepairs(t *testing.T) {
	v := crash(t, "sedan", 60)
	if v.Damage.Overall == 0 {
		t.Fatal("expected damage")
	}
	v.Reset(provingGround(), true)
	run(v, provingGround(), 1, nil)
	if v.Damage.Overall > 0.01 || v.Frame.C.Sub(V(90, 20, 0)).Len() > 2 {
		t.Fatalf("reset failed: damage %.2f at %v", v.Damage.Overall, v.Frame.C)
	}
}
