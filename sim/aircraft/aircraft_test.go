package aircraft

import (
	"math"
	"testing"

	"openroad/sim/env"
	. "openroad/sim/mathx"
)

func openWorld(t *testing.T) *env.Environment {
	t.Helper()
	e, err := env.Build("open_world")
	if err != nil {
		t.Fatal(err)
	}
	return e
}

// A full flight: take off from the airstrip heading east, climb, bank round
// through 180°, line up with the runway again, glide down, flare, land and
// brake to a stop, with nothing broken.
func TestTakeOffTurnAndLand(t *testing.T) {
	e := openWorld(t)
	pos, yaw, ok := RunwayFor(e)
	if !ok {
		t.Fatal("no runway on the open world")
	}
	p := New(e, pos, yaw)
	phase, tm := "roll", 0.0
	var tookOff, peak, turned, touch float64
	lineY := pos.Y
	heading := func() float64 { f := p.Forward(); return math.Atan2(f.Y, f.X) }
	pitch := func() float64 { return math.Asin(Clamp(p.Forward().Z, -1, 1)) }
	bank := func() float64 { // + right wing down
		l := p.Rot.Rotate(V(0, 1, 0))
		return math.Asin(Clamp(l.Z, -1, 1))
	}
	hold := func(wantPitch, wantBank float64) {
		p.In.Elevator = Clamp((wantPitch-pitch())*4+p.W.Y*0.8, -1, 1)
		p.In.Aileron = Clamp((wantBank-bank())*3-p.W.X*0.6, -1, 1)
		p.In.Rudder = Clamp(-math.Asin(Clamp(p.Rot.Conj().Rotate(p.Vel).Y/math.Max(p.Airspeed(), 1), -1, 1))*3, -1, 1)
	}
	// steer banks towards a heading (rad).
	steer := func(want float64) float64 {
		return -Clamp(math.Remainder(want-heading(), 2*math.Pi)*1.5, -0.7, 0.7)
	}
	// track flies along y = lineY heading east (dir 0) or west (dir π).
	track := func(dir float64) float64 {
		off := p.Pos.Y - lineY
		if dir == 0 {
			return steer(-Clamp(off*0.01, -0.7, 0.7))
		}
		return steer(math.Pi + Clamp(off*0.01, -0.7, 0.7))
	}
	// climbFor holds a vertical speed by pitch.
	climbFor := func(vz, base, wantBank float64) { hold(base+Clamp((vz-p.Vel.Z)*0.04, -0.15, 0.15), wantBank) }
	for ; tm < 500 && phase != "stopped"; tm += 0.02 {
		alt := p.Altitude(e)
		switch phase {
		case "roll": // full power, keep straight, rotate at 31 m/s
			p.In.Throttle = 1
			p.In.Rudder = Clamp(math.Remainder(heading()-yaw, 2*math.Pi)*4, -1, 1)
			if p.Airspeed() > 31 {
				p.In.Elevator = 0.35
			}
			if !p.OnGround && alt > 3 {
				phase, tookOff = "climb", tm
			}
		case "climb":
			p.In.Throttle = 1
			hold(0.14, track(0))
			if alt > 40 {
				phase = "turn"
			}
		case "turn": // round to the west
			p.In.Throttle = 0.7
			climbFor(Clamp((40-alt)*0.2, -2, 2), 0.06, -0.8)
			turned = math.Abs(math.Remainder(heading()-yaw, 2*math.Pi))
			if turned > 2.6 {
				phase = "final"
			}
		case "final": // back down the runway line the other way
			p.In.Throttle = 0.2
			// A 4° glide path to a touchdown point just past the river, at the runway's east end.
			want := math.Max(p.Pos.X+40, 0) * 0.07
			if math.Abs(p.Pos.Y-lineY) > 40 {
				want = math.Max(want, 30) // line up first
			}
			climbFor(Clamp(-p.Airspeed()*0.07+(want-alt)*0.3, -4, 1.5), 0.06, track(math.Pi))
			if alt < 5 {
				phase = "flare"
			}
		case "flare":
			p.In.Throttle = 0
			climbFor(-0.6, 0.05, track(math.Pi)*0.5)
			if p.OnGround {
				phase, touch = "brake", p.Pos.X
			}
		case "brake":
			p.In.Throttle, p.In.Elevator, p.In.Aileron, p.In.Brake = 0, 0, 0, 1
			p.In.Rudder = Clamp(math.Remainder(heading()-yaw-math.Pi, 2*math.Pi)*4, -1, 1)
			if p.Airspeed() < 0.3 {
				phase = "stopped"
			}
		}
		peak = math.Max(peak, alt)
		p.Step(0.02, e)
		if p.Crashed {
			t.Fatalf("crashed in phase %s at %.0f s: %s (alt %.1f m, at %.0f; touched down at x=%.0f)", phase, tm, p.Why, alt, p.Pos, touch)
		}
	}
	t.Logf("took off at %.1f s, peak %.0f m, turned %.0f°, touched down at x=%.0f, %s at %.0f s (x=%.0f)",
		tookOff, peak, turned*180/math.Pi, touch, phase, tm, p.Pos.X)
	if phase != "stopped" || tookOff == 0 || peak < 40 || turned < 2.6 {
		t.Fatalf("flight incomplete: phase %s, peak %.0f m, turned %.0f°", phase, peak, turned*180/math.Pi)
	}
}

// Flying into the ground wrecks the plane; it doesn't bounce through.
func TestCrashIntoGround(t *testing.T) {
	e := openWorld(t)
	pos, yaw, _ := RunwayFor(e)
	p := New(e, pos, yaw)
	p.SetState(p.Pos.Add(V(0, 0, 60)), p.Rot, p.Forward().Scale(40).Add(V(0, 0, -25)))
	for i := 0; i < 1000 && !p.Crashed; i++ {
		p.Step(0.02, e)
	}
	if !p.Crashed {
		t.Fatal("diving into the ground did not wreck the plane")
	}
	t.Logf("wrecked: %s", p.Why)
}

// Flying off the map turns the plane back rather than into the invisible
// wall that stops the cars.
func TestEdgeTurnsBack(t *testing.T) {
	e := openWorld(t)
	_, _, mx, my := e.Terrain.Bounds()
	p := New(e, V(mx-300, 0, 0), 0)
	p.SetState(V(mx-300, 0, e.Ground(V(mx-300, 0, 500)).Point.Z+150), p.Rot, V(45, 0, 0))
	p.In.Throttle = 0.7
	for i := 0; i < 600 && !p.Crashed; i++ {
		p.Step(0.02, e)
	}
	if p.Crashed {
		t.Fatalf("crashed at the edge: %s", p.Why)
	}
	if p.Forward().X > 0 || p.Pos.X > mx || p.Pos.Y > my {
		t.Fatalf("not turned back: forward %v at %v", p.Forward(), p.Pos)
	}
}

// Every map with a runway lets the plane get airborne at full power with
// the stick held back, without hitting anything in the first 30 s.
func TestRunwaysTakeOff(t *testing.T) {
	for _, name := range env.MapNames {
		e, err := env.Build(name)
		if err != nil {
			t.Fatal(err)
		}
		pos, yaw, ok := RunwayFor(e)
		if !ok {
			t.Logf("%-18s no runway", name)
			continue
		}
		p := New(e, pos, yaw)
		peak := 0.0
		for i := 0; i < 1500 && !p.Crashed; i++ {
			p.In.Throttle = 1
			if p.Airspeed() > 31 {
				p.In.Elevator = 0.3
			}
			if !p.OnGround { // climb out wings level
				l := p.Rot.Rotate(V(0, 1, 0))
				p.In.Aileron = Clamp(-l.Z*3-p.W.X*0.6, -1, 1)
				p.In.Elevator = Clamp((0.15-math.Asin(Clamp(p.Forward().Z, -1, 1)))*4+p.W.Y*0.8, -1, 1)
			}
			p.Step(0.02, e)
			peak = math.Max(peak, p.Altitude(e))
		}
		t.Logf("%-18s runway at %.0f yaw %.2f: peak %.0f m, crashed %v %s", name, pos, yaw, peak, p.Crashed, p.Why)
		if peak < 5 {
			t.Errorf("%s: the plane didn't get airborne (%s)", name, p.Why)
		}
	}
}

// dropped puts a plane over the open airstrip at height h above its
// wheels, rolled by roll (rad, + right wing down), falling at vz with
// forward speed vx, and lets it hit.
func dropped(t *testing.T, e *env.Environment, h, roll, vx, vz float64) *Plane {
	pos, yaw, _ := RunwayFor(e)
	p := New(e, pos, yaw)
	q := QuatFromYaw(yaw).Mul(QuatFromAxisAngle(V(1, 0, 0), roll))
	p.SetState(p.Pos.Add(V(0, 0, h)), q, p.Forward().Scale(vx).Add(V(0, 0, vz)))
	for i := 0; i < 150; i++ {
		p.Step(0.02, e)
	}
	return p
}

// The airframe is a soft body: the harder the impact, the more the
// structure bends and breaks. A drop onto the wheels at a normal sink rate
// leaves it intact; a heavy one breaks the landing gear; a flat belly
// impact crushes the structure.
func TestDamageFollowsImpact(t *testing.T) {
	e := openWorld(t)
	work := func(p *Plane) float64 {
		s := 0.0
		for _, w := range p.Body.PartWork {
			s += w
		}
		return s
	}
	soft := dropped(t, e, 0.5, 0, 30, -2)
	hard := dropped(t, e, 1, 0, 30, -8)
	belly := dropped(t, e, 1, 0, 20, -16)
	t.Logf("plastic work: soft %.0f J, hard %.0f J, belly %.0f J; gear after the hard one %.2f/%.2f/%.2f; belly: %v %s",
		work(soft), work(hard), work(belly), hard.Health[PartGearNose], hard.Health[PartGearL], hard.Health[PartGearR], belly.Crashed, belly.Why)
	if soft.Crashed || soft.Damage() > 0.02 {
		t.Fatalf("a normal landing damaged the plane: %.3f %s", soft.Damage(), soft.Why)
	}
	if !(work(soft) < work(hard) && work(hard) < work(belly)) {
		t.Fatal("damage should grow with the force of the impact")
	}
	if g := math.Min(hard.Health[PartGearL], hard.Health[PartGearR]); g > 0.9 {
		t.Fatalf("an 8 m/s drop should damage the main gear (%.2f)", g)
	}
	if !belly.Crashed {
		t.Fatal("a 16 m/s belly impact should wreck the plane")
	}
}

// Catching a wing tip on the ground bends and breaks that wing, not the
// other one, and a plane missing part of a wing rolls towards it.
func TestWingStrike(t *testing.T) {
	e := openWorld(t)
	p := dropped(t, e, 2.5, 1.0, 35, -3) // right wing down
	l, r := p.Health[PartWingL], p.Health[PartWingR]
	t.Logf("wing strike: left %.2f right %.2f, %v %s", l, r, p.Crashed, p.Why)
	if r >= l || r > 0.9 {
		t.Fatalf("the right wing hit first and should be the damaged one (left %.2f, right %.2f)", l, r)
	}
	// In the air: a damaged left wing rolls the plane left.
	pos, yaw, _ := RunwayFor(e)
	f := New(e, pos, yaw)
	f.SetState(f.Pos.Add(V(0, 0, 300)), f.Rot, f.Forward().Scale(40))
	f.Health[PartWingL] = 0.6
	f.In.Throttle = 0.7
	for i := 0; i < 50; i++ {
		f.Step(0.02, e)
	}
	if bank := math.Asin(Clamp(f.Rot.Rotate(V(0, 1, 0)).Z, -1, 1)); bank > -0.05 {
		t.Fatalf("a weak left wing should roll the plane left (bank %.2f)", bank)
	}
}

// The air-traffic airliner is the same kind of soft body and flies.
func TestHeronFlies(t *testing.T) {
	e := openWorld(t)
	pos, yaw, _ := RunwayFor(e)
	p := NewOf(Heron, e, pos, yaw)
	p.SetState(p.Pos.Add(V(0, 0, 400)), p.Rot, p.Forward().Scale(95))
	p.In.Throttle = 0.75
	z0 := p.Pos.Z
	for i := 0; i < 500; i++ { // 10 s, wings level by itself
		l := p.Rot.Rotate(V(0, 1, 0))
		p.In.Aileron = Clamp(-l.Z*3-p.W.X*0.6, -1, 1)
		p.In.Elevator = Clamp((0.03-math.Asin(Clamp(p.Forward().Z, -1, 1)))*4+p.W.Y*0.8, -1, 1)
		p.Step(0.02, e)
	}
	t.Logf("Heron: %.0f m/s, height change %.0f m, damage %.3f", p.Airspeed(), p.Pos.Z-z0, p.Damage())
	if p.Crashed || p.Damage() > 0.02 || math.Abs(p.Pos.Z-z0) > 80 || p.Airspeed() < 60 {
		t.Fatal("the Heron should cruise")
	}
}
