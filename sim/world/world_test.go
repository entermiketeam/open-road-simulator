package world

import (
	"math"
	"testing"

	. "openroad/sim/mathx"
	"openroad/sim/ragdoll"
	"openroad/sim/vehicle"
)

func mustWorld(t *testing.T) *World {
	t.Helper()
	w, err := New("proving_ground")
	if err != nil {
		t.Fatal(err)
	}
	return w
}

func TestSpawnStepRemove(t *testing.T) {
	w := mustWorld(t)
	id, err := w.Spawn("sedan", "start")
	if err != nil {
		t.Fatal(err)
	}
	if _, err := w.Spawn("nope", "start"); err == nil {
		t.Fatal("unknown vehicle should fail")
	}
	w.Step(1.0 / 60)
	if w.LastSubsteps < 33 || w.LastSubsteps > 34 {
		t.Fatalf("substeps per 60 Hz frame: %d", w.LastSubsteps)
	}
	w.Step(10) // huge frame: must be capped
	if w.LastSubsteps != w.MaxSteps {
		t.Fatalf("substeps not capped: %d", w.LastSubsteps)
	}
	if !w.Remove(id) || w.Vehicle(id) != nil {
		t.Fatal("remove failed")
	}
}

// Head-on collision between two vehicles: both get damaged, the heavier
// pickup pushes the sedan backwards, and momentum is roughly conserved.
func TestVehicleToVehicleCrash(t *testing.T) {
	w := mustWorld(t)
	a, _ := w.SpawnAt("sedan", V(0, 0, 0), 0)
	b, _ := w.SpawnAt("pickup", V(14, 0, 0), math.Pi)
	for i := 0; i < 30; i++ {
		w.Step(0.01)
	}
	va, vb := w.Vehicle(a), w.Vehicle(b)
	va.Launch(12)
	vb.Launch(12)
	p0 := va.Body.AverageVelocity().Scale(va.Body.TotalMass()).Add(vb.Body.AverageVelocity().Scale(vb.Body.TotalMass()))
	for i := 0; i < 200; i++ {
		w.Step(0.01)
	}
	if va.Damage.Parts[vehicle.PartFrontBumper] < 0.05 || vb.Damage.Parts[vehicle.PartFrontBumper] < 0.05 {
		t.Fatalf("both fronts should be damaged: %.2f %.2f",
			va.Damage.Parts[vehicle.PartFrontBumper], vb.Damage.Parts[vehicle.PartFrontBumper])
	}
	if va.Frame.C.X > 4.3 {
		t.Fatalf("lighter sedan should be pushed back from the impact point, x=%.2f", va.Frame.C.X)
	}
	if len(w.Debris()) == 0 {
		t.Fatal("an 86 km/h head-on crash should shed parts")
	}
	// Bodies must not interpenetrate: sedan front behind pickup front.
	if va.Frame.C.X > vb.Frame.C.X-3 {
		t.Fatalf("vehicles passed through each other: %.2f vs %.2f", va.Frame.C.X, vb.Frame.C.X)
	}
	// Momentum: only ground friction acts externally, over ~2 s.
	p1 := va.Body.AverageVelocity().Scale(va.Body.TotalMass()).Add(vb.Body.AverageVelocity().Scale(vb.Body.TotalMass()))
	for _, d := range w.Debris() { // parts that flew off carry momentum too
		p1 = p1.Add(d.Body.AverageVelocity().Scale(d.Body.TotalMass()))
	}
	if p1.X < p0.X*1.1 || p1.X > -p0.X*0.2 { // friction may stop the wreck; nothing may create momentum
		t.Fatalf("momentum before %.0f after %.0f", p0.X, p1.X)
	}
}

// Vehicles far apart run in separate islands (parallel goroutines); the
// result must be identical to simulating one vehicle alone.
func TestIslandsMatchSoloSimulation(t *testing.T) {
	solo := mustWorld(t)
	sid, _ := solo.SpawnAt("sports", V(-100, -60, 0), 0)
	multi := mustWorld(t)
	mid, _ := multi.SpawnAt("sports", V(-100, -60, 0), 0)
	multi.SpawnAt("van", V(50, 50, 0), 1)
	multi.SpawnAt("suv", V(-50, 60, 0), 2)
	for _, w := range []*World{solo, multi} {
		for _, id := range w.IDs() {
			w.With(id, func(v *vehicle.Vehicle) { v.Input.Throttle = 0.7; v.Input.Steer = 0.3 })
		}
	}
	for i := 0; i < 300; i++ {
		solo.Step(0.01)
		multi.Step(0.01)
	}
	if n := len(multi.islands(0.01)); n != 3 {
		t.Fatalf("expected 3 islands, got %d", n)
	}
	a, b := solo.Vehicle(sid).Frame.C, multi.Vehicle(mid).Frame.C
	if a.Sub(b).Len() > 1e-9 {
		t.Fatalf("parallel island result differs: %v vs %v", a, b)
	}
}

func TestTimeScaleAndPause(t *testing.T) {
	w := mustWorld(t)
	w.Spawn("sedan", "start")
	w.TimeScale = 0.5
	w.Step(0.01)
	if w.LastSubsteps != 10 {
		t.Fatalf("slow motion substeps %d", w.LastSubsteps)
	}
	w.Paused = true
	w.Step(0.01)
	if w.LastSubsteps != 0 {
		t.Fatal("paused world stepped")
	}
}

func TestDebrisAndDummies(t *testing.T) {
	w := mustWorld(t)
	id, _ := w.SpawnAt("sports", V(95, 20, 0), 0)
	d1 := w.SpawnDummy(V(104, 20, 0), 0)
	for i := 0; i < 30; i++ {
		w.Step(0.01)
	}
	w.Vehicle(id).Launch(70 / 3.6)
	for i := 0; i < 300; i++ { // through the dummy, into the wall
		w.Step(0.01)
	}
	ds := w.Debris()
	if len(ds) == 0 {
		t.Fatal("no debris after a 70 km/h wall crash")
	}
	for _, d := range ds {
		if !d.Body.Finite() || d.Owner != id {
			t.Fatal("bad debris")
		}
	}
	dm := w.Dummies()
	if len(dm) != 1 || dm[0].ID != d1 {
		t.Fatal("dummy missing")
	}
	if c := dm[0].Body.CenterOfMass(); c.X < 105.5 || ragdoll.Standing(dm[0].Body) || !dm[0].Body.Finite() {
		t.Fatalf("hit dummy should be thrown and knocked over, com %v", c)
	}
	// Dummy limit.
	for i := 0; i < MaxDummies+5; i++ {
		w.SpawnDummy(V(-100+float64(i)*2, -60, 0), 0)
	}
	if n := len(w.Dummies()); n != MaxDummies {
		t.Fatalf("dummy limit not enforced: %d", n)
	}
	// Resetting the car removes its debris and repairs it.
	w.Reset(id, true)
	if len(w.Debris()) != 0 {
		t.Fatal("reset should clear the vehicle's debris")
	}
	for i := 0; i < 100; i++ {
		w.Step(0.01)
	}
	if v := w.Vehicle(id); v.Damage.Overall > 0.02 || !v.Body.Finite() {
		t.Fatal("vehicle not repaired after reset")
	}
}

func TestDebrisComesToRestAndSleeps(t *testing.T) {
	w := mustWorld(t)
	id, _ := w.SpawnAt("sedan", V(90, 20, 0), 0)
	for i := 0; i < 30; i++ {
		w.Step(0.01)
	}
	w.Vehicle(id).Launch(80 / 3.6)
	for i := 0; i < 200; i++ {
		w.Step(0.01)
	}
	// The driver stops: no automatic-gearbox creep pushing the wreck into the wall.
	w.With(id, func(v *vehicle.Vehicle) { v.PT.RequestGear(0); v.Input.Handbrake = 1 })
	for i := 0; i < 800; i++ {
		w.Step(0.01)
	}
	asleep, n := 0, len(w.Debris())
	for _, d := range w.Debris() {
		if d.Asleep() {
			asleep++
		}
		if d.Body.AverageVelocity().Len() > 1 {
			t.Fatalf("%s still moving at %.2f m/s after 10 s", d.Name, d.Body.AverageVelocity().Len())
		}
	}
	if n == 0 || asleep*2 < n {
		t.Fatalf("only %d of %d debris pieces fell asleep", asleep, n)
	}
}

// Driving into the end-of-the-world barrier is detected physically; the
// map flag decides whether it counts for the achievement.
func TestWorldBoundaryIsDetected(t *testing.T) {
	for _, name := range []string{"city", "industrial"} {
		w, err := New(name)
		if err != nil {
			t.Fatal(err)
		}
		minX, _, maxX, _ := w.Env.Terrain.Bounds()
		_ = minX
		// Spawn 25 m from the east barrier, facing it.
		x := maxX - 6 - 25
		id, _ := w.SpawnAt("sedan", V(x, 0, 0), 0)
		for i := 0; i < 30; i++ {
			w.Step(0.01)
		}
		w.Vehicle(id).Launch(12)
		hit := false
		for i := 0; i < 400 && !hit; i++ {
			w.Step(0.01)
			hit = w.Vehicle(id).BoundaryHit
		}
		if !hit {
			t.Fatalf("%s: driving into the world boundary was not detected", name)
		}
		if !w.Env.Achievements {
			t.Fatalf("%s: achievements should be enabled", name)
		}
		if v := w.Vehicle(id); v.Frame.C.X > maxX-6 {
			t.Fatalf("%s: vehicle passed through the barrier", name)
		}
	}
}

func TestTestingMapHasNoAchievement(t *testing.T) {
	w := mustWorld(t)
	if w.Env.Achievements {
		t.Fatal("the original testing map must not award the boundary achievement")
	}
}

// Parked vehicles sleep (no simulation cost) and wake when driven, hit,
// grabbed or reset.
func TestParkedVehiclesSleepAndWake(t *testing.T) {
	w := mustWorld(t)
	a, _ := w.SpawnAt("sedan", V(-100, -60, 0), 0)
	b, _ := w.SpawnAt("van", V(-100, -40, 0), 0)
	w.With(b, func(v *vehicle.Vehicle) { v.Input.Handbrake = 1 })
	steps(w, 4)
	if !w.VehicleAsleep(a) || !w.VehicleAsleep(b) {
		t.Fatal("still vehicles with no driver input should fall asleep")
	}
	// Driving wakes it, and it really drives.
	for i := 0; i < 200; i++ {
		w.With(a, func(v *vehicle.Vehicle) { v.Input.Throttle = 1 })
		w.Step(0.01)
	}
	var speed float64
	w.With(a, func(v *vehicle.Vehicle) { speed = v.Frame.V.Len(); v.Input = vehicle.Input{} })
	if w.VehicleAsleep(a) || speed < 3 {
		t.Fatalf("throttle should wake and move the car (speed %.1f)", speed)
	}
	// A sleeping car is woken by being hit.
	c, _ := w.SpawnAt("pickup", V(-130, -40, 0), 0)
	w.With(c, func(v *vehicle.Vehicle) { v.Launch(12) })
	var vanMoved float64
	var start Vec3
	w.With(b, func(v *vehicle.Vehicle) { start = v.Frame.C })
	for i := 0; i < 400; i++ {
		w.With(c, func(v *vehicle.Vehicle) { v.Input.Throttle = 0.3 })
		w.Step(0.01)
	}
	w.With(b, func(v *vehicle.Vehicle) { vanMoved = v.Frame.C.Dist(start) })
	if vanMoved < 0.3 {
		t.Fatalf("the parked van should be shoved when hit (moved %.2f m)", vanMoved)
	}
}

// The ignition switch works on a parked (sleeping) car: off wakes it so
// the engine spins down, then it sleeps again; on cranks it back to idle.
func TestIgnitionWakesSleepingVehicle(t *testing.T) {
	w := mustWorld(t)
	a, _ := w.SpawnAt("sedan", V(-100, -60, 0), 0)
	steps(w, 4)
	if !w.VehicleAsleep(a) {
		t.Fatal("parked car should sleep")
	}
	rpm := func() (r float64) { w.With(a, func(v *vehicle.Vehicle) { r = v.PT.Engine.RPM() }); return }
	w.With(a, func(v *vehicle.Vehicle) { v.KeyOff = true })
	steps(w, 4)
	if r := rpm(); r > 1 {
		t.Fatalf("ignition off on a parked car: engine still at %.0f rpm", r)
	}
	if !w.VehicleAsleep(a) {
		t.Fatal("a parked car with the engine off should sleep again")
	}
	w.With(a, func(v *vehicle.Vehicle) { v.KeyOff = false })
	steps(w, 2)
	if r := rpm(); r < 500 {
		t.Fatalf("ignition on: engine should idle again, rpm %.0f", r)
	}
}
