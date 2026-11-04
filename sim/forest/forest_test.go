package forest

import (
	"math"
	"testing"

	"openroad/sim/env"
	. "openroad/sim/mathx"
	"openroad/sim/progress"
	"openroad/sim/vehicle"
	"openroad/sim/world"
)

func newMode(t *testing.T, seed int64) (*world.World, *Mode, *progress.Store) {
	t.Helper()
	w, err := world.New(MapName)
	if err != nil {
		t.Fatal(err)
	}
	prog := progress.Open("")
	m := New(w, prog, seed)
	if len(m.Cars) != 5 {
		t.Fatalf("want 5 ghost cars, got %d", len(m.Cars))
	}
	return w, m, prog
}

// run steps physics and the mode.
func run(w *world.World, m *Mode, c Ctx, seconds float64, ev *[]Event) {
	for t := 0.0; t < seconds; t += 0.02 {
		c.Dt = 0.02
		got := m.Update(c)
		if ev != nil {
			*ev = append(*ev, got...)
		}
		w.Step(0.02)
	}
}

func has(ev []Event, kind string) bool {
	for _, e := range ev {
		if e.Kind == kind {
			return true
		}
	}
	return false
}

func TestMapHasGhostCarClearings(t *testing.T) {
	e := env.ForgottenForest()
	if n := len(e.Places["ghost_car"]); n != 5 {
		t.Fatalf("%d ghost car spots", n)
	}
	for _, p := range e.Places["ghost_car"] {
		if len(e.SideContacts(p.Add(V(0, 0, 1)), 2.5, nil)) > 0 {
			t.Fatalf("ghost car spot %v is blocked", p)
		}
	}
}

func TestApproachingIsOnlyAtmosphere(t *testing.T) {
	w, m, _ := newMode(t, 1)
	g := m.Cars[0]
	var start Vec3
	w.With(g.VehicleID, func(v *vehicle.Vehicle) { start = v.Frame.C })
	// Walk around the car for 30 s: nothing may happen to it or the player.
	wk := &Walker{Pos: start.Add(V(-6, 0, 0))}
	var ev []Event
	for t := 0.0; t < 30; t += 0.02 {
		a := t * 0.2
		target := start.Add(V(4*math.Cos(a), 4*math.Sin(a), 0))
		d := target.Sub(wk.Pos)
		wk.Step(w.Env, nil, 1, 0, false, math.Atan2(d.Y, d.X), 0.02)
		ev = append(ev, m.Update(Ctx{Dt: 0.02, Walker: wk})...)
		w.Step(0.02)
	}
	var end Vec3
	var dmg float64
	w.With(g.VehicleID, func(v *vehicle.Vehicle) { end, dmg = v.Frame.C, v.Damage.Overall })
	if len(ev) > 0 || g.State != Dormant || end.Dist(start) > 0.2 || dmg > 0.01 {
		t.Fatalf("approaching should change nothing: events %v, state %s, moved %.2f m, damage %.2f", ev, g.State, end.Dist(start), dmg)
	}
}

func TestSittingInsideRarelyStarts(t *testing.T) {
	// Statistically: about StartChance of visits start the car.
	w, m, _ := newMode(t, 42)
	g := m.Cars[1]
	starts, visits := 0, 0
	for visits < 400 {
		g.State, g.cooldown, g.stallT = Dormant, 0, 0
		var ev []Event
		for t := 0.0; t < SitBeforeRoll+0.5; t += 0.1 {
			ev = append(ev, m.Update(Ctx{Dt: 0.1, Inside: g.VehicleID})...)
		}
		m.Update(Ctx{Dt: 0.1}) // climb out
		visits++
		if has(ev, "start") {
			starts++
		} else if !has(ev, "cold") {
			t.Fatal("a visit that doesn't start should say the car stays cold")
		}
	}
	rate := float64(starts) / float64(visits)
	t.Logf("started on %d of %d visits (%.1f%%)", starts, visits, 100*rate)
	if rate < 0.12 || rate > 0.24 {
		t.Fatalf("start rate %.2f, want about %.2f", rate, StartChance)
	}
	_ = w
}

func TestOneTryPerVisitAndCooldown(t *testing.T) {
	_, m, _ := newMode(t, 7)
	g := m.Cars[2]
	m.rng.Seed(7)
	// Sitting for a long time gives exactly one try.
	var ev []Event
	for t := 0.0; t < 60; t += 0.1 {
		ev = append(ev, m.Update(Ctx{Dt: 0.1, Inside: g.VehicleID})...)
		if g.State != Dormant {
			t = 1e9
		}
	}
	tries := 0
	for _, e := range ev {
		if e.Kind == "cold" || e.Kind == "start" {
			tries++
		}
	}
	if tries != 1 {
		t.Fatalf("one long visit made %d tries", tries)
	}
	// Climbing straight back in during the cooldown: cold, never starts.
	if g.State == Dormant {
		m.Update(Ctx{Dt: 0.1})
		for k := 0; k < 30; k++ {
			ev = nil
			for t := 0.0; t < SitBeforeRoll+0.2; t += 0.1 {
				ev = append(ev, m.Update(Ctx{Dt: 0.1, Inside: g.VehicleID})...)
			}
			m.Update(Ctx{Dt: 0.1})
			if has(ev, "start") {
				t.Fatal("started during the cooldown")
			}
		}
	}
}

func TestStartedCarDrivesThenDies(t *testing.T) {
	w, m, prog := newMode(t, 3)
	g := m.Cars[0]
	// A dormant car can't be driven.
	drive := func(seconds float64) (speed float64) {
		for t := 0.0; t < seconds; t += 0.02 {
			w.With(g.VehicleID, func(v *vehicle.Vehicle) { v.Input = vehicle.Input{Throttle: 1} })
			m.Update(Ctx{Dt: 0.02, Inside: g.VehicleID})
			w.Step(0.02)
		}
		w.With(g.VehicleID, func(v *vehicle.Vehicle) { speed = v.Frame.V.Len() })
		return speed
	}
	g.cooldown = 1e9 // no start for this part
	if v := drive(3); v > 1 {
		t.Fatalf("a dead car moved under its own power: %.1f m/s", v)
	}
	g.cooldown = 0
	m.wake(g)
	if !g.Known || prog.Stat(m.key(g.Index, "known")) == 0 {
		t.Fatal("starting should teach the player the car (repairable, saved)")
	}
	if v := drive(4); v < 3 {
		t.Fatalf("an awake ghost car should drive: %.1f m/s", v)
	}
	// Borrowed time runs out.
	g.TimeLeft = 0.1
	var ev []Event
	run(w, m, Ctx{Inside: g.VehicleID}, 0.5, &ev)
	if g.State != Dormant || !has(ev, "died") {
		t.Fatal("the engine should die when borrowed time runs out")
	}
	var off bool
	w.With(g.VehicleID, func(v *vehicle.Vehicle) { off = v.Ignition.Off })
	if !off {
		t.Fatal("a dead car's ignition should be off")
	}
}

func TestRepairBindsCar(t *testing.T) {
	w, m, prog := newMode(t, 5)
	g := m.Cars[3]
	var pos Vec3
	w.With(g.VehicleID, func(v *vehicle.Vehicle) { pos = v.Frame.C })
	wk := &Walker{Pos: pos.Add(V(0, 2.5, 0))}
	// Before it has ever started: no repairs.
	var ev []Event
	run(w, m, Ctx{Walker: wk, Repair: true}, 3, &ev)
	if g.Condition > 0.25 || !has(ev, "repair_unknown") {
		t.Fatal("an unknown car can't be repaired")
	}
	if n := len(ev); n > 2 {
		t.Fatalf("the reminder repeated %d times in 3 s", n)
	}
	m.wake(g)
	c0 := g.Condition
	// Gradual: a second of work is a few percent.
	run(w, m, Ctx{Walker: wk, Repair: true}, 1, nil)
	if d := g.Condition - c0; d < 0.03 || d > 0.06 {
		t.Fatalf("one second of repair changed condition by %.3f", d)
	}
	ev = nil
	run(w, m, Ctx{Walker: wk, Repair: true}, 12, &ev)
	if !has(ev, "fixed") || !has(ev, "bound") || g.State != BoundS {
		t.Fatalf("repairing past %.0f%% should fix major damage and bind the car: %v (cond %.2f)", Bound*100, ev, g.Condition)
	}
	if prog.Stat(m.key(g.Index, "condition")) < Bound {
		t.Fatal("condition not saved")
	}
	// A bound car is permanent: a new session finds it bound and known.
	w2, _ := world.New(MapName)
	m2 := New(w2, prog, 9)
	if g2 := m2.Cars[3]; g2.State != BoundS || !g2.Known {
		t.Fatal("bound car not restored in a new session")
	}
	// ...but it never feels right: weaker, rough, and the wheel pulls.
	var ign vehicle.Ignition
	var steer float64
	m2.Update(Ctx{Dt: 0.5, Inside: m2.Cars[3].VehicleID})
	w2.With(m2.Cars[3].VehicleID, func(v *vehicle.Vehicle) { ign, steer = v.Ignition, v.Input.Steer })
	if ign.Off || ign.Power >= 1 || ign.Misfire < 0.15 || steer == 0 {
		t.Fatalf("bound car should run but feel wrong: %+v steer %.3f", ign, steer)
	}
}

func TestWalkerCollides(t *testing.T) {
	e := env.ForgottenForest()
	// Walk into the nearest tree: we stop at its trunk.
	var tree env.Cylinder
	for _, c := range e.Cylinders {
		if c.Kind == env.KindTree {
			tree = c
			break
		}
	}
	wk := &Walker{Pos: tree.Base.Add(V(-4, 0, 0))}
	for i := 0; i < 300; i++ {
		wk.Step(e, nil, 1, 0, false, 0, 0.02)
	}
	if d := horiz(wk.Pos, tree.Base); d < tree.Radius+bodyRadius-0.05 {
		t.Fatalf("walked into a tree: %.2f m from its centre", d)
	}
	// A car blocks the way, and the door distance is measured from its side.
	car := Footprint{C: V(0, 0, 0), Fwd: V(1, 0, 0), HalfLen: 2.2, HalfWide: 0.9}
	wk = &Walker{Pos: V(0, -5, 0)}
	for i := 0; i < 300; i++ {
		wk.Step(e, []Footprint{car}, 1, 0, false, math.Pi/2, 0.02)
	}
	if g := car.Gap(wk.Pos); g < bodyRadius-0.05 || g > DoorReach {
		t.Fatalf("walker should stop at the car's side within reach of the door (gap %.2f)", g)
	}
}
