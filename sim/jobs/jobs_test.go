package jobs

import (
	"math"
	"strings"
	"testing"

	"openroad/sim/env"
	. "openroad/sim/mathx"
	"openroad/sim/progress"
	"openroad/sim/vehicle"
	"openroad/sim/world"
)

// Every route follows its map's roads: the legs connect, the waypoints
// stand on the road and in order, and there is a finish.
func TestRoutesFollowRoads(t *testing.T) {
	if len(Missions) < 9 {
		t.Fatalf("%d missions", len(Missions))
	}
	arden := 0
	for i, s := range Missions {
		if s.Arden {
			arden++
		}
		if s.Title == "" || s.Briefing == "" || len(s.Goals) == 0 || s.Reward == "" {
			t.Errorf("%s: incomplete description", s.ID)
		}
		e, err := env.Build(s.Map)
		if err != nil {
			t.Fatal(err)
		}
		rt := RouteFor(e, i)
		if rt.Err != nil {
			t.Fatal(rt.Err)
		}
		if len(rt.Ways) < 2 {
			t.Fatalf("%s: %d waypoints", s.ID, len(rt.Ways))
		}
		last := rt.Ways[len(rt.Ways)-1].Kind
		if last != "finish" && last != "drop" && last != "stop" {
			t.Fatalf("%s ends with a %s", s.ID, last)
		}
		l := 0.0
		for k := 1; k < len(rt.Path); k++ {
			l += math.Hypot(rt.Path[k].X-rt.Path[k-1].X, rt.Path[k].Y-rt.Path[k-1].Y)
		}
		t.Logf("%-24s %-10s %5.0f m, %2d waypoints", s.Title, s.Map, l, len(rt.Ways))
	}
	if arden != 3 {
		t.Fatalf("%d Arden missions", arden)
	}
}

// pilot drives along the route: pure pursuit, a speed from the bends
// ahead, and a stop in each stop zone.
func pilot(m *Manager, latG, top float64) func(v *vehicle.Vehicle) {
	line := m.run.route.Path
	return func(v *vehicle.Vehicle) {
		c := v.Frame.C
		k := 0
		for i := range line {
			if math.Hypot(line[i].X-c.X, line[i].Y-c.Y) < math.Hypot(line[k].X-c.X, line[k].Y-c.Y) {
				k = i
			}
		}
		tg := line[len(line)-1]
		for i := k; i < len(line); i++ {
			if math.Hypot(line[i].X-c.X, line[i].Y-c.Y) > 9 {
				tg = line[i]
				break
			}
		}
		want, acc := top, 0.0
		for i := k + 1; i+1 < len(line) && acc < 200; i++ {
			acc += math.Hypot(line[i].X-line[i-1].X, line[i].Y-line[i-1].Y)
			a, b, d := line[max(i-3, 0)], line[i], line[min(i+3, len(line)-1)]
			ang := math.Abs(math.Remainder(math.Atan2(d.Y-b.Y, d.X-b.X)-math.Atan2(b.Y-a.Y, b.X-a.X), 2*math.Pi))
			if l := math.Hypot(b.X-a.X, b.Y-a.Y) + math.Hypot(d.X-b.X, d.Y-b.Y); ang > 1e-3 {
				vc := math.Sqrt(latG * 9.81 * l / ang)
				want = math.Min(want, math.Sqrt(vc*vc+2*3*acc))
			}
		}
		if r := m.run; r != nil && r.way < len(r.route.Ways) {
			if wp := r.route.Ways[r.way]; wp.Kind == "stop" || wp.Kind == "drop" {
				d := horiz(c, wp.Gate.Pos)
				want = math.Min(want, math.Sqrt(2*2.5*math.Max(d-2, 0)))
			}
			if r.loaded == 0 && r.spec.Cargo > 0 {
				want = 0
			}
		}
		f := v.Frame.Dir(V(1, 0, 0))
		ang := math.Remainder(math.Atan2(tg.Y-c.Y, tg.X-c.X)-math.Atan2(f.Y, f.X), 2*math.Pi)
		sp := v.ForwardSpeed()
		thr := Clamp((want-sp)*0.3, 0, 1)
		if r := m.run; r != nil && r.spec.Cargo > 0 {
			thr = math.Min(thr, 0.45) // pull away gently with a loose load
		}
		v.Input = vehicle.Input{Throttle: thr, Steer: Clamp(ang*2.5, -1, 1)}
		if sp > want+0.5 || want < 0.3 {
			v.Input = vehicle.Input{Brake: Clamp((sp-want)*0.4+0.2, 0, 1), Steer: Clamp(ang*2.5, -1, 1)}
		}
	}
}

// Every mission can be finished in its vehicle by a careful driver: every
// waypoint counts, stops work, the cargo stays in, the record is saved and
// the Arden missions unlock in order and earn the Vireo.
func TestMissionsFinish(t *testing.T) {
	prog := progress.Open("")
	m := New(prog, nil)
	for i, s := range Missions {
		if s.Arden && !m.Available(i) {
			t.Fatalf("%s should be available after the one before", s.ID)
		}
		w, err := world.New(s.Map)
		if err != nil {
			t.Fatal(err)
		}
		rt := RouteFor(w.Env, i)
		id, err := w.SpawnAt(s.Vehicle, rt.Start, rt.Yaw)
		if err != nil {
			t.Fatal(err)
		}
		w.Step(1)
		if err := m.Begin(i, w, id); err != nil {
			t.Fatal(err)
		}
		latG, top := 0.6, 40.0
		if s.Vehicle == "truck_fire" { // tall and heavy
			latG, top = 0.14, 16
		}
		if s.Vehicle == "sparrow" { // three wheels on dirt: carefully
			latG, top = 0.32, 15
		}
		if s.Cargo > 0 { // gently with a loose load
			latG, top = 0.18, 12
		}
		if s.Chaser != "" { // fast, but tidy: a crash lets the pursuer catch up
			latG, top = 0.5, 30
		}
		drive := pilot(m, latG, top)
		why, ways := "", 0
		for tm := 0.0; tm < 900 && m.Active() >= 0; tm += 0.02 {
			w.With(id, func(v *vehicle.Vehicle) { drive(v) })
			w.Step(0.02)
			_, evs := m.Update(Ctx{World: w, Map: s.Map, Player: id, Dt: 0.02})
			for _, e := range evs {
				if e.Kind == "failed" {
					why = e.Text
				}
			}
			if m.run != nil {
				ways = m.run.way
			}
		}
		r := m.LastResult()
		if r == nil || r.Mission != s.ID {
			t.Fatalf("%s: not finished (%d of %d waypoints): %s", s.Title, ways, len(rt.Ways), why)
		}
		t.Logf("%-24s %d★ %v %v", s.Title, r.Stars, r.Stats, r.Rewards)
		if !prog.Mission(s.ID).Completed || (s.Unlock != "" && !prog.Has(s.Unlock)) || (s.UnlockVehicle != "" && !prog.Has(s.UnlockVehicle)) {
			t.Fatalf("%s: record or reward not saved", s.ID)
		}
	}
	if !prog.Has(vehicle.UnlockVireo) {
		t.Fatal("the three Arden missions did not unlock the Vireo")
	}
}

// Escape replaces the old first Arden missions (the crate delivery and the
// train): it opens the Arden missions, the others wait; the old records are
// removed; standing still lets the black sedan catch you, and then the
// sedan is not unlocked.
func TestEscapeReplacesOldMission(t *testing.T) {
	for _, s := range Missions {
		if s.ID == "arden_last_delivery" || s.ID == "arden_last_train" || strings.Contains(strings.ToLower(s.Title), "train") || s.Arden && s.Cargo > 0 {
			t.Fatalf("an old Arden mission is still on the board: %s", s.Title)
		}
	}
	prog := progress.Open("")
	prog.UpdateMission("arden_last_train", func(r *progress.Mission) { r.Completed = true })
	m := New(prog, nil)
	if _, ok := prog.Missions["arden_last_train"]; ok {
		t.Fatal("the old mission's record should be removed")
	}
	a := Index(ArdenEscape)
	if a < 0 || Missions[a].Title != "Escape" || !Missions[a].Arden || !m.Available(a) || m.Available(a+1) || m.Available(a+2) {
		t.Fatal("Escape opens the Arden missions; the others wait")
	}
	found := false
	for _, in := range m.Catalog() { // what the Missions menu lists
		found = found || in.ID == ArdenEscape && in.Chaser == "vireo_shadow" && in.Vehicle == "pickup_rusty"
	}
	if !found {
		t.Fatal("Escape is not on the Missions menu")
	}
	w, _ := world.New(Missions[a].Map)
	rt := RouteFor(w.Env, a)
	id, _ := w.SpawnAt(Missions[a].Vehicle, rt.Start, rt.Yaw)
	w.Step(1)
	if err := m.Begin(a, w, id); err != nil {
		t.Fatal(err)
	}
	chaser := m.run.chaser
	why := ""
	for tm := 0.0; tm < 60 && why == ""; tm += 0.02 {
		w.With(id, func(v *vehicle.Vehicle) { v.Input = vehicle.Input{Handbrake: 1} })
		w.Step(0.02)
		_, evs := m.Update(Ctx{World: w, Map: Missions[a].Map, Player: id, Dt: 0.02})
		for _, e := range evs {
			if e.Kind == "failed" {
				why = e.Text
			}
		}
	}
	t.Logf("standing still: %s", why)
	if !strings.Contains(why, "caught") || m.LastResult() != nil || prog.Has(vehicle.UnlockShadow) {
		t.Fatal("standing still should get you caught, and earn nothing")
	}
	if w.With(chaser, func(*vehicle.Vehicle) {}) {
		t.Fatal("the pursuer should be removed when the mission ends")
	}
}

// A quick, tidy driver gets away in the rusty pickup and earns the black
// sedan.
func TestEscapeCanBeWon(t *testing.T) {
	prog := progress.Open("")
	m := New(prog, nil)
	a := Index(ArdenEscape)
	w, _ := world.New(Missions[a].Map)
	rt := RouteFor(w.Env, a)
	id, _ := w.SpawnAt(Missions[a].Vehicle, rt.Start, rt.Yaw)
	w.Step(1)
	if err := m.Begin(a, w, id); err != nil {
		t.Fatal(err)
	}
	drive := pilot(m, 0.5, 30)
	why, minGap := "", 1e9
	for tm := 0.0; tm < 300 && m.Active() >= 0; tm += 0.02 {
		w.With(id, func(v *vehicle.Vehicle) { drive(v) })
		w.Step(0.02)
		_, evs := m.Update(Ctx{World: w, Map: Missions[a].Map, Player: id, Dt: 0.02})
		for _, e := range evs {
			if e.Kind == "failed" {
				why = e.Text
			}
		}
		if m.run != nil && m.run.closest > 0 {
			minGap = math.Min(minGap, m.run.closest)
		}
	}
	r := m.LastResult()
	if r == nil {
		t.Fatalf("not escaped: %s (closest %.0f m)", why, minGap)
	}
	t.Logf("escaped: %v %v", r.Stats, r.Rewards)
	if !prog.Has(vehicle.UnlockShadow) {
		t.Fatal("escaping should unlock the black sedan")
	}
}
