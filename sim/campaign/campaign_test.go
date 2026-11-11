package campaign

import (
	"math"
	"testing"

	. "openroad/sim/mathx"
	"openroad/sim/missions"
	"openroad/sim/progress"
	"openroad/sim/vehicle"
	"openroad/sim/world"
)

type achLog struct{ got map[string]bool }

func (a *achLog) Unlock(id string) (bool, error) {
	if a.got[id] {
		return false, nil
	}
	a.got[id] = true
	return true, nil
}

func newManager() (*Manager, *progress.Store, *achLog) {
	p := progress.Open("")
	a := &achLog{got: map[string]bool{}}
	return New(p, a), p, a
}

// Missions open one after the other; the Halcyon stays locked in free
// roam until the campaign is complete.
func TestUnlockOrder(t *testing.T) {
	m, p, _ := newManager()
	if !m.Available(0) || m.Available(1) {
		t.Fatal("only the first mission should be available at the start")
	}
	if len(Missions) != 4 || Missions[0].ID != Cargo || Missions[1].ID != PartsRun || Missions[2].ID != Checkpoint || Missions[3].ID != Homecoming {
		t.Fatalf("the campaign should be Cargo, Parts Run, Checkpoint, Homecoming")
	}
	p.UpdateMission(Cargo, func(r *progress.Mission) { r.Completed = true })
	if !m.Available(1) || m.Available(2) {
		t.Fatal("completing the first mission should open the second")
	}
	if !vehicle.LockedFor("relic", p.Has) || !vehicle.LockedFor("relic@wheels=stock", p.Has) || vehicle.LockedFor("sedan", p.Has) {
		t.Fatal("the Halcyon (and its variants) must be locked, other vehicles not")
	}
	p.Unlock(vehicle.UnlockRelic)
	if vehicle.LockedFor("relic", p.Has) {
		t.Fatal("unlocking did not open the Halcyon")
	}
}

// openWorld builds a fresh open-world world (the map is cached by env).
func openWorld(t *testing.T) *world.World {
	t.Helper()
	w, err := world.New("open_world")
	if err != nil {
		t.Fatal(err)
	}
	return w
}

// update steps the world and the manager for seconds of simulated time.
func update(m *Manager, w *world.World, id int32, seconds float64, each func()) (missions.View, []missions.Event) {
	var view missions.View
	var evs []missions.Event
	for t := 0.0; t < seconds; t += 0.02 {
		if each != nil {
			each()
		}
		w.Step(0.02)
		v, e := m.Update(Ctx{World: w, Map: "open_world", Player: id, Dt: 0.02})
		view = v
		evs = append(evs, e...)
		if m.Active() < 0 {
			break
		}
	}
	return view, evs
}

// Cargo Delivery: the boxes are loaded as soft bodies in the Sparrow's
// bed; stopping at the depot with them delivers and scores the run.
func TestCargoDeliveryCounts(t *testing.T) {
	m, p, ach := newManager()
	w := openWorld(t)
	drop := ground(w.Env, cargoDrop)
	id, err := w.SpawnAt(CargoVehicle, drop, 0)
	if err != nil {
		t.Fatal(err)
	}
	if err := m.Begin(0, w, "open_world", id); err != nil {
		t.Fatal(err)
	}
	update(m, w, id, 6, nil)
	res := m.TakeResult()
	if res == nil {
		t.Fatal("stopping at the depot did not deliver")
	}
	t.Logf("result: %+v", res)
	if res.Stars != 3 || !p.Mission(Cargo).Completed || !ach.got[AchCareful] || !m.Available(1) {
		t.Fatalf("delivery of a full load: stars %d, completed %v, achievement %v", res.Stars, p.Mission(Cargo).Completed, ach.got[AchCareful])
	}
}

// Records of missions that are no longer in the campaign are removed from
// saved progress.
func TestObsoleteRecordsRemoved(t *testing.T) {
	p := progress.Open("")
	p.UpdateMission("campaign_drift", func(r *progress.Mission) { r.Completed = true })
	p.SetStat("campaign_drift_stars", 3)
	p.SetStat("campaign_final_time", 90)
	p.UpdateMission(Cargo, func(r *progress.Mission) { r.Completed = true })
	New(p, &achLog{got: map[string]bool{}})
	if p.Mission("campaign_drift").Attempts != 0 || p.Mission("campaign_drift").Completed || p.Stat("campaign_drift_stars") != 0 || p.Stat("campaign_final_time") != 0 {
		t.Fatal("old campaign records survived")
	}
	if !p.Mission(Cargo).Completed {
		t.Fatal("the first mission's record was removed")
	}
}

// The arches stand on the route's roads, one of them on the river bridge.
func TestCheckpointGates(t *testing.T) {
	w := openWorld(t)
	gs := Gates(w.Env)
	if len(gs) != 8 {
		t.Fatalf("%d arches", len(gs))
	}
	onBridge := false
	for i, g := range gs {
		if math.Abs(g.Dir.Len()-1) > 1e-6 || g.HalfWidth < 4 {
			t.Fatalf("arch %d: direction %v, half width %.1f", i, g.Dir, g.HalfWidth)
		}
		if _, d := nearestRoad(w, g.Pos); d > 1 {
			t.Fatalf("arch %d is %.1f m off the road", i, d)
		}
		for _, b := range w.Env.Bridges {
			for _, p := range b.Path {
				if math.Hypot(p.X-g.Pos.X, p.Y-g.Pos.Y) < 6 {
					onBridge = true
				}
			}
		}
	}
	if !onBridge {
		t.Fatal("no arch on a bridge")
	}
}

func nearestRoad(w *world.World, p Vec3) (int, float64) {
	bi, bd := -1, math.Inf(1)
	for i, r := range w.Env.Roads {
		for _, q := range r.Pts {
			if d := math.Hypot(q.X-p.X, q.Y-p.Y); d < bd {
				bi, bd = i, d
			}
		}
	}
	return bi, math.Max(0, bd-4) // points are ~4 m apart along a road
}

// An arch counts only when driven through forwards, within its width, and
// only when it is the next one.
func TestGateCrossing(t *testing.T) {
	g := Gate{Pos: V(0, 0, 0), Dir: V(1, 0, 0), HalfWidth: 5}
	switch {
	case !g.Crossed(V(-1, 2, 0), V(1, 2, 0)):
		t.Fatal("driving through did not count")
	case g.Crossed(V(1, 2, 0), V(-1, 2, 0)):
		t.Fatal("driving through backwards counted")
	case g.Crossed(V(-1, 7, 0), V(1, 7, 0)):
		t.Fatal("passing beside the arch counted")
	case g.Crossed(V(-1, 0, 9), V(1, 0, 9)):
		t.Fatal("flying high over the arch counted")
	}
	r := &run{gates: []Gate{g, {Pos: V(50, 0, 0), Dir: V(1, 0, 0), HalfWidth: 5}}}
	// Through the second arch first: not counted.
	if r.gates[r.gate].Crossed(V(49, 0, 0), V(51, 0, 0)) {
		t.Fatal("the second arch counted before the first")
	}
}

// A save from before the two new missions (Cargo Delivery and the
// Checkpoint Challenge done, the Halcyon earned) keeps everything: the
// missions done stay open, the new ones can be played, the Halcyon stays
// unlocked.
func TestOldProgressKept(t *testing.T) {
	m, p, _ := newManager()
	p.UpdateMission(Cargo, func(r *progress.Mission) { r.Completed = true })
	p.UpdateMission(Checkpoint, func(r *progress.Mission) { r.Completed = true })
	p.Unlock(vehicle.UnlockRelic)
	for i := range Missions {
		if !m.Available(i) {
			t.Fatalf("mission %d (%s) should be open", i, Missions[i].Title)
		}
	}
	if vehicle.LockedFor("relic", p.Has) {
		t.Fatal("the Halcyon was locked again")
	}
}

// driveGates drives an arch mission with a simple driver: along the line
// from the last arch to the next, slowing for square corners.
func driveGates(t *testing.T, m *Manager, w *world.World, id int32, mi int, start Vec3, cruise float64) (*Result, int) {
	gates := GatesFor(w.Env, mi)
	var res *Result
	passed := 0
	for tm := 0.0; tm < 400 && res == nil; tm += 0.02 {
		gi := min(m.run.gate, len(gates)-1)
		next := gates[gi]
		prev := start
		if gi > 0 {
			prev = gates[gi-1].Pos
		}
		in := V(next.Pos.X-prev.X, next.Pos.Y-prev.Y, 0).Norm()
		corner := gi+1 < len(gates) && in.Dot(V(gates[gi+1].Pos.X-next.Pos.X, gates[gi+1].Pos.Y-next.Pos.Y, 0).Norm()) < 0.7
		w.With(id, func(v *vehicle.Vehicle) {
			c := v.Frame.C
			near := math.Hypot(next.Pos.X-c.X, next.Pos.Y-c.Y)
			a, b := prev, next.Pos
			if corner && near < 6 {
				a, b = next.Pos, gates[gi+1].Pos
			}
			d := V(b.X-a.X, b.Y-a.Y, 0).Norm()
			k := Clamp(c.Sub(a).Dot(d)+8, 0, math.Hypot(b.X-a.X, b.Y-a.Y)+6)
			tg := a.Add(d.Scale(k))
			f := v.Frame.Dir(V(1, 0, 0))
			ang := math.Remainder(math.Atan2(tg.Y-c.Y, tg.X-c.X)-math.Atan2(f.Y, f.X), 2*math.Pi)
			want := cruise
			switch {
			case corner && near < 30:
				want = 4.5 // a square city corner
			case math.Abs(ang) > 0.4 || near < 25:
				want = 7
			}
			v.Input = vehicle.Input{Throttle: Clamp((want-v.ForwardSpeed())*0.4, 0, 1), Steer: Clamp(ang*2.5, -1, 1)}
			if v.ForwardSpeed() > want+2 {
				v.Input.Brake = 0.5
			}
		})
		w.Step(0.02)
		_, evs := m.Update(Ctx{World: w, Map: "open_world", Player: id, Dt: 0.02})
		if m.run != nil {
			passed = m.run.gate
		}
		res = m.TakeResult()
		if res == nil && m.Active() < 0 {
			why := ""
			for _, e := range evs {
				why += e.Text
			}
			t.Fatalf("%s ended without a result after %d arches: %s", Missions[mi].Title, passed, why)
		}
	}
	return res, passed
}

// The Checkpoint Challenge is driven through all eight arches in order by
// a simple driver in the lent Halcyon; it opens Homecoming (the campaign
// isn't over yet, and the Halcyon still isn't yours).
func TestCheckpointChallengeDriven(t *testing.T) {
	m, p, ach := newManager()
	p.UpdateMission(Cargo, func(r *progress.Mission) { r.Completed = true })
	p.UpdateMission(PartsRun, func(r *progress.Mission) { r.Completed = true })
	w := openWorld(t)
	ci := Index(Checkpoint)
	pos, yaw := StartPose(w.Env, ci)
	id, _ := w.SpawnAt("relic", pos, yaw)
	w.Step(1)
	if err := m.Begin(ci, w, "open_world", id); err != nil {
		t.Fatal(err)
	}
	res, passed := driveGates(t, m, w, id, ci, pos, 14)
	if res == nil {
		t.Fatalf("the route was not finished: %d arches", passed)
	}
	t.Logf("result: %+v", res)
	if res.Campaign || p.Has(vehicle.UnlockRelic) || !p.Mission(Checkpoint).Completed || ach.got[AchHalcyon] || res.Next != Index(Homecoming) || !m.Available(Index(Homecoming)) {
		t.Fatalf("the Checkpoint Challenge should open Homecoming, not finish the campaign")
	}
}

// The Parts Run: six crates in the Hauler, delivered at Mira's garage.
func TestPartsRunDelivers(t *testing.T) {
	m, p, ach := newManager()
	p.UpdateMission(Cargo, func(r *progress.Mission) { r.Completed = true })
	w := openWorld(t)
	pi := Index(PartsRun)
	id, err := w.SpawnAt(Missions[pi].Vehicle, ground(w.Env, partsDrop), math.Pi/2)
	if err != nil {
		t.Fatal(err)
	}
	if err := m.Begin(pi, w, "open_world", id); err != nil {
		t.Fatal(err)
	}
	update(m, w, id, 8, nil)
	res := m.TakeResult()
	if res == nil {
		t.Fatal("stopping at the garage did not deliver")
	}
	t.Logf("result: %+v", res)
	if res.Stars != 3 || !p.Mission(PartsRun).Completed || !ach.got[AchPartsRun] || !m.Available(Index(Checkpoint)) {
		t.Fatalf("delivering every crate: stars %d, achievement %v", res.Stars, ach.got[AchPartsRun])
	}
}

// Homecoming, driven gently through every arch in the Halcyon, finishes
// the campaign: the Halcyon is yours.
func TestHomecomingDriven(t *testing.T) {
	m, p, ach := newManager()
	for _, id := range []string{Cargo, PartsRun, Checkpoint} {
		p.UpdateMission(id, func(r *progress.Mission) { r.Completed = true })
	}
	w := openWorld(t)
	hi := Index(Homecoming)
	pos, yaw := StartPose(w.Env, hi)
	id, _ := w.SpawnAt("relic", pos, yaw)
	w.Step(1)
	if err := m.Begin(hi, w, "open_world", id); err != nil {
		t.Fatal(err)
	}
	res, passed := driveGates(t, m, w, id, hi, pos, 13)
	if res == nil {
		t.Fatalf("Homecoming was not finished: %d arches", passed)
	}
	t.Logf("result: %+v %v", res.Stats, res.Rewards)
	if !res.Campaign || !p.Has(vehicle.UnlockRelic) || !ach.got[AchHalcyon] || !m.Completed() {
		t.Fatalf("Homecoming should finish the campaign and hand over the Halcyon")
	}
}
