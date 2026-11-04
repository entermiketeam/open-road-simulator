package missions

import (
	"encoding/json"
	"math"
	"strings"
	"sync"
	"testing"

	"openroad/sim/env"
	. "openroad/sim/mathx"
	"openroad/sim/progress"
)

var (
	owOnce sync.Once
	ow     *env.Environment
)

func owEnv() *env.Environment {
	owOnce.Do(func() { ow = env.OpenWorld() })
	return ow
}

type fakeAch map[string]bool

func (a fakeAch) Unlock(id string) (bool, error) {
	if a[id] {
		return false, nil
	}
	a[id] = true
	return true, nil
}

// sim is a scripted player for driving the mission logic.
type sim struct {
	t      *testing.T
	m      *Manager
	prog   *progress.Store
	ach    fakeAch
	p      Player
	night  bool
	events []Event
	view   View
}

func newSim(t *testing.T) *sim {
	prog := progress.Open("")
	ach := fakeAch{}
	return &sim{t: t, m: New(prog, ach), prog: prog, ach: ach, night: true,
		p: Player{VehicleID: 1, Def: "sedan", Fwd: V(1, 0, 0)}}
}

func (s *sim) tick(dt float64) {
	v, ev := s.m.Update(Ctx{Env: owEnv(), Map: Map, Night: s.night, Dt: dt, Player: &s.p})
	s.view = v
	s.events = append(s.events, ev...)
}

// driveTo moves the player smoothly to (x, y) (ground height) at speed.
func (s *sim) driveTo(x, y, z, speed float64) {
	to := V(x, y, z)
	if z == 0 {
		to.Z = owEnv().Terrain.Height(x, y)
	}
	for {
		d := to.Sub(s.p.Pos)
		step := speed * 0.05
		if d.Len() <= step {
			s.p.Pos = to
			s.tick(0.05)
			return
		}
		s.p.Fwd = d.Norm()
		s.p.Vel = s.p.Fwd.Scale(speed)
		s.p.Pos = s.p.Pos.Add(s.p.Fwd.Scale(step))
		s.tick(0.05)
	}
}

func (s *sim) stop(seconds float64) {
	s.p.Vel = Vec3{}
	for t := 0.0; t < seconds; t += 0.05 {
		s.tick(0.05)
	}
}

func (s *sim) place(p Vec3) {
	s.p.Pos = p
	s.tick(0.05)
	s.tick(0.05)
}

func (s *sim) has(kind, id string) bool {
	for _, e := range s.events {
		if e.Kind == kind && (id == "" || e.ID == id || e.Mission == id) {
			return true
		}
	}
	return false
}

func (s *sim) marker(kind string) *Marker {
	for i := range s.view.Markers {
		if s.view.Markers[i].Kind == kind {
			return &s.view.Markers[i]
		}
	}
	return nil
}

func (s *sim) lastFail() string {
	for i := len(s.events) - 1; i >= 0; i-- {
		if s.events[i].Kind == "failed" {
			return s.events[i].Text
		}
	}
	return ""
}

// courierRoute is an off-main-road route: east around the estate fence,
// north over the fields, up a downtown side street (crossing avenues
// quickly) and west along another to the drop.
var courierRoute = [][2]float64{{700, -648}, {722, -620}, {722, -540}, {640, -470}, {562.5, -435}, {562.5, -390}, {562.5, 0}, {337.5, 0}, {337.5, 37.5}}

func TestNightCourier(t *testing.T) {
	s := newSim(t)
	contact, _ := owEnv().Place("courier_contact")
	// In daylight there is nobody there.
	s.night = false
	s.place(contact.Add(V(-3, 0, 0)))
	s.stop(3)
	if s.m.Active() != "" || s.marker("contact") != nil || s.has("discovered", "") {
		t.Fatal("the contact should only appear at night")
	}
	// At night: discovered on approach, starts after stopping beside them.
	s.night = true
	s.place(contact.Add(V(-60, 0, 0)))
	s.driveTo(contact.X-3, contact.Y, 0, 8)
	if !s.has("discovered", NightCourier) {
		t.Fatal("approaching the contact at night should discover the mission")
	}
	s.stop(2)
	if s.m.Active() != NightCourier {
		t.Fatal("stopping next to the contact should start the delivery")
	}
	for _, wp := range courierRoute {
		s.driveTo(wp[0], wp[1], 0, 14)
		if s.m.Active() != NightCourier {
			t.Fatalf("delivery failed on the way at %v: %s", wp, s.lastFail())
		}
	}
	s.stop(1)
	if !s.has("completed", NightCourier) || !s.prog.Has(RewardPaintMidnight) || !s.ach[AchNightOwl] {
		t.Fatalf("delivery should complete with paint and Night Owl: events %+v", s.events)
	}
	if !s.prog.Mission(NightCourier).Completed || s.prog.Mission(NightCourier).Best <= 0 {
		t.Fatal("mission record not saved")
	}

	// Second run: driving along the main road fails it.
	s2 := newSim(t)
	s2.place(contact.Add(V(-3, 0, 0)))
	s2.stop(2)
	s2.driveTo(700, -648, 0, 10)
	s2.driveTo(722, -560, 0, 10)
	s2.driveTo(450, -560, 0, 10) // join the industry road...
	s2.driveTo(450, -450, 0, 10) // ...and follow it north
	if s2.m.Active() != "" || s2.lastFail() != "You were spotted on a main road." {
		t.Fatalf("main road should fail the delivery, got %q", s2.lastFail())
	}

	// Third run: damage over the limit fails; taking a little keeps the
	// paint but not Night Owl.
	s3 := newSim(t)
	s3.place(contact.Add(V(-3, 0, 0)))
	s3.stop(2)
	s3.p.Damage = 0.25
	s3.tick(0.05)
	if s3.lastFail() != "The package was damaged." {
		t.Fatalf("heavy damage should fail, got %q", s3.lastFail())
	}
	s4 := newSim(t)
	s4.place(contact.Add(V(-3, 0, 0)))
	s4.stop(2)
	s4.p.Damage = 0.05
	for _, wp := range courierRoute {
		s4.driveTo(wp[0], wp[1], 0, 14)
	}
	s4.stop(1)
	if !s4.prog.Has(RewardPaintMidnight) || s4.ach[AchNightOwl] {
		t.Fatal("a scratched package still pays, but no Night Owl")
	}
	// Dawn ends it; so does repairing (recover) or switching vehicle.
	for name, spoil := range map[string]func(*sim){
		"dawn":   func(s *sim) { s.night = false },
		"repair": func(s *sim) { s.p.Resets++ },
		"switch": func(s *sim) { s.p.VehicleID = 9 },
		"map":    func(s *sim) {},
	} {
		s := newSim(t)
		s.p.Damage = 0.1
		s.place(contact.Add(V(-3, 0, 0)))
		s.stop(2)
		spoil(s)
		if name == "map" {
			s.m.Update(Ctx{Env: owEnv(), Map: "city", Night: true, Dt: 0.05, Player: &s.p})
		} else {
			s.tick(0.05)
		}
		if s.m.Active() != "" {
			t.Fatalf("%s should end the delivery", name)
		}
	}
}

func TestSparrowChallenge(t *testing.T) {
	gates := owEnv().Places["alley_course"]
	s := newSim(t)
	s.p.Def = SparrowDef
	s.place(gates[0].Add(V(-20, 0, 0)))
	s.driveTo(gates[0].X+0.5, gates[0].Y, gates[0].Z, 8)
	if s.m.Active() != "" || s.marker("feather") != nil {
		t.Fatal("the course must stay hidden until the Sparrow has 10 km")
	}
	// Drive the Sparrow 10 km (on the highway, out and back).
	hw := owEnv().RoadByName("highway_west")
	a, _ := owEnv().RoadPoint(hw, 0.1)
	b, _ := owEnv().RoadPoint(hw, 0.9)
	s.place(a)
	for s.prog.Distance(SparrowDef) < SparrowUnlockKm {
		s.driveTo(b.X, b.Y, b.Z, 40)
		s.driveTo(a.X, a.Y, a.Z, 40)
	}
	if !s.has("hint", "") {
		t.Fatal("reaching 10 km should drop a hint")
	}
	// Another vehicle still can't see it.
	s.p.Def = "sports"
	s.place(gates[0].Add(V(-20, 0, 0)))
	s.tick(0.05)
	if s.marker("feather") != nil {
		t.Fatal("only Sparrow drivers see the feather")
	}
	s.p.Def = SparrowDef
	s.p.VehicleID = 2
	s.place(gates[0].Add(V(-20, 0, 0)))
	if s.marker("feather") == nil {
		t.Fatalf("Sparrow driver should see the feather: %+v", s.view.Markers)
	}
	run := func(s *sim, speed float64, skipRoof bool) {
		for k, g := range gates {
			if skipRoof && k >= 3 && k <= 5 {
				g.Z -= 2.3 // drive underneath instead of on the roofs
			}
			s.driveTo(g.X, g.Y, g.Z, speed)
		}
	}
	// Skipping the rooftops (driving under them) never finishes.
	run(s, 6, true)
	s.stop(1)
	if s.has("completed", SparrowChallenge) {
		t.Fatal("finishing without the rooftop gates should not count")
	}
	s.m.Abort("reset")
	s.place(gates[0].Add(V(-20, 0, 0)))
	// Too slow fails.
	run(s, 1.5, false)
	if s.has("completed", SparrowChallenge) || s.lastFail() != "Too slow — the alleys close in." {
		t.Fatalf("a slow run should fail, got %q", s.lastFail())
	}
	s.place(gates[0].Add(V(-20, 0, 0)))
	run(s, 6, false)
	if !s.has("completed", SparrowChallenge) || !s.prog.Has(RewardSparrowTuned) || !s.ach[AchBirdOfPrey] {
		t.Fatalf("a good run should complete with the upgrade and Bird of Prey: %+v", s.events)
	}
	if s.ach[AchSecretHunter] {
		t.Fatal("Secret Hunter needs all three")
	}
}

func TestGhostRideAndSecretHunter(t *testing.T) {
	e := owEnv()
	hw := e.RoadByName("highway_west")
	start, _ := e.RoadPoint(hw, 0.05)
	gate, _ := e.RoadPoint(hw, ghostGateAt)
	mid, _ := e.RoadPoint(hw, ghostMidAt)
	fin, _ := e.RoadPoint(hw, ghostFinishAt)

	// Too slow, or in daylight: no gate.
	for _, c := range []struct {
		night bool
		speed float64
	}{{true, 25}, {false, 45}} {
		s := newSim(t)
		s.night = c.night
		s.place(start)
		s.driveTo(gate.X, gate.Y, gate.Z, c.speed)
		if s.m.Active() != "" || s.has("discovered", GhostRide) {
			t.Fatalf("ghost gate appeared at night=%v %.0f m/s", c.night, c.speed)
		}
	}
	s := newSim(t)
	s.place(start)
	pt := func(f float64) Vec3 { p, _ := e.RoadPoint(hw, f); return p }
	for f := 0.06; f <= ghostGateAt+0.02; f += 0.01 {
		p := pt(f)
		s.driveTo(p.X, p.Y, p.Z, 45)
		if g := s.marker("ghost_gate"); g != nil && g.Alpha > 0.4 {
			t.Fatal("ghost gate should be barely visible")
		}
	}
	if s.m.Active() != GhostRide || !s.has("discovered", GhostRide) {
		t.Fatal("driving through the ghost gate at speed should start the run")
	}
	if s.view.Ghost == nil || s.view.Limit <= 0 {
		t.Fatal("run should show a ghost and a time limit")
	}
	if !strings.HasPrefix(s.view.Status, "Ahead of the ghost") && s.view.Status != "Neck and neck with the ghost" {
		t.Fatalf("entering at speed should put us ahead of the ghost: %q / %q", s.view.Status, s.view.Warning)
	}
	limit := s.view.Limit
	// A run faster than the ghost wins.
	for f := ghostGateAt + 0.03; f <= ghostFinishAt; f += 0.01 {
		p := pt(f)
		s.driveTo(p.X, p.Y, p.Z, 52)
	}
	s.driveTo(fin.X, fin.Y, fin.Z, 52)
	if !s.has("completed", GhostRide) || !s.ach[AchInvisibleDriver] || !s.prog.Has(RewardSpectralExhaust) {
		t.Fatalf("fast run should win (limit %.1f s): %+v", limit, s.events)
	}
	if mid.Dist(fin) < 100 {
		t.Fatal("mid checkpoint too close to the finish")
	}

	s2 := newSim(t)
	s2.place(start)
	for f := 0.06; f <= ghostFinishAt; f += 0.01 {
		p := pt(f)
		sp := 45.0
		if f > ghostGateAt+0.02 {
			sp = 28 // slower than the ghost
		}
		s2.driveTo(p.X, p.Y, p.Z, sp)
	}
	if s2.has("completed", GhostRide) || s2.lastFail() != "The ghost got there first." {
		t.Fatalf("a slow run should lose, got %q", s2.lastFail())
	}
	if !s2.has("failed", GhostRide) {
		t.Fatalf("a slow run should lose, got %q", s2.lastFail())
	}

	// Secret Hunter once all three are done.
	for _, id := range []string{NightCourier, SparrowChallenge} {
		s.prog.UpdateMission(id, func(m *progress.Mission) { m.Discovered, m.Completed = true, true })
	}
	s.m.finish(&Ctx{Env: e, Map: Map, Night: true, Player: &s.p}, &run{ms: &ghostRide{}, t: 20})
	if !s.ach[AchSecretHunter] {
		t.Fatal("completing all three should unlock Secret Hunter")
	}
}

func TestCatalogHidesUndiscovered(t *testing.T) {
	s := newSim(t)
	for _, in := range s.m.Catalog() {
		if in.Title != "???" || in.ID != "" || in.Riddle == "" {
			t.Fatalf("undiscovered mission leaks: %+v", in)
		}
	}
	s.prog.UpdateMission(GhostRide, func(m *progress.Mission) { m.Discovered = true })
	found := false
	for _, in := range s.m.Catalog() {
		found = found || in.Title == "Ghost Ride"
	}
	if !found {
		t.Fatal("discovered mission should show its title")
	}
}

func TestSparrowEnthusiast(t *testing.T) {
	s := newSim(t)
	s.p.Def = SparrowDef
	s.prog.AddDistance(SparrowDef, SparrowEnthusiastKm-0.05)
	s.place(V(-500, -260, 0))
	s.driveTo(-500+40, -260, 0, 20)
	if s.ach[AchSparrowEnthusiast] {
		t.Fatal("40 m short of 50 km should not unlock it")
	}
	s.driveTo(-500+120, -260, 0, 20)
	if !s.ach[AchSparrowEnthusiast] {
		t.Fatalf("50 km should unlock Sparrow Enthusiast (have %.3f)", s.prog.Distance(SparrowDef))
	}
	// Teleports don't count as driving.
	before := s.prog.Distance(SparrowDef)
	s.place(V(300, 300, 0))
	if math.Abs(s.prog.Distance(SparrowDef)-before) > 0.001 {
		t.Fatal("a teleport counted as distance")
	}
}

func TestJSONPositionsAreArrays(t *testing.T) {
	tgt := V(1, 2, 3)
	v := View{Active: "x", Target: &tgt, Markers: []Marker{{Kind: "gate", Pos: V(4, 5, 6), Alpha: 1}}, Ghost: &Ghost{Pos: V(7, 8, 9), Yaw: 1}}
	b, err := json.Marshal(v)
	if err != nil {
		t.Fatal(err)
	}
	want := `"target":[1,2,3]`
	for _, w := range []string{want, `"pos":[4,5,6]`, `"pos":[7,8,9]`, `"kind":"gate"`, `"active":"x"`} {
		if !strings.Contains(string(b), w) {
			t.Fatalf("JSON %s lacks %s", b, w)
		}
	}
}
