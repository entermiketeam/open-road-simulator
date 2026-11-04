package traffic

import (
	"math"
	"testing"

	. "openroad/sim/mathx"
	"openroad/sim/vehicle"
	"openroad/sim/world"
)

type runStats struct {
	cars, spawned, removed, wrecks int
	meters                         float64 // distance driven by all traffic
	onRoad, samples                int
	reds, redRunners               int
}

// simulate runs traffic on a map for seconds of simulated time around a
// fixed focus (a parked player car at the first spawn).
func simulate(t *testing.T, mapName string, set Settings, seconds float64) runStats {
	t.Helper()
	w, err := world.New(mapName)
	if err != nil {
		t.Fatal(err)
	}
	player, _ := w.Spawn("sedan", "")
	w.With(player, func(v *vehicle.Vehicle) { v.Input.Handbrake = 1 })
	var focus Vec3
	w.With(player, func(v *vehicle.Vehicle) { focus = v.Frame.C })
	m := New(w, 7)
	m.Apply(set)
	var st runStats
	last := map[int32]Vec3{}
	steps := int(seconds / 0.02)
	for i := 0; i < steps; i++ {
		w.Step(0.02)
		m.Update(0.02, focus, player)
		if i%25 != 0 {
			continue
		}
		for _, c := range m.Cars() {
			w.With(c.ID, func(v *vehicle.Vehicle) {
				p := v.Frame.C
				if q, ok := last[c.ID]; ok && p.Dist(q) < 40 {
					st.meters += math.Hypot(p.X-q.X, p.Y-q.Y)
				}
				last[c.ID] = p
				if ri, _ := w.Env.RoadAt(p.X, p.Y); ri >= 0 {
					st.onRoad++
				}
				st.samples++
			})
		}
	}
	for _, c := range m.Cars() {
		if c.State == "wreck" {
			st.wrecks++
		}
	}
	st.cars, st.spawned, st.removed = len(m.Cars()), m.Spawned, m.Removed
	t.Logf("%s: %d cars (spawned %d, removed %d, wrecks %d), %.1f km driven, on road %.0f%%",
		mapName, st.cars, st.spawned, st.removed, st.wrecks, st.meters/1000, 100*float64(st.onRoad)/math.Max(1, float64(st.samples)))
	return st
}

// Traffic drives on every kind of map: it spawns up to the target count,
// keeps moving, stays on the roads and rarely crashes.
func TestTrafficDrivesOnMaps(t *testing.T) {
	set := DefaultSettings()
	set.Enabled, set.Density, set.Max = true, "high", 10
	for _, name := range []string{"city", "highway", "mountain", "village", "metro_city", "circuit", "rally_stages", "drag_strip"} {
		t.Run(name, func(t *testing.T) {
			st := simulate(t, name, set, 60)
			if st.spawned < 4 {
				t.Fatalf("only %d cars spawned", st.spawned)
			}
			perCar := st.meters / float64(max(st.spawned, 1))
			if perCar < 150 {
				t.Errorf("traffic barely moves: %.0f m per car in 60 s", perCar)
			}
			if frac := float64(st.onRoad) / float64(max(st.samples, 1)); frac < 0.9 {
				t.Errorf("traffic off the road %.0f%% of the time", 100*(1-frac))
			}
			if st.wrecks > st.spawned/3 {
				t.Errorf("%d of %d cars wrecked", st.wrecks, st.spawned)
			}
		})
	}
}

// Cars stop at red lights and do not run them.
func TestTrafficLights(t *testing.T) {
	w, _ := world.New("city")
	player, _ := w.Spawn("sedan", "")
	var focus Vec3
	w.With(player, func(v *vehicle.Vehicle) { focus = v.Frame.C; v.Input.Handbrake = 1 })
	m := New(w, 3)
	set := DefaultSettings()
	set.Enabled, set.Density, set.Max = true, "very_high", 16
	m.Apply(set)
	waits, runners := 0, 0
	redSince := map[int32]float64{}
	ran := map[[2]int]bool{}
	for i := 0; i < 4500; i++ {
		w.Step(0.02)
		m.Update(0.02, focus, player)
		now := w.SimTime()
		for _, c := range m.Cars() {
			j, dj := c.nextJunction()
			if j < 0 || !m.net.Junctions[j].Signal {
				continue
			}
			green, amber := m.net.SignalState(j, c.road, now)
			if green || amber {
				delete(redSince, c.ID)
				continue
			}
			if _, ok := redSince[c.ID]; !ok {
				redSince[c.ID] = now
			}
			var sp float64
			w.With(c.ID, func(v *vehicle.Vehicle) { sp = v.ForwardSpeed() })
			stop := dj - (m.net.JunctionWidth(j)/2 + 4.5)
			if c.State == "wait" && stop < 3 && sp < 0.5 && i%50 == 0 {
				waits++
			}
			if stop < -1.5 && stop > -4 && sp > 3 && now-redSince[c.ID] > 2.5 {
				key := [2]int{int(c.ID), j}
				if !ran[key] {
					ran[key] = true
					runners++
					t.Logf("car %d (%s) ran red at junction %d: red %.1f s, speed %.1f, state %s, gliding %v, stop %.1f, plan %v", c.ID, c.Def, j, now-redSince[c.ID], sp, c.State, c.kin, stop, c.plan != nil)
				}
			}
		}
	}
	t.Logf("waiting-at-red samples %d, red-light runners %d", waits, runners)
	if waits == 0 {
		t.Fatal("no car ever stopped at a red light")
	}
	if runners > 1 {
		t.Fatalf("%d cars ran red lights", runners)
	}
}

// Settings: off removes every car; the maximum and variety are honoured.
func TestTrafficSettings(t *testing.T) {
	w, _ := world.New("highway")
	player, _ := w.Spawn("sedan", "")
	var focus Vec3
	w.With(player, func(v *vehicle.Vehicle) { focus = v.Frame.C; v.Input.Handbrake = 1 })
	m := New(w, 5)
	if m.Target() != 0 || DefaultSettings().Enabled {
		t.Fatal("traffic must be off by default")
	}
	set := DefaultSettings()
	set.Enabled, set.Density, set.Max, set.Variety = true, "very_high", 6, "low"
	m.Apply(set)
	for i := 0; i < 600; i++ {
		w.Step(0.02)
		m.Update(0.02, focus, player)
	}
	if n := len(m.Cars()); n == 0 || n > 6 {
		t.Fatalf("%d cars with a maximum of 6", n)
	}
	for _, c := range m.Cars() {
		if c.Def != "hatchback" && c.Def != "sedan" && c.Def != "wagon" {
			t.Fatalf("low variety spawned a %s", c.Def)
		}
	}
	before := len(w.IDs())
	set.Enabled = false
	m.Apply(set)
	if len(m.Cars()) != 0 || len(w.IDs()) != before-6 && len(w.IDs()) != 1 {
		t.Fatalf("disabling left %d traffic cars (%d vehicles in the world)", len(m.Cars()), len(w.IDs()))
	}
	if !w.With(player, func(*vehicle.Vehicle) {}) {
		t.Fatal("disabling traffic removed the player")
	}
}

// A traffic car hit by the player deforms through the soft-body physics
// and its driver stops.
func TestTrafficCrashIsPhysical(t *testing.T) {
	w, _ := world.New("highway")
	player, _ := w.Spawn("pickup", "")
	var focus Vec3
	w.With(player, func(v *vehicle.Vehicle) { focus = v.Frame.C; v.Input.Handbrake = 1 })
	m := New(w, 9)
	set := DefaultSettings()
	set.Enabled, set.Max = true, 1
	m.Apply(set)
	for i := 0; i < 400 && len(m.Cars()) == 0; i++ {
		w.Step(0.02)
		m.Update(0.02, focus, player)
	}
	if len(m.Cars()) == 0 {
		t.Fatal("no traffic spawned")
	}
	c := m.Cars()[0]
	// Put the player's pickup behind the traffic car and ram it at 60 km/h.
	var p, f Vec3
	w.With(c.ID, func(v *vehicle.Vehicle) { p, f = v.Frame.C, v.Frame.Dir(V(1, 0, 0)) })
	w.Remove(player)
	player, _ = w.SpawnAt("pickup", p.Sub(f.Scale(25)), math.Atan2(f.Y, f.X))
	speedNow := 0.0
	w.With(c.ID, func(v *vehicle.Vehicle) { speedNow = v.ForwardSpeed() })
	w.With(player, func(v *vehicle.Vehicle) { v.Launch(speedNow + 17) })
	maxDmg, reacted := 0.0, false
	for i := 0; i < 300; i++ {
		w.Step(0.02)
		w.With(player, func(v *vehicle.Vehicle) { focus = v.Frame.C })
		m.Update(0.02, focus, player)
		if m.IsTraffic(c.ID) == nil {
			break
		}
		w.With(c.ID, func(v *vehicle.Vehicle) { maxDmg = math.Max(maxDmg, v.Damage.Overall) })
		reacted = reacted || c.State == "crashed" || c.State == "wreck"
	}
	if maxDmg < 0.03 {
		t.Fatalf("rear-ended traffic car took only %.0f%% damage", maxDmg*100)
	}
	if !reacted {
		t.Fatalf("driver did not react to the crash (damage %.0f%%, state %s)", maxDmg*100, c.State)
	}
	t.Logf("traffic car damage %.0f%%, driver state %s", maxDmg*100, c.State)
}
