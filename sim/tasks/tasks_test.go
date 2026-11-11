package tasks

import (
	"math"
	"testing"

	"openroad/sim/env"
	. "openroad/sim/mathx"
	"openroad/sim/progress"
	"openroad/sim/vehicle"
	"openroad/sim/world"
)

// Every map has a board of tasks with unique ids, and each kind appears
// only where the map supports it.
func TestEveryMapHasTasks(t *testing.T) {
	seen := map[string]bool{}
	for _, m := range env.MapNames {
		e, _ := env.Build(m)
		ts := ForMap(e, m)
		if len(ts) < 3 {
			t.Fatalf("%s: only %d tasks", m, len(ts))
		}
		for _, k := range ts {
			if seen[k.ID] {
				t.Fatalf("duplicate task id %s", k.ID)
			}
			seen[k.ID] = true
			if k.Kind == Reach && len(e.SideContacts(k.Target.Add(V(0, 0, 1)), 1, nil)) > 0 {
				t.Fatalf("%s: reach target inside a prop", k.ID)
			}
		}
	}
}

// speedRunFrom is where a car can wind up on each map (found by driving
// from every spawn point).
var speedRunFrom = map[string]string{
	"proving_ground": "start", "open_world": "airstrip", "valley": "proving_ground", "city": "parking_lot",
	"forest": "gravel_trail", "mountain": "halfway", "village": "country_road", "offroad": "base_camp",
	"industrial": "main_gate", "forgotten_forest": "trailhead", "metro_city": "expressway", "highway": "town_exit",
	"drag_strip": "return_road", "drift_park": "drift_loop", "rally_stages": "ss1_gravel", "circuit": "pit_lane",
	"badlands": "trailhead",
}

// drive runs a task with a simple driver until it completes or time runs out.
func drive(t *testing.T, w *world.World, m *Manager, mapName string, id int32, task string, seconds float64, ctl func(v *vehicle.Vehicle, tm float64)) bool {
	t.Helper()
	snap := func() *Player {
		var p *Player
		w.With(id, func(v *vehicle.Vehicle) {
			contact := 0
			for _, wh := range v.Wheels {
				if wh.Contact {
					contact++
				}
			}
			p = &Player{Vehicle: id, Pos: v.Frame.C, Vel: v.Frame.V, Fwd: v.Frame.Dir(V(1, 0, 0)), Speed: v.Frame.V.Len(),
				Wheels: len(v.Wheels), Contact: contact, Brake: v.Input.Brake, Resets: v.Resets}
		})
		return p
	}
	if err := m.Start(w.Env, mapName, task, snap()); err != nil {
		t.Fatal(err)
	}
	for tm := 0.0; tm < seconds; tm += 0.02 {
		w.With(id, func(v *vehicle.Vehicle) { ctl(v, tm) })
		w.Step(0.02)
		m.Update(Ctx{Map: mapName, Player: snap(), Dt: 0.02})
		if m.Active() == "" {
			return m.prog.Mission("task:" + task).Completed
		}
	}
	return false
}

// The speed run is possible on every map: a driver holding its heading
// at full throttle from a good starting point reaches the target.
func TestSpeedTasksArePossible(t *testing.T) {
	for _, mapName := range env.MapNames {
		w, _ := world.New(mapName)
		id, _ := w.Spawn("sports", speedRunFrom[mapName])
		w.Step(1)
		var yaw0 float64
		w.With(id, func(v *vehicle.Vehicle) { f := v.Frame.Dir(V(1, 0, 0)); yaw0 = math.Atan2(f.Y, f.X) })
		m := New(progress.Open(""))
		ok := drive(t, w, m, mapName, id, mapName+":speed", 20, func(v *vehicle.Vehicle, _ float64) {
			f := v.Frame.Dir(V(1, 0, 0))
			v.Input = vehicle.Input{Throttle: 1, Steer: Clamp(-math.Remainder(math.Atan2(f.Y, f.X)-yaw0, 2*math.Pi)*3, -1, 1)}
		})
		if !ok {
			t.Errorf("%s: the speed run (%.0f km/h) was not reached", mapName, speedFor[mapName])
		}
	}
}

// The jump, the emergency stop, the distance and reaching a place all
// complete when really done, and are recorded.
func TestTasksCompleteWhenDone(t *testing.T) {
	prog := progress.Open("")
	m := New(prog)

	w, _ := world.New("proving_ground") // the table-top jump, with a run-up down the lane
	id, _ := w.SpawnAt("sedan", V(-120, 60, 0), 0)
	w.Step(1)
	if !drive(t, w, m, "proving_ground", id, "proving_ground:airtime", 12, func(v *vehicle.Vehicle, _ float64) {
		v.Input = vehicle.Input{Throttle: 1}
	}) {
		t.Error("clearing the table-top jump did not count as one second of air")
	}

	w, _ = world.New("drag_strip") // emergency stop from 85 km/h
	sp := w.Env.SafeSpawn(w.Env.SpawnByName("start_line"))
	id, _ = w.SpawnAt("sedan", sp.Pos, sp.Yaw)
	w.Step(1)
	if !drive(t, w, m, "drag_strip", id, "drag_strip:brake", 30, func(v *vehicle.Vehicle, _ float64) {
		if v.ForwardSpeed()*3.6 < 85 && v.Input.Brake == 0 {
			v.Input = vehicle.Input{Throttle: 1}
		} else {
			v.Input = vehicle.Input{Brake: 1}
		}
	}) {
		t.Error("a full stop from 85 km/h did not count")
	}

	w, _ = world.New("drift_park") // 2 km of circles on the skid pad
	id, _ = w.Spawn("sedan", "skid_pad")
	w.Step(1)
	if !drive(t, w, m, "drift_park", id, "drift_park:distance", 240, func(v *vehicle.Vehicle, _ float64) {
		v.Input = vehicle.Input{Throttle: Clamp((12-v.ForwardSpeed())*0.3, 0, 1), Steer: 0.3}
	}) {
		t.Error("2 km of driving did not complete the distance task")
	}

	w, _ = world.New("circuit")
	ts := m.Board(w.Env, "circuit")
	var reach Task
	for _, k := range ts {
		if k.Kind == Reach {
			reach = k
		}
	}
	id, _ = w.SpawnAt("sedan", reach.Target.Add(V(-30, 0, 0)), 0) // a car just short of the target
	w.Step(1)
	if !drive(t, w, m, "circuit", id, reach.ID, 30, func(v *vehicle.Vehicle, _ float64) {
		v.Input = vehicle.Input{Throttle: Clamp((8-v.ForwardSpeed())*0.3, 0, 1)}
	}) {
		t.Errorf("driving into %s's target did not complete it", reach.ID)
	}
	for _, id := range []string{"proving_ground:airtime", "drag_strip:brake", "drift_park:distance", reach.ID} {
		if r := prog.Mission("task:" + id); !r.Completed || r.Attempts != 1 || r.Best <= 0 {
			t.Errorf("%s not recorded: %+v", id, r)
		}
	}
}

// Records of the removed drift task are deleted from old save files.
func TestDriftTaskRecordsRemoved(t *testing.T) {
	path := t.TempDir() + "/progress.json"
	prog := progress.Open(path)
	prog.UpdateMission("task:drift_park:drift", func(r *progress.Mission) { r.Completed = true })
	prog.UpdateMission("task:circuit:drift", func(r *progress.Mission) { r.Attempts = 2 })
	if err := prog.Save(); err != nil {
		t.Fatal(err)
	}
	New(progress.Open(path))
	again := progress.Open(path)
	for _, id := range obsolete {
		if _, ok := again.Missions[id]; ok {
			t.Errorf("%s still saved", id)
		}
	}
}
