package main

import (
	"bytes"
	"encoding/json"
	"math"
	"net/http/httptest"
	"testing"
	"time"

	"openroad/sim/traffic"
	"openroad/sim/vehicle"
)

// newTestServer builds a server as main does, with progress kept in dir.
func newTestServer(t *testing.T, dir, mapName string) *server {
	t.Helper()
	s := newServer(dir+"/achievements.json", dir+"/progress.json", false)
	if err := s.loadMap(mapName, "sedan"); err != nil {
		t.Fatal(err)
	}
	return s
}

// frame posts one frame request and decodes the response.
func (s *server) testFrame(t *testing.T, body any) map[string]any {
	t.Helper()
	b, _ := json.Marshal(body)
	rec := httptest.NewRecorder()
	s.handleFrame(rec, httptest.NewRequest("POST", "/api/frame", bytes.NewReader(b)))
	var out map[string]any
	if err := json.Unmarshal(rec.Body.Bytes(), &out); err != nil {
		t.Fatalf("bad frame: %v", err)
	}
	return out
}

// With traffic on a map with roads the frame handler used to deadlock (it
// read the clock under the world lock as soon as a traffic car existed):
// the game froze on every map but the proving ground.
func TestFramesKeepComingWithTraffic(t *testing.T) {
	s := newTestServer(t, t.TempDir(), "city")
	set := traffic.DefaultSettings()
	set.Enabled = true
	arg, _ := json.Marshal(set)
	done := make(chan int)
	go func() {
		s.testFrame(t, map[string]any{"cmds": []map[string]any{{"cmd": "traffic", "arg": string(arg)}}})
		cars := 0
		for i := 0; i < 100; i++ {
			s.w.Step(0.02)
			f := s.testFrame(t, map[string]any{"input": map[string]any{"Throttle": 0.5}})
			cars = int(f["traffic"].(map[string]any)["count"].(float64))
		}
		done <- cars
	}()
	select {
	case cars := <-done:
		if cars == 0 {
			t.Fatal("no traffic spawned: the test did not exercise traffic cars")
		}
		t.Logf("%d traffic cars, frames kept coming", cars)
	case <-time.After(60 * time.Second):
		t.Fatal("frame handler stuck (deadlock) with traffic on")
	}
}

// Achievements earned by driving are announced in the frame once, and
// survive a restart of the game together with the driving record.
func TestAchievementsPersistAcrossRestarts(t *testing.T) {
	dir := t.TempDir()
	s := newTestServer(t, dir, "proving_ground")
	s.dev = true
	f := s.testFrame(t, map[string]any{"cmds": []map[string]any{{"cmd": "launch", "val": 31}}}) // 112 km/h
	announced := 0
	for i := 0; i < 20; i++ {
		for _, u := range asList(f["unlocked"]) {
			if u.(map[string]any)["id"] == "ton_up" {
				announced++
			}
		}
		s.w.Step(0.02)
		f = s.testFrame(t, map[string]any{})
	}
	if announced != 1 {
		t.Fatalf("Ton Up announced %d times for one run at 112 km/h", announced)
	}
	_ = s.prog.Save()

	s2 := newTestServer(t, dir, "proving_ground") // the game restarted
	f = s2.testFrame(t, map[string]any{})
	unlocked := false
	for _, a := range asList(f["achievements"]) {
		m := a.(map[string]any)
		if m["id"] == "ton_up" {
			unlocked = m["unlocked"].(bool)
		}
	}
	top := f["achievementProgress"].(map[string]any)["ton_up"].(float64)
	if !unlocked || top < 100 {
		t.Fatalf("after a restart: Ton Up unlocked %v, top speed %.0f km/h", unlocked, top)
	}
	for _, u := range asList(f["unlocked"]) {
		if u.(map[string]any)["id"] == "ton_up" {
			t.Fatal("Ton Up announced again after the restart")
		}
	}
}

// A task started from the Tasks page completes through ordinary frames
// (here: stopping at a petrol pump and holding the refuel key) and is
// still recorded after a restart.
func TestRefuelTaskThroughFrames(t *testing.T) {
	dir := t.TempDir()
	s := newTestServer(t, dir, "open_world")
	pump := s.w.Env.Places["fuel"][0]
	id, err := s.w.SpawnAt("sedan", pump, 0)
	if err != nil {
		t.Fatal(err)
	}
	s.w.Remove(s.player)
	s.player = id
	s.w.With(id, func(v *vehicle.Vehicle) { v.Fuel = 5 })
	for i := 0; i < 25; i++ {
		s.w.Step(0.02)
		s.testFrame(t, map[string]any{})
	}
	s.testFrame(t, map[string]any{"cmds": []map[string]any{{"cmd": "task_start", "arg": "open_world:refuel"}}})
	done := false
	for i := 0; i < 400 && !done; i++ {
		s.w.Step(0.02)
		f := s.testFrame(t, map[string]any{"refuel": true})
		for _, e := range asList(f["missionEvents"]) {
			done = done || e.(map[string]any)["kind"] == "completed"
		}
	}
	if !done {
		t.Fatal("refuelling 5 L at a pump did not complete the task")
	}
	s2 := newTestServer(t, dir, "open_world")
	f := s2.testFrame(t, map[string]any{})
	for _, x := range asList(f["tasks"].(map[string]any)["list"]) {
		k := x.(map[string]any)
		if k["id"] == "open_world:refuel" && !k["completed"].(bool) {
			t.Fatal("the completed task was not saved")
		}
	}
}

func asList(x any) []any {
	l, _ := x.([]any)
	return l
}

// The plane through the frame API: called up on the Open World airstrip,
// flown off the runway at full power, climbed out of when stopped, boarded
// again from on foot; on a map without a runway it isn't offered.
func TestPlaneThroughFrames(t *testing.T) {
	s := newTestServer(t, t.TempDir(), "open_world")
	f := s.testFrame(t, map[string]any{"cmds": []map[string]any{{"cmd": "plane"}}})
	p, ok := f["plane"].(map[string]any)
	if !ok || p["flying"] != true {
		t.Fatalf("no plane after the plane command: %v", f["status"])
	}
	alt := 0.0
	for i := 0; i < 1500 && alt < 10; i++ { // 30 s of simulated time at most
		s.w.Step(0.02)
		el := 0.0
		if p["speed"].(float64) > 31 {
			el = 0.3
		}
		f = s.testFrame(t, map[string]any{"fly": map[string]any{"Throttle": 1, "Elevator": el}})
		p = f["plane"].(map[string]any)
		alt = p["alt"].(float64)
		if p["crashed"] == true {
			t.Fatalf("crashed on take-off: %v", p["why"])
		}
	}
	if alt < 10 {
		t.Fatalf("the plane didn't take off (alt %.1f m)", alt)
	}
	if f = s.testFrame(t, map[string]any{"cmds": []map[string]any{{"cmd": "enter_exit"}}}); f["onfoot"] != nil {
		t.Fatal("climbed out of a flying plane")
	}
	// A fresh plane on the runway, stopped: climb out and back in.
	s.testFrame(t, map[string]any{"cmds": []map[string]any{{"cmd": "recover"}}})
	for i := 0; i < 50; i++ {
		s.w.Step(0.02)
		s.testFrame(t, map[string]any{"fly": map[string]any{"Brake": 1}})
	}
	if f = s.testFrame(t, map[string]any{"cmds": []map[string]any{{"cmd": "enter_exit"}}}); f["onfoot"] == nil {
		t.Fatalf("couldn't climb out of the stopped plane: %v", f["status"])
	}
	if f = s.testFrame(t, map[string]any{"cmds": []map[string]any{{"cmd": "enter_exit"}}}); f["plane"].(map[string]any)["flying"] != true {
		t.Fatalf("couldn't get back in: %v", f["status"])
	}
	s.testFrame(t, map[string]any{"cmds": []map[string]any{{"cmd": "map", "arg": "proving_ground"}}})
	if f = s.testFrame(t, map[string]any{"cmds": []map[string]any{{"cmd": "plane"}}}); f["plane"] != nil {
		t.Fatal("a plane on the proving ground, which has no runway")
	}
}

// Dense traffic stays cheap: only cars that could soon reach the player run
// their soft-body physics (at most the budget), the rest glide along their
// lanes, and gliding or parked cars come in the frame as a pose, without
// their nodes. The traffic still drives (it isn't removed or frozen).
func TestTrafficLevelOfDetail(t *testing.T) {
	s := newTestServer(t, t.TempDir(), "open_world")
	set := traffic.DefaultSettings()
	set.Enabled, set.Density, set.Max = true, "very_high", 24
	arg, _ := json.Marshal(set)
	s.testFrame(t, map[string]any{"cmds": []map[string]any{{"cmd": "traffic", "arg": string(arg)}}})
	maxSim, rigid, cars, moved := 0, 0, 0, 0.0
	start := map[float64]float64{}
	for i := 0; i < 900; i++ {
		s.w.Step(1.0 / 60)
		f := s.testFrame(t, map[string]any{"input": map[string]any{"Throttle": 0.3}})
		maxSim = max(maxSim, s.w.SimulatedVehicles())
		if i < 600 {
			continue
		}
		for _, x := range f["vehicles"].([]any) {
			v := x.(map[string]any)
			if v["traffic"] != true {
				continue
			}
			cars++
			if v["rigid"] == true {
				rigid++
				if n, _ := v["nodes"].([]any); len(n) > 0 {
					t.Fatal("a rigid vehicle should come without its nodes")
				}
			}
			id, p := v["id"].(float64), v["pose"].([]any)
			if i == 600 {
				start[id] = p[0].(float64)
			} else if i == 899 {
				if x0, ok := start[id]; ok {
					moved += math.Abs(p[0].(float64) - x0)
				}
			}
		}
	}
	t.Logf("simulated at most %d vehicles; %d of %d traffic car-frames rigid; traffic moved %.0f m in 5 s", maxSim, rigid, cars, moved)
	if maxSim > 1+traffic.MaxSimulated+2 || rigid < cars/2 || moved < 50 {
		t.Fatal("traffic level of detail not working")
	}
}
