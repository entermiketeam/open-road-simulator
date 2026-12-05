package main

import (
	"math"
	"sort"
	"testing"
	"time"

	. "openroad/sim/mathx"
	"openroad/sim/vehicle"
)

// The game must stay playable: the controls reach the car, it drives,
// brakes and steers, and the frames keep coming however busy the world is.

// framesFor sends the browser's frames (one every 1/30 s) with the given
// input for sec seconds.
func (s *server) framesFor(t *testing.T, in map[string]any, sec float64) {
	t.Helper()
	for i := 0; i < int(sec*30); i++ {
		s.testFrame(t, map[string]any{"input": in})
		s.w.Step(1.0 / 30)
	}
}

func (s *server) playerSpeed() (sp float64) {
	s.w.With(s.player, func(v *vehicle.Vehicle) { sp = v.ForwardSpeed() * 3.6 })
	return
}

func (s *server) playerYaw() (y float64) {
	s.w.With(s.player, func(v *vehicle.Vehicle) {
		f := v.Frame.Dir(V(1, 0, 0))
		y = math.Atan2(f.Y, f.X)
	})
	return
}

// Every vehicle the player can pick drives off when the throttle is held,
// stops on the brake and turns with the wheel, all through the same frame
// requests the browser sends.
func TestEveryVehicleDrivesBrakesSteers(t *testing.T) {
	if testing.Short() {
		t.Skip("drives every vehicle")
	}
	for _, id := range vehicle.IDs() {
		t.Run(id, func(t *testing.T) {
			t.Parallel()
			start := func() *server {
				s := newServer(t.TempDir()+"/a.json", t.TempDir()+"/p.json", false)
				if err := s.loadMap("proving_ground", id); err != nil {
					t.Fatal(err)
				}
				s.framesFor(t, map[string]any{}, 1)
				return s
			}
			s := start()
			s.framesFor(t, map[string]any{"throttle": 1}, 6)
			speed := s.playerSpeed()
			s.framesFor(t, map[string]any{"brake": 1}, 2.5)
			braked := s.playerSpeed()
			decel := (speed - braked) / 3.6 / 2.5

			s = start()
			y0 := s.playerYaw()
			s.framesFor(t, map[string]any{"throttle": 0.5, "steer": 1}, 4)
			turned := math.Abs(math.Remainder(s.playerYaw()-y0, 2*math.Pi)) * 180 / math.Pi

			t.Logf("6 s throttle %.0f km/h; brake %.0f -> %.1f km/h in 2.5 s (%.1f m/s²); full lock from rest: %.0f° in 4 s", speed, speed, braked, decel, turned)
			if speed < 25 {
				t.Errorf("full throttle for 6 s: only %.1f km/h", speed)
			}
			if math.Abs(braked) > 3 && decel < 6 {
				t.Errorf("full brake: %.0f -> %.1f km/h in 2.5 s (%.1f m/s²)", speed, braked, decel)
			}
			if turned < 30 {
				t.Errorf("4 s at full lock turned only %.0f°", turned)
			}
		})
	}
}

// A second browser tab (an old one that reconnected after a restart, or a
// second window) keeps polling with no keys pressed. It must not take the
// controls from the tab the player is driving with.
func TestUnfocusedTabCannotOverrideControls(t *testing.T) {
	s := newTestServer(t, t.TempDir(), "proving_ground")
	for i := 0; i < 30; i++ {
		s.testFrame(t, map[string]any{"client": "a", "focus": true, "input": map[string]any{}})
		s.w.Step(1.0 / 30)
	}
	for i := 0; i < 150; i++ {
		s.testFrame(t, map[string]any{"client": "a", "focus": true, "input": map[string]any{"throttle": 1}})
		s.testFrame(t, map[string]any{"client": "b", "focus": false, "input": map[string]any{}})
		s.w.Step(1.0 / 30)
	}
	var sp float64
	s.w.With(s.player, func(v *vehicle.Vehicle) { sp = v.ForwardSpeed() * 3.6 })
	if sp < 40 {
		t.Fatalf("with an idle second tab polling, 5 s of throttle reached only %.1f km/h", sp)
	}
	// With no focused tab at all, a single unfocused window still drives.
	s2 := newTestServer(t, t.TempDir(), "proving_ground")
	for i := 0; i < 120; i++ {
		s2.testFrame(t, map[string]any{"client": "c", "focus": false, "input": map[string]any{"throttle": 1}})
		s2.w.Step(1.0 / 30)
	}
	s2.w.With(s2.player, func(v *vehicle.Vehicle) { sp = v.ForwardSpeed() * 3.6 })
	if sp < 20 {
		t.Fatalf("an unfocused single window lost its controls: %.1f km/h", sp)
	}
}

// With the physics busy (several cars driving), frames still come back
// quickly: the physics loop lets them through instead of the frame queuing
// behind long batches of substeps (which froze the game).
func TestFramesStayResponsiveUnderLoad(t *testing.T) {
	if testing.Short() {
		t.Skip("runs the real-time physics loop")
	}
	s := newTestServer(t, t.TempDir(), "proving_ground")
	var ids []int32
	for i := 0; i < 6; i++ {
		id, err := s.w.SpawnAt("pickup", V(-120+float64(i%3)*12, -60+float64(i/3)*12, 0.5), 0)
		if err != nil {
			t.Fatal(err)
		}
		ids = append(ids, id)
	}
	stop := make(chan bool)
	defer close(stop)
	go func() { // keep them driving, so they stay awake
		for {
			select {
			case <-stop:
				return
			default:
			}
			for _, id := range ids {
				s.w.With(id, func(v *vehicle.Vehicle) { v.Input = vehicle.Input{Throttle: 0.3, Steer: 0.5} })
			}
			time.Sleep(50 * time.Millisecond)
		}
	}()
	go s.simLoop()
	defer s.halt.Store(true)
	var lat []time.Duration
	for i := 0; i < 60; i++ {
		f0 := time.Now()
		s.testFrame(t, map[string]any{"input": map[string]any{"throttle": 1}})
		lat = append(lat, time.Since(f0))
		time.Sleep(16 * time.Millisecond)
	}
	sort.Slice(lat, func(i, j int) bool { return lat[i] < lat[j] })
	p95 := lat[len(lat)*95/100]
	t.Logf("frame latency with 7 cars: median %v, p95 %v", lat[len(lat)/2], p95)
	if p95 > 100*time.Millisecond {
		t.Fatalf("frames stall under load: p95 %v", p95)
	}
}

// The ignition key (I) stops the engine and starts it again: off, the
// throttle does nothing; on, the engine cranks to idle and the car drives.
func TestIgnitionStopsAndStartsTheEngine(t *testing.T) {
	s := newTestServer(t, t.TempDir(), "proving_ground")
	s.framesFor(t, map[string]any{}, 1)
	running := func() (r bool) {
		s.w.With(s.player, func(v *vehicle.Vehicle) { r = v.EngineRunning() })
		return
	}
	if !running() {
		t.Fatal("the engine is not running at the start")
	}
	s.testFrame(t, map[string]any{"cmds": []map[string]any{{"cmd": "ignition"}}})
	s.framesFor(t, map[string]any{}, 2)
	s.framesFor(t, map[string]any{"throttle": 1}, 3)
	if running() || s.playerSpeed() > 3 {
		t.Fatalf("ignition off: running %v, %.1f km/h on the throttle", running(), s.playerSpeed())
	}
	s.testFrame(t, map[string]any{"cmds": []map[string]any{{"cmd": "ignition"}}})
	s.framesFor(t, map[string]any{}, 1)
	if !running() {
		t.Fatal("ignition on: the engine did not start")
	}
	s.framesFor(t, map[string]any{"throttle": 1}, 4)
	if sp := s.playerSpeed(); sp < 25 {
		t.Fatalf("after restarting, 4 s of throttle reached only %.1f km/h", sp)
	}
}
