package aircraft

import (
	"math"
	"testing"

	. "openroad/sim/mathx"
)

// Traffic flies over the map; a flight in trouble spirals down near the
// player as a soft body, hits the ground and is left as a wreck, bent and
// broken.
func TestTrafficCrashNearPlayer(t *testing.T) {
	e := openWorld(t)
	player := V(-200, -300, 0)
	tr := NewTraffic(7)
	tr.Force = true
	tr.next = 0
	var mayday, crash *TrafficEvent
	for tm := 0.0; tm < 240 && crash == nil; tm += 0.05 {
		for _, ev := range tr.Step(0.05, e, player) {
			ev := ev
			switch ev.Kind {
			case "mayday":
				mayday = &ev
			case "crash":
				crash = &ev
			}
		}
	}
	if mayday == nil || crash == nil {
		t.Fatalf("no failure and crash (mayday %v, crash %v)", mayday != nil, crash != nil)
	}
	var f *Flight
	for _, x := range tr.Flights {
		if x.Failure != "" {
			f = x
		}
	}
	work := 0.0
	for _, w := range f.Plane.Body.PartWork {
		work += w
	}
	d := math.Hypot(crash.Pos.X-player.X, crash.Pos.Y-player.Y)
	t.Logf("%s: %s; down %.0f m from the player, damage %.2f, plastic work %.0f J, %s", f.Type.Name, f.Failure, d, f.Plane.Damage(), work, f.Plane.Why)
	if d > 2000 || work < 1000 || !f.Plane.Crashed {
		t.Fatal("the stricken aircraft should come down near the player and break up")
	}
}

// Failures are rare: over two hours of traffic (a flight every 25-75 s)
// only a handful of flights are picked to fail, never two within CrashGap.
func TestTrafficCrashesAreRare(t *testing.T) {
	tr := NewTraffic(3)
	flights, fails, last := 0, 0, -1e9
	for tm := 0.0; tm < 7200; tm += 0.5 {
		tr.sinceFail += 0.5
		tr.next -= 0.5
		if tr.next <= 0 {
			flights++
			if tr.roll() {
				fails++
				if tm-last < CrashGap {
					t.Fatalf("two failures %.0f s apart", tm-last)
				}
				last = tm
			}
			tr.next = 25 + tr.rng.Float64()*50
		}
	}
	t.Logf("%d flights, %d failures in 2 h", flights, fails)
	if flights < 80 || fails > 10 {
		t.Fatal("traffic should be regular and failures rare")
	}
}

// Every flight is a soft body: cruising, it holds its course and height
// with its controls; its airframe is the full structure.
func TestTrafficFlightsAreSoftBodies(t *testing.T) {
	e := openWorld(t)
	tr := NewTraffic(11)
	tr.next = 0
	tr.Step(0.02, e, V(0, 0, 0))
	if len(tr.Flights) == 0 || tr.Flights[0].Plane == nil || len(tr.Flights[0].Plane.Body.Beams) < 200 {
		t.Fatal("a flight should be a soft-body aircraft")
	}
	f := tr.Flights[0]
	f.fails = false
	z0, h0 := f.Pos.Z, math.Atan2(f.Dir.Y, f.Dir.X)
	for i := 0; i < 900; i++ { // 15 s
		tr.Step(1.0/60, e, V(0, 0, 0))
	}
	fw := f.Plane.Forward()
	t.Logf("%s after 15 s: height change %.0f m, heading off by %.2f rad, %.0f m/s, damage %.3f", f.Type.Name, f.Pos.Z-z0,
		math.Remainder(math.Atan2(fw.Y, fw.X)-h0, 2*math.Pi), f.Plane.Airspeed(), f.Plane.Damage())
	if math.Abs(f.Pos.Z-z0) > 40 || math.Abs(math.Remainder(math.Atan2(fw.Y, fw.X)-h0, 2*math.Pi)) > 0.15 || f.Plane.Crashed || f.Plane.Damage() > 0.02 {
		t.Fatal("a cruising flight should hold its course and height, unharmed")
	}
}
