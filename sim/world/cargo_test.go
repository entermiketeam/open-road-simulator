package world

import (
	"math"
	"testing"
	"time"

	. "openroad/sim/mathx"
	"openroad/sim/vehicle"
)

// inBed counts the boxes still in the vehicle's bed.
func inBed(w *World, id int32) int {
	n := 0
	boxes := w.CargoOf(id)
	w.With(id, func(v *vehicle.Vehicle) {
		for _, p := range boxes {
			if v.InBed(p) {
				n++
			}
		}
	})
	return n
}

// Cargo boxes are real soft bodies: stacked in the (cage-less) Sparrow's
// bed they settle and stay put under careful driving, but bumps taken fast
// throw some of them out.
func TestCargoBoxesRideAndFall(t *testing.T) {
	w, _ := New("proving_ground")
	id, _ := w.SpawnAt("sparrow@rm=bed_cage", V(-120, -85, 0), 0)
	w.Step(0.5)
	ids := w.LoadCargo(id, 16, 0.12, 5)
	if len(ids) != 16 {
		t.Fatalf("loaded %d boxes", len(ids))
	}
	t0 := time.Now()
	for i := 0; i < 100; i++ {
		w.Step(0.02)
	}
	if n := inBed(w, id); n != 16 {
		t.Fatalf("only %d of 16 boxes settled in the bed", n)
	}
	// Careful driving: gentle throttle up to ~25 km/h, then a soft stop.
	for i := 0; i < 400; i++ {
		w.With(id, func(v *vehicle.Vehicle) {
			v.Input.Throttle = Clamp((7-v.ForwardSpeed())*0.15, 0, 0.4)
			if i > 300 {
				v.Input.Throttle, v.Input.Brake = 0, 0.25
			}
		})
		w.Step(0.02)
	}
	careful := inBed(w, id)
	t.Logf("careful: %d of 16 in the bed after 8 s (%.1f s real for 10 s simulated)", careful, time.Since(t0).Seconds())
	if careful < 15 {
		t.Fatalf("careful driving lost %d boxes", 16-careful)
	}
	// Rough: the same load over the washboard and speed bumps at 50 km/h.
	w2, _ := New("proving_ground")
	id2, _ := w2.SpawnAt("sparrow@rm=bed_cage", V(-130, 0, 0), 0)
	w2.Step(0.8)
	w2.LoadCargo(id2, 16, 0.12, 5)
	w2.Step(1)
	w2.With(id2, func(v *vehicle.Vehicle) { v.Launch(14) })
	for i := 0; i < 250; i++ {
		w2.With(id2, func(v *vehicle.Vehicle) { v.Input.Throttle = Clamp((14-v.ForwardSpeed())*0.3, 0, 1) })
		w2.Step(0.02)
	}
	rough := inBed(w2, id2)
	t.Logf("washboard and bumps at 50 km/h: %d of 16 still in the bed", rough)
	if rough >= careful {
		t.Fatalf("the bumps threw no boxes out (%d in the bed)", rough)
	}
}

// A load rides a real route steadily even when the game lags: the Sparrow
// takes 16 loose boxes from the village along the depot road, over the new
// river bridge, to the depot, driven at a normal 50 km/h while the world
// is stepped in 0.1 s chunks (10 FPS). The load stays in (static friction
// holds resting boxes, the bed's walls keep them from slipping through)
// and the microtruck never spins itself up.
func TestCargoRidesTheDepotRoadUnderLag(t *testing.T) {
	w, _ := New("open_world")
	line := w.Env.Roads[w.Env.RoadByName("depot_road")].Pts
	d0 := line[3].Sub(line[0])
	id, _ := w.SpawnAt("sparrow@rm=bed_cage", line[0], math.Atan2(d0.Y, d0.X))
	w.Step(1)
	w.LoadCargo(id, 16, 0.12, 5)
	w.Step(1)
	start, maxYaw, done, lastH := inBed(w, id), 0.0, false, math.NaN()
	for tm := 0.0; tm < 140 && !done; tm += 0.1 {
		w.With(id, func(v *vehicle.Vehicle) {
			c := v.Frame.C
			k := 0
			for i := range line {
				if math.Hypot(line[i].X-c.X, line[i].Y-c.Y) < math.Hypot(line[k].X-c.X, line[k].Y-c.Y) {
					k = i
				}
			}
			if k >= len(line)-3 {
				done = true
				return
			}
			tg := line[min(k+3, len(line)-1)]
			f := v.Frame.Dir(V(1, 0, 0))
			ang := math.Remainder(math.Atan2(tg.Y-c.Y, tg.X-c.X)-math.Atan2(f.Y, f.X), 2*math.Pi)
			// (At 10 inputs a second a driver steers more gently: the sharp
			// 60 Hz gain would make any car weave.)
			v.Input = vehicle.Input{Throttle: Clamp((14-v.ForwardSpeed())*0.3, 0, 0.7), Steer: Clamp(ang*1.2, -1, 1)}
			h := math.Atan2(f.Y, f.X) // yaw rate from the heading (Frame.W also carries body vibration)
			if !math.IsNaN(lastH) {
				maxYaw = math.Max(maxYaw, math.Abs(math.Remainder(h-lastH, 2*math.Pi))/0.1)
			}
			lastH = h
		})
		w.Step(0.1)
	}
	end := inBed(w, id)
	t.Logf("%d boxes settled, %d delivered, max yaw rate %.2f rad/s, arrived %v", start, end, maxYaw, done)
	if !done || end < start-2 || maxYaw > 2 {
		t.Fatal("the load should ride the route steadily")
	}
}
