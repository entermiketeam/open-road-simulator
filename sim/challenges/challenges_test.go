package challenges

import (
	"math"
	"testing"

	. "openroad/sim/mathx"
	"openroad/sim/progress"
	"openroad/sim/vehicle"
	"openroad/sim/world"
)

// pilot drives a car along a line: pure pursuit 10 m ahead, with a speed
// limit from the bend ahead (lateral grip latG), full power elsewhere.
func pilot(line []Vec3, latG float64) func(v *vehicle.Vehicle) {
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
			if math.Hypot(line[i].X-c.X, line[i].Y-c.Y) > 10 {
				tg = line[i]
				break
			}
		}
		// The bends over the next 300 m (braking distance) set the speed.
		want, acc := 60.0, 0.0
		for i := k + 1; i+1 < len(line) && acc < 300; i++ {
			acc += math.Hypot(line[i].X-line[i-1].X, line[i].Y-line[i-1].Y)
			a, b, d := line[max(i-3, 0)], line[i], line[min(i+3, len(line)-1)]
			ang := math.Abs(math.Remainder(math.Atan2(d.Y-b.Y, d.X-b.X)-math.Atan2(b.Y-a.Y, b.X-a.X), 2*math.Pi))
			if l := math.Hypot(b.X-a.X, b.Y-a.Y) + math.Hypot(d.X-b.X, d.Y-b.Y); ang > 1e-3 {
				vc := math.Sqrt(latG * 9.81 * l / ang)
				want = math.Min(want, math.Sqrt(vc*vc+2*4*acc)) // can still brake to it
			}
		}
		f := v.Frame.Dir(V(1, 0, 0))
		ang := math.Remainder(math.Atan2(tg.Y-c.Y, tg.X-c.X)-math.Atan2(f.Y, f.X), 2*math.Pi)
		sp := v.ForwardSpeed()
		v.Input = vehicle.Input{Throttle: Clamp((want-sp)*0.5, 0, 1), Steer: Clamp(ang*2.5, -1, 1)}
		if sp > want+1 {
			v.Input = vehicle.Input{Brake: Clamp((sp-want)*0.3, 0, 1), Steer: Clamp(ang*2.5, -1, 1)}
		}
	}
}

// Every challenge can be finished by a capable driver: its route is
// drivable in its vehicle and every arch counts. The times show the medal
// limits are within reach.
func TestChallengesFinish(t *testing.T) {
	for i, s := range Specs {
		w, err := world.New(s.Map)
		if err != nil {
			t.Fatal(err)
		}
		pos, yaw := StartPose(w.Env, i)
		id, err := w.SpawnAt(s.Vehicle, pos, yaw)
		if err != nil {
			t.Fatal(err)
		}
		w.Step(1)
		m := New(progress.Open(""))
		m.Begin(i, w, id)
		latG := map[string]float64{Circuit: 0.5, Quarter: 0.8, Mountain: 0.8}[s.ID] // how hard the test driver dares to corner
		drive := pilot(m.run.route.Line, latG)
		var gates int
		for tm := 0.0; tm < 400 && m.Active() >= 0; tm += 0.02 {
			w.With(id, func(v *vehicle.Vehicle) { drive(v) })
			w.Step(0.02)
			m.Update(Ctx{World: w, Map: s.Map, Player: id, Dt: 0.02})
			if m.run != nil {
				gates = m.run.gate
			}
		}
		r := m.LastResult()
		if r == nil {
			t.Errorf("%s: not finished (%d of %d arches)", s.Title, gates, len(RouteFor(w.Env, s.ID).Gates))
			continue
		}
		t.Logf("%s: %d arches, %+v", s.Title, len(RouteFor(w.Env, s.ID).Gates), r.Stats)
		if rec := m.prog.Mission(s.ID); !rec.Completed || rec.Best <= 0 || m.prog.Stat(s.ID+"_medal") < float64(r.Stars) {
			t.Errorf("%s: record not saved: %+v", s.Title, rec)
		}
	}
}

// The race is lost if the rival reaches the top arch first.
func TestRivalWinsIfYouDont(t *testing.T) {
	i := Index(Mountain)
	w, _ := world.New(Specs[i].Map)
	pos, yaw := StartPose(w.Env, i)
	id, _ := w.SpawnAt(Specs[i].Vehicle, pos, yaw)
	m := New(progress.Open(""))
	m.Begin(i, w, id)
	finish := m.run.rival.finish
	lost := false
	for tm := 0.0; tm < finish+2 && !lost; tm += 0.1 {
		w.Step(0.1)
		_, evs := m.Update(Ctx{World: w, Map: Specs[i].Map, Player: id, Dt: 0.1})
		for _, e := range evs {
			lost = lost || e.Kind == "failed"
		}
	}
	if !lost || m.LastResult() != nil {
		t.Fatalf("standing still did not lose the race (rival finish %.0f s)", finish)
	}
}
