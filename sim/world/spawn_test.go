package world

import (
	"math"
	"testing"

	"openroad/sim/env"
	. "openroad/sim/mathx"
	"openroad/sim/vehicle"
)

// Every spawn point of every map is drivable: the car lands on all four
// wheels on the surface (not under it, not hanging), upright and level,
// carries its weight on its springs, drives off under power and steers.
func TestEveryMapSpawnIsDrivable(t *testing.T) {
	for _, m := range env.MapNames {
		e, err := env.Build(m)
		if err != nil {
			t.Fatal(err)
		}
		for _, s := range e.Spawns {
			t.Run(m+"/"+s.Name, func(t *testing.T) {
				w, _ := New(m)
				id, err := w.Spawn("sedan", s.Name)
				if err != nil {
					t.Fatal(err)
				}
				for i := 0; i < 75; i++ {
					w.Step(0.02)
				}
				var start Vec3
				ok := w.With(id, func(v *vehicle.Vehicle) {
					load := 0.0
					for _, wh := range v.Wheels {
						if !wh.Contact {
							t.Fatalf("wheel %d/%d not on the ground", wh.Axle, wh.Side)
						}
						if wh.S <= 0.005 || wh.S >= wh.Def.Travel-0.005 {
							t.Fatalf("wheel %d/%d suspension at its limit (%.3f of %.3f)", wh.Axle, wh.Side, wh.S, wh.Def.Travel)
						}
						load += wh.Load
					}
					if want := v.Def.Mass * 9.81; math.Abs(load-want)/want > 0.15 {
						t.Fatalf("wheels carry %.0f N of %.0f N", load, want)
					}
					if up := v.Frame.Dir(V(0, 0, 1)).Z; up < 0.99 {
						t.Fatalf("not level after spawning: up.z %.3f", up)
					}
					g := w.Env.Ground(v.Frame.C.Add(V(0, 0, 2))).Point.Z
					if h := v.Frame.C.Z - g; h < 0.2 || h > 1.2 {
						t.Fatalf("body %.2f m above the ground", h)
					}
					start = v.Frame.C
				})
				if !ok {
					t.Fatal("vehicle missing")
				}
				for i := 0; i < 200; i++ { // full throttle, wheel straight
					w.With(id, func(v *vehicle.Vehicle) { v.Input = vehicle.Input{Throttle: 1} })
					w.Step(0.02)
				}
				var moved, yaw0 float64
				w.With(id, func(v *vehicle.Vehicle) {
					moved = math.Hypot(v.Frame.C.X-start.X, v.Frame.C.Y-start.Y)
					f := v.Frame.Dir(V(1, 0, 0))
					yaw0 = math.Atan2(f.Y, f.X)
				})
				if moved < 6 {
					t.Fatalf("drove only %.1f m in 4 s at full throttle", moved)
				}
				for i := 0; i < 75; i++ { // then steer left
					w.With(id, func(v *vehicle.Vehicle) { v.Input = vehicle.Input{Throttle: 0.3, Steer: 1} })
					w.Step(0.02)
				}
				var turn float64
				w.With(id, func(v *vehicle.Vehicle) {
					f := v.Frame.Dir(V(1, 0, 0))
					turn = math.Remainder(math.Atan2(f.Y, f.X)-yaw0, 2*math.Pi) * 180 / math.Pi
				})
				if turn < 10 {
					t.Fatalf("steering left turned the car %.0f°", turn)
				}
			})
		}
	}
}
