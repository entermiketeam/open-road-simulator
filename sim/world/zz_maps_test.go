package world

import (
	"fmt"
	"math"
	"testing"

	"openroad/sim/env"
	. "openroad/sim/mathx"
	"openroad/sim/vehicle"
)

func TestDbgSpawnAllMaps(t *testing.T) {
	for _, m := range env.MapNames {
		w, _ := New(m)
		id, _ := w.Spawn("sedan", "")
		for i := 0; i < 100; i++ {
			w.Step(0.02)
		}
		var start, f0 Vec3
		w.With(id, func(v *vehicle.Vehicle) { start, f0 = v.Frame.C, v.Frame.Dir(V(1, 0, 0)) })
		for i := 0; i < 200; i++ {
			w.With(id, func(v *vehicle.Vehicle) { v.Input = vehicle.Input{Throttle: 0.5} })
			w.Step(0.02)
		}
		var moved, yaw0, yaw1 float64
		var slope float64
		w.With(id, func(v *vehicle.Vehicle) {
			moved = math.Hypot(v.Frame.C.X-start.X, v.Frame.C.Y-start.Y)
			f := v.Frame.Dir(V(1, 0, 0))
			yaw0 = math.Atan2(f.Y, f.X)
			slope = math.Asin(Clamp(f0.Z, -1, 1)) * 180 / math.Pi
		})
		for i := 0; i < 75; i++ {
			w.With(id, func(v *vehicle.Vehicle) { v.Input = vehicle.Input{Throttle: 0.3, Steer: 1} })
			w.Step(0.02)
		}
		w.With(id, func(v *vehicle.Vehicle) { f := v.Frame.Dir(V(1, 0, 0)); yaw1 = math.Atan2(f.Y, f.X) })
		turn := math.Remainder(yaw1-yaw0, 2*math.Pi) * 180 / math.Pi
		fmt.Printf("%-16s straight %4.0f m in 4 s (start slope %.0f°), turned %.0f° left\n", m, moved, slope, turn)
	}
}
