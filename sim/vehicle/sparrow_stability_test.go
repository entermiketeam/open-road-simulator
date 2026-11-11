package vehicle

import (
	"math"
	"testing"

	. "openroad/sim/mathx"
)

// The Sparrow's front is one wheel on the centreline (both halves at the
// same point), it turns properly at town speed, and with the standard
// assists it neither rolls over in ordinary manoeuvres nor keeps spinning
// once the wheel is let go.
func TestSparrowSingleFrontWheelAndStability(t *testing.T) {
	d, _ := Lookup("sparrow")
	v := New(d, V(-130, 0, 0), 0)
	if !d.Front.Single || math.Abs(v.Wheels[0].RestHub().Y) > 1e-6 || math.Abs(v.Wheels[1].RestHub().Y) > 1e-6 {
		t.Fatal("the front should be a single centre wheel")
	}
	e := provingGround()
	for _, sc := range []struct {
		name  string
		speed float64
		steer func(tm float64) float64
	}{
		{"full lock at 30 km/h", 8.3, func(tm float64) float64 { return 1 }},
		{"long corner at 60 km/h", 16.7, func(tm float64) float64 { return 1 }},
		{"lane change at 50 km/h", 13.9, func(tm float64) float64 { return map[bool]float64{true: 1, false: -1}[tm < 0.8] }},
		{"lane change at 70 km/h", 19.4, func(tm float64) float64 { return map[bool]float64{true: 1, false: -1}[tm < 0.8] }},
		{"slalom at 70 km/h", 19.4, func(tm float64) float64 { return map[bool]float64{true: 1, false: -1}[int(tm/0.7)%2 == 0] }},
	} {
		v := New(d, V(-120, -85, 0), 0) // the open test area
		run(v, e, 1, nil)
		v.Launch(sc.speed)
		minUp, maxYaw, after := 1.0, 0.0, 0.0
		run(v, e, 6, func(tm float64) {
			v.Input = Input{Throttle: 0.5, Steer: sc.steer(tm)}
			if tm > 2.5 {
				v.Input = Input{}
			}
			minUp = math.Min(minUp, v.Frame.Dir(V(0, 0, 1)).Z)
			r := math.Abs(v.Frame.W.Z)
			maxYaw = math.Max(maxYaw, r)
			if tm > 5 {
				after = math.Max(after, r)
			}
		})
		t.Logf("%-24s min up %.2f, max yaw %.2f rad/s, yaw after letting go %.2f, damage %.3f", sc.name, minUp, maxYaw, after, v.Damage.Overall)
		if minUp < 0.75 || after > 0.4 || v.Damage.Overall > 0.02 {
			t.Errorf("%s: unstable", sc.name)
		}
		if sc.speed < 9 && maxYaw < 0.6 {
			t.Errorf("%s: it should turn (yaw %.2f rad/s)", sc.name, maxYaw)
		}
	}
}
