package vehicle

import (
	"testing"

	. "openroad/sim/mathx"
)

// Pulling away at full throttle: the automatic must not shift up while
// the driven wheels spin at walking pace (it shifted into second at
// 2 m/s, bogged down, shifted back, and every shift cut the drive), and
// traction control must help on dry asphalt, not strangle the launch (it
// held an 80 % throttle cut for seconds whenever a tyre spun).
func TestLaunchDoesNotHuntOrStrangle(t *testing.T) {
	e := provingGround()
	for _, id := range []string{"hatchback", "sports", "pickup", "tora_pickup", "sedan"} {
		launch := func(tcs bool) (speed, firstUp float64) {
			d, _ := Lookup(id)
			v := New(d, V(-130, -85, 0), 0)
			run(v, e, 1.5, nil)
			v.Assists.TCS = tcs
			gear, tm := 0, 0.0
			v.Input.Throttle = 1
			run(v, e, 5, func(float64) {
				tm += dt
				if v.PT.Gear == 2 && gear == 1 && firstUp == 0 {
					firstUp = v.ForwardSpeed()
				}
				if v.PT.Gear > 0 {
					gear = v.PT.Gear
				}
			})
			return v.ForwardSpeed(), firstUp
		}
		on, up := launch(true)
		off, _ := launch(false)
		t.Logf("%-12s 5 s full throttle: %.1f m/s with TCS, %.1f without; first upshift at %.1f m/s", id, on, off, up)
		if up > 0 && up < 5 {
			t.Errorf("%s: shifted to second at %.1f m/s (wheelspin read as road speed)", id, up)
		}
		if on < 0.9*off {
			t.Errorf("%s: traction control slows the launch (%.1f vs %.1f m/s)", id, on, off)
		}
	}
}
