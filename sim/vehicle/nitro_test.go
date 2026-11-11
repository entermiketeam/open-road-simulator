package vehicle

import (
	"testing"

	. "openroad/sim/mathx"
)

// Nitro is real extra drive: with the bottle open the same car on the same
// full throttle accelerates harder, the bottle empties and switches off,
// and it refills while off.
func TestNitroAccelerates(t *testing.T) {
	e := provingGround()
	speedAfter := func(nitro bool) (float64, *Vehicle) {
		v := spawn(t, "sedan", V(-120, -85, 0), 0)
		run(v, e, 1, nil)
		if nitro && !v.ToggleNitro() {
			t.Fatal("nitro did not switch on")
		}
		run(v, e, 5, func(float64) { v.Input.Throttle = 1 })
		return v.ForwardSpeed(), v
	}
	plain, _ := speedAfter(false)
	boosted, v := speedAfter(true)
	t.Logf("after 5 s flat out: %.1f km/h plain, %.1f km/h with nitro", plain*3.6, boosted*3.6)
	if boosted < plain*1.08 {
		t.Fatalf("nitro made no real difference: %.1f vs %.1f km/h", boosted*3.6, plain*3.6)
	}
	run(v, e, 2, func(float64) { v.Input.Throttle = 1 })
	on, charge, _ := v.Nitro()
	if on || charge > 0.06 { // empty at ~6 s, refilling since
		t.Fatalf("after 7 s of boost the bottle should be empty and off (on %v, %.2f left)", on, charge)
	}
	run(v, e, 10, nil)
	if _, c, _ := v.Nitro(); c < 0.15 {
		t.Fatalf("the bottle did not refill (%.2f)", c)
	}
}
