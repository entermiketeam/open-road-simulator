package vehicle

import (
	"math"
	"testing"

	. "openroad/sim/mathx"
)

// Dropping into first at speed can't wreck an engine any more: the gearbox
// refuses a downshift that would over-rev it, and if the wheels drag the
// engine past its limiter anyway (a gear forced in, a landing in a low
// gear), the clutch slips. It used to spin a 5.0 V8 to tens of thousands
// of rpm, seize it and lock the driven wheels.
func TestNoOverRevFromTheWheels(t *testing.T) {
	e := provingGround()
	for _, id := range []string{"pickup", "pickup_rusty", "sedan", "sports", "tora_pickup@engine=swap_pickup"} {
		d, err := Lookup(id)
		if err != nil {
			t.Fatal(err)
		}
		v := New(d, V(-120, -85, 0), 0)
		run(v, e, 1, nil)
		run(v, e, 6, func(float64) { v.Input = Input{Throttle: 1} })
		speed := v.ForwardSpeed() * 3.6
		v.PT.Automatic = false
		v.PT.RequestGear(1)
		peak := 0.0
		run(v, e, 1, func(float64) { v.Input = Input{Brake: 0.2}; peak = math.Max(peak, v.PT.Engine.RPM()) })
		refused := v.PT.Refused
		v.PT.Gear = 1 // forced in
		run(v, e, 1, func(float64) { v.Input = Input{Brake: 0.2}; peak = math.Max(peak, v.PT.Engine.RPM()) })
		lim := d.Powertrain.Engine.LimiterRPM
		t.Logf("%-30s first at %3.0f km/h: refused %d, peak %5.0f rpm (limiter %4.0f), engine health %.2f", id, speed, refused, peak, lim, v.PT.Engine.Health)
		if peak > lim*1.15 || v.PT.Engine.Health < 0.99 { // (refused only when first really would over-rev)
			t.Errorf("%s: over-revved", id)
		}
	}
}

// An engine swap comes with gearing matched to the new engine, and the
// cars keep their own character: a V8 pickup is quicker than the same
// pickup with the saloon's six, which is still a usable truck.
func TestEngineSwapGearing(t *testing.T) {
	e := provingGround()
	accel := func(id string) float64 {
		d, err := Lookup(id)
		if err != nil {
			t.Fatal(err)
		}
		v := New(d, V(-120, -85, 0), 0)
		run(v, e, 1, nil)
		run(v, e, 8, func(float64) { v.Input = Input{Throttle: 1} })
		return v.ForwardSpeed() * 3.6
	}
	v8, six, base := accel("pickup"), accel("pickup@engine=swap_sedan"), accel("sedan")
	t.Logf("8 s full throttle: Hauler V8 %.0f km/h, Hauler with the saloon's six %.0f km/h, the saloon %.0f km/h", v8, six, base)
	if !(v8 > six && six > 55) {
		t.Fatal("the swap should leave a slower but usable truck")
	}
}
