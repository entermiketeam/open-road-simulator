package vehicle

import (
	"testing"

	. "openroad/sim/mathx"
)

// Fuel use is realistic: little at idle, a few litres per 100 km cruising,
// much more flat out. An empty tank stops the engine; fuel starts it again.
func TestFuel(t *testing.T) {
	e := provingGround()
	v := spawn(t, "sedan", V(-150, -85, 0), 0)
	if v.Fuel != v.Def.Tank() || v.Def.Tank() < 40 {
		t.Fatalf("should start with a full tank (%.0f of %.0f L)", v.Fuel, v.Def.Tank())
	}
	run(v, e, 3, nil)
	if lh := v.FuelRate * 3600; lh < 0.3 || lh > 2.5 {
		t.Fatalf("idle consumption %.2f L/h", lh)
	}
	// Cruise at about 80 km/h.
	v.Launch(22)
	before, odo := v.Fuel, v.Odometer
	run(v, e, 8, func(float64) {
		v.Input.Throttle = Clamp(0.3+(22-v.ForwardSpeed())*0.2, 0, 1)
	})
	per100 := (before - v.Fuel) / ((v.Odometer - odo) / 1000) * 100
	if per100 < 3 || per100 > 16 {
		t.Fatalf("cruising uses %.1f L/100 km", per100)
	}
	before = v.Fuel
	run(v, e, 3, func(float64) { v.Input.Throttle = 1 })
	if wot := (before - v.Fuel) / 3 * 3600; wot < 15 { // L/h flat out vs cruise per 100 km
		t.Fatalf("flat out (%.1f L/h) should burn far more than cruising", wot)
	}
	t.Logf("tank %.0f L, cruise %.1f L/100 km", v.Def.Tank(), per100)

	// Run dry: the engine stops and the car cannot drive.
	v2 := spawn(t, "sedan", V(-130, -70, 0), 0)
	v2.Fuel = 0.05
	v2.Input.Throttle = 1
	run(v2, e, 8, nil)
	// (It may still turn over, driven by the wheels as the car coasts.)
	if v2.Fuel > 0 || v2.PT.Engine.Torque > 0 {
		t.Fatalf("out of fuel: %.2f L left, engine making %.0f N·m", v2.Fuel, v2.PT.Engine.Torque)
	}
	sp := v2.ForwardSpeed()
	run(v2, e, 3, nil)
	if v2.ForwardSpeed() > sp+0.2 {
		t.Fatal("a car with no fuel must not accelerate")
	}
	v2.Reset(e, false)
	if v2.Fuel > 0 {
		t.Fatal("recovering the car must not refill the tank")
	}
	if got := v2.Refuel(20); got != 20 {
		t.Fatalf("refuelled %.1f L", got)
	}
	v2.Input.Throttle = 1
	run(v2, e, 4, nil)
	if v2.ForwardSpeed() < 5 {
		t.Fatalf("refuelled car should drive again (%.1f m/s)", v2.ForwardSpeed())
	}
	// Fuel turned off: none used.
	v3 := spawn(t, "pickup", V(-130, -55, 0), 0)
	v3.FuelScale = 0
	v3.Input.Throttle = 1
	run(v3, e, 4, nil)
	if v3.Fuel != v3.Def.Tank() {
		t.Fatal("with fuel use off the tank must not empty")
	}
	if d, _ := Lookup("truck_cabover"); !d.Diesel() || d.Tank() < 150 {
		t.Fatal("trucks run on diesel from big tanks")
	}
}
