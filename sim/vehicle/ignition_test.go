package vehicle

import (
	"testing"

	. "openroad/sim/mathx"
)

// The ignition switch (I key): off stops the engine and keeps it from
// running whatever the throttle; on cranks it back to idle so it drives.
func TestIgnitionSwitch(t *testing.T) {
	e := provingGround()
	v := spawn(t, "sedan", V(-130, -85, 0), 0)
	run(v, e, 0.5, nil)
	idle := v.Def.Powertrain.Engine.IdleRPM
	if rpm := v.PT.Engine.RPM(); rpm < idle*0.7 {
		t.Fatalf("engine should idle at start, rpm %.0f", rpm)
	}

	v.KeyOff = true
	run(v, e, 2, nil)
	if rpm := v.PT.Engine.RPM(); rpm > 50 {
		t.Fatalf("ignition off: engine still turning at %.0f rpm", rpm)
	}
	v.Input.Throttle = 1
	run(v, e, 3, nil)
	if rpm, sp := v.PT.Engine.RPM(), v.ForwardSpeed(); rpm > 50 || sp > 0.5 {
		t.Fatalf("ignition off but full throttle: %.0f rpm, %.1f m/s", rpm, sp)
	}
	v.Reset(e, false) // recovering doesn't turn the key
	run(v, e, 1, nil)
	if !v.KeyOff || v.PT.Engine.RPM() > 50 {
		t.Fatalf("reset restarted the engine (%.0f rpm)", v.PT.Engine.RPM())
	}

	v.KeyOff = false
	v.Input.Throttle = 1
	run(v, e, 4, nil)
	if sp := v.ForwardSpeed(); sp < 5 {
		t.Fatalf("ignition back on: car should drive away, speed %.1f m/s", sp)
	}
	if !v.Ignition.Off && v.PT.Engine.Health <= 0 {
		t.Fatal("ignition switch must not damage the engine")
	}
	assertFinite(t, v)
}
