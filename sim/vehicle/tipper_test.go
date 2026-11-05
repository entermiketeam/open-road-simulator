package vehicle

import (
	"math"
	"testing"

	. "openroad/sim/mathx"
)

// The dump truck stands and drives like a truck, and its body tips up to
// about 50° and comes back down smoothly, hinged at the rear.
func TestDumpTruckTipper(t *testing.T) {
	d, err := Lookup("truck_dump")
	if err != nil {
		t.Fatal(err)
	}
	e := provingGround()
	v := New(d, V(-100, -85, 0), 0)
	run(v, e, 2, nil)
	assertFinite(t, v)
	if v.Damage.Overall > 0.02 {
		t.Fatalf("standing truck reports %.0f%% damage", v.Damage.Overall*100)
	}
	if a := v.TipperAngle(); math.Abs(a) > deg(1.5) {
		t.Fatalf("body not resting flat: %.1f°", a*180/math.Pi)
	}
	if msg := v.OperateTipper(1); msg != "Raising the body" {
		t.Fatalf("raise: %q", msg)
	}
	prev, maxStep := v.TipperAngle(), 0.0
	run(v, e, 13, func(float64) {
		a := v.TipperAngle()
		maxStep = math.Max(maxStep, math.Abs(a-prev))
		prev = a
	})
	up := v.TipperAngle()
	pos, cmd := v.TipperState()
	t.Logf("raised: %.1f° (ram %.2f, cmd %d), largest step %.4f rad", up*180/math.Pi, pos, cmd, maxStep)
	if up < deg(40) || up > deg(60) || cmd != 0 {
		t.Fatalf("raised to %.1f°", up*180/math.Pi)
	}
	if maxStep > 0.002 {
		t.Fatalf("body moved in jerks: %.4f rad in one step", maxStep)
	}
	hinge := v.Body.Nodes[v.build.Tip.hinge[0]]
	// The frame and hinge brackets flex a few cm under the whole body.
	if dh := hinge.Pos.Sub(v.Frame.ToWorld(hinge.Rest)).Len(); dh > 0.12 {
		t.Fatalf("the hinge moved %.3f m: the body is not pivoting about the rear", dh)
	}
	v.OperateTipper(-1)
	run(v, e, 11, nil)
	assertFinite(t, v)
	if a := v.TipperAngle(); math.Abs(a) > deg(1.5) {
		t.Fatalf("not back down: %.1f°", a*180/math.Pi)
	}
	if v.Damage.Overall > 0.02 {
		t.Fatalf("tipping damaged the truck: %.0f%%", v.Damage.Overall*100)
	}
	// Engine off: the pump doesn't run.
	v.KeyOff = true
	run(v, e, 1, nil)
	if msg := v.OperateTipper(1); msg == "Raising the body" {
		t.Fatal("tipper ran with the engine off")
	}
	// It drives.
	v.KeyOff = false
	run(v, e, 1, nil)
	run(v, e, 10, func(float64) { v.Input.Throttle = 1 })
	t.Logf("10 s full throttle: %.0f km/h", v.ForwardSpeed()*3.6)
	if v.ForwardSpeed()*3.6 < 25 {
		t.Fatalf("dump truck only reached %.0f km/h", v.ForwardSpeed()*3.6)
	}
}
