package vehicle

import (
	"math"
	"testing"

	. "openroad/sim/mathx"
)

// sparrowCorner drives at a steady speed while holding a steering input,
// and reports the peak cornering acceleration (g), the final body roll
// (rad) and whether the vehicle is still on its wheels.
func sparrowCorner(t *testing.T, d *Def, kmh, steer float64, assist bool) (latG, roll float64, upright bool) {
	v := New(d, V(-120, -85, 0), 0)
	v.Assists.SteerAssist = assist
	run(v, provingGround(), 1, nil)
	v.Launch(kmh / 3.6)
	run(v, provingGround(), 3, func(float64) {
		v.Input.Throttle = Clamp((kmh/3.6-v.ForwardSpeed())*0.5, 0, 1)
		v.Input.Steer = steer
		latG = math.Max(latG, math.Abs(v.accel.Y/9.81))
	})
	assertFinite(t, v)
	return latG, math.Abs(math.Asin(Clamp(v.Frame.Dir(V(0, 1, 0)).Z, -1, 1))), v.Frame.Dir(V(0, 0, 1)).Z > 0.5
}

func TestSparrowCharacter(t *testing.T) {
	d, _ := Lookup("sparrow")
	e := provingGround()

	// Light and buzzy: modest top speed, quick off the line.
	v := New(d, V(-120, -85, 0), 0)
	run(v, e, 1, nil)
	t50, top := -1.0, 0.0
	run(v, e, 14, func(tm float64) {
		v.Input.Throttle = 1
		if t50 < 0 && v.ForwardSpeed() > 50/3.6 {
			t50 = tm
		}
		top = math.Max(top, v.ForwardSpeed()*3.6)
	})
	t.Logf("0-50 km/h %.1f s, top speed in 14 s %.0f km/h, at x=%.0f", t50, top, v.Frame.C.X)
	if t50 < 0 || t50 > 9 {
		t.Fatalf("0-50 km/h took %.1f s", t50)
	}
	if top < 80 || top > 125 {
		t.Fatalf("top speed %.0f km/h, want a light microtruck's 80-125", top)
	}

	// With speed-sensitive steering (the default) a full-lock swerve leans
	// it over but keeps it on its wheels at any speed.
	tuned := d.Upgraded()
	for _, kmh := range []float64{25, 45, 70} {
		g0, r0, up0 := sparrowCorner(t, d, kmh, 1, true)
		g1, r1, up1 := sparrowCorner(t, tuned, kmh, 1, true)
		t.Logf("%.0f km/h full lock: stock %.2f g roll %.2f, tuned %.2f g roll %.2f", kmh, g0, r0, g1, r1)
		if !up0 || !up1 || r0 > 0.3 || r1 > 0.3 {
			t.Fatalf("%.0f km/h with steering assist: rolled over (stock %v %.2f rad, tuned %v %.2f rad)", kmh, up0, r0, up1, r1)
		}
		// The challenge upgrade really corners harder, with less roll.
		if g1 < g0+0.05 || r1 > r0 {
			t.Fatalf("%.0f km/h: tuned %.2f g/%.2f rad is no better than stock %.2f g/%.2f rad", kmh, g1, r1, g0, r0)
		}
	}
	// Without the assist it is a proper three-wheeler: yank the wheel at
	// 40 km/h and over it goes.
	if _, _, up := sparrowCorner(t, d, 40, 1, false); up {
		t.Fatal("full lock at 40 km/h without assist should tip the Sparrow over")
	}
	if tuned == d || d.Rear.HalfTrack >= tuned.Rear.HalfTrack || d.Name == tuned.Name || d.Upgrade == nil {
		t.Fatal("upgrade must be a modified copy, leaving the base definition alone")
	}
}

// The Sparrow's box front is real structure: a flat hood (no crown, no
// taper), a square full-width fascia, and it crumples in a frontal crash
// like any other nose while the rear stays intact.
func TestSparrowBoxFront(t *testing.T) {
	d, _ := Lookup("sparrow")
	bb := buildFor(d)
	nose := bb.sts[len(bb.sts)-1]
	if math.Abs(nose.topZ-d.Shape.NoseZ) > 0.01 || d.Shape.HoodZ-d.Shape.NoseZ > 0.05 {
		t.Fatalf("hood not flat: nose top %.2f, hood %.2f", nose.topZ, d.Shape.HoodZ)
	}
	if nose.hw < d.Shape.HalfWidth*0.99 {
		t.Fatalf("front face tapers: %.2f of %.2f", nose.hw, d.Shape.HalfWidth)
	}
	if h := nose.topZ - nose.floorZ; h < 0.45 {
		t.Fatalf("front face only %.2f m tall", h)
	}
	v := crash(t, "sparrow", 40)
	if v.Damage.Parts[PartFrontBumper] < 0.05 || v.Damage.Parts[PartHood] < 0.02 {
		t.Fatalf("box front not damaged: bumper %.2f hood %.2f", v.Damage.Parts[PartFrontBumper], v.Damage.Parts[PartHood])
	}
	if v.Damage.Parts[PartRearBumper] > 0.02 {
		t.Fatal("rear damaged by a frontal crash")
	}
}
