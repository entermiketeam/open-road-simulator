package tire

import (
	"math"
	"testing"
)

var road = Params{
	Mu: 1.0, PeakSlipRatio: 0.1, PeakSlipAngle: 0.14, ShapeX: 1.5, ShapeY: 1.4,
	LoadSensitivity: 0.1, NominalLoad: 4000, RollingRes: 0.012,
}

func TestCurvePeak(t *testing.T) {
	for _, c := range []float64{1.1, 1.4, 1.8} {
		if v := curve(1, c); math.Abs(v-1) > 1e-6 {
			t.Fatalf("curve(1,%v)=%v want 1", c, v)
		}
		if curve(0.5, c) >= 1 || curve(3, c) >= 1 {
			t.Fatalf("curve exceeds peak for c=%v", c)
		}
	}
	// Strong falloff shape loses more grip when sliding.
	if curve(5, 1.8) >= curve(5, 1.1) {
		t.Fatal("higher C must fall off more")
	}
}

func TestLongitudinalPeakAndSign(t *testing.T) {
	var st State
	fz := 4000.0
	vx := 20.0
	best, bestK := 0.0, 0.0
	for k := 0.01; k < 0.5; k += 0.01 {
		r := road.Forces(&st, Asphalt, fz, vx, 0, vx*(1+k), 0.0005)
		if r.Fx > best {
			best, bestK = r.Fx, k
		}
	}
	if math.Abs(bestK-0.1) > 0.02 {
		t.Fatalf("peak slip %v, want 0.1", bestK)
	}
	if math.Abs(best-4000) > 50 {
		t.Fatalf("peak force %v, want ≈ μFz", best)
	}
	// Braking gives negative force.
	if r := road.Forces(&st, Asphalt, fz, vx, 0, vx*0.9, 0.0005); r.Fx >= 0 {
		t.Fatal("braking slip must give negative Fx")
	}
}

func TestLateralOpposesSlip(t *testing.T) {
	var st State
	r := road.Forces(&st, Asphalt, 4000, 20, 2, 20, 0.0005)
	if r.Fy >= 0 {
		t.Fatalf("lateral force %v must oppose +vy", r.Fy)
	}
}

func TestCombinedSlipStaysInCircle(t *testing.T) {
	var st State
	for k := -1.0; k <= 1.0; k += 0.1 {
		for vy := -10.0; vy <= 10; vy += 1 {
			r := road.Forces(&st, Asphalt, 4000, 20, vy, 20*(1+k), 0.0005)
			if math.Hypot(r.Fx, r.Fy) > r.Mu*4000+1e-6 {
				t.Fatalf("force outside friction circle at k=%v vy=%v", k, vy)
			}
		}
	}
}

func TestLoadSensitivity(t *testing.T) {
	if road.EffectiveMu(8000, Asphalt) >= road.EffectiveMu(4000, Asphalt) {
		t.Fatal("μ must drop with load")
	}
}

func TestSurfaceGrip(t *testing.T) {
	gravel := Surface{Grip: 0.62, SlipScale: 2, Shape: 0.75, RollingRes: 2.5, Loose: 1}
	var st State
	a := road.Forces(&st, Asphalt, 4000, 20, 3, 20, 0.0005)
	g := road.Forces(&st, gravel, 4000, 20, 3, 20, 0.0005)
	if math.Abs(g.Fy) >= math.Abs(a.Fy) {
		t.Fatal("gravel must give less lateral force")
	}
	off := road
	off.LooseBias = 1
	if off.EffectiveMu(4000, gravel) <= road.EffectiveMu(4000, gravel) {
		t.Fatal("off-road tire must grip better on loose surface")
	}
}

// A wheel held still (parked) on a slope: the bristle model must produce a
// force that holds the car with negligible creep.
func TestBristleHoldsAtRest(t *testing.T) {
	var st State
	m := 400.0 // quarter car
	fz := m * 9.81
	slopeF := 0.25 * fz // 14° slope component
	v, x := 0.0, 0.0
	dt := 0.0005
	for i := 0; i < 20000; i++ {
		r := road.Forces(&st, Asphalt, fz, v, 0, 0, dt)
		a := (r.Fx - slopeF) / m
		v += a * dt
		x += v * dt
	}
	if math.Abs(x) > 0.05 || math.Abs(v) > 0.01 {
		t.Fatalf("parked wheel crept: x=%.3f v=%.3f", x, v)
	}
}
