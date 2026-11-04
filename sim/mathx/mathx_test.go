package mathx

import (
	"math"
	"testing"
)

func near(a, b, eps float64) bool { return math.Abs(a-b) <= eps }

func vnear(a, b Vec3, eps float64) bool { return a.Sub(b).Len() <= eps }

func TestQuatRotate(t *testing.T) {
	q := QuatFromYaw(math.Pi / 2)
	got := q.Rotate(V(1, 0, 0))
	if !vnear(got, V(0, 1, 0), 1e-12) {
		t.Fatalf("yaw 90 of +X = %v, want +Y", got)
	}
	// Mat3 must agree with Rotate.
	q2 := QuatFromAxisAngle(V(1, 2, 3).Norm(), 0.7)
	v := V(0.3, -1.2, 2)
	if !vnear(q2.Mat3().MulVec(v), q2.Rotate(v), 1e-12) {
		t.Fatal("Mat3 disagrees with Rotate")
	}
	// Composition order.
	a, b := QuatFromYaw(0.4), QuatFromAxisAngle(V(1, 0, 0), 0.9)
	if !vnear(a.Mul(b).Rotate(v), a.Rotate(b.Rotate(v)), 1e-12) {
		t.Fatal("Mul order wrong")
	}
}

func TestInverse(t *testing.T) {
	m := Mat3{{2, 1, 0}, {0, 3, 1}, {1, 0, 4}}
	inv, ok := m.Inverse()
	if !ok {
		t.Fatal("singular")
	}
	p := m.Mul(inv)
	for i := 0; i < 3; i++ {
		for j := 0; j < 3; j++ {
			if !near(p[i][j], Mat3Ident[i][j], 1e-12) {
				t.Fatalf("m*inv != I: %v", p)
			}
		}
	}
}

func TestExtractRotation(t *testing.T) {
	want := QuatFromAxisAngle(V(0.2, 1, -0.4).Norm(), 1.1)
	// Rotation followed by a mild shear/scale: extraction should still find want.
	stretch := Mat3{{1.1, 0.05, 0}, {0, 0.95, 0}, {0, 0, 1.02}}
	a := want.Mat3().Mul(stretch)
	got := ExtractRotation(a, QuatIdent, 50)
	diff := got.Mul(want.Conj()).Angle()
	if diff > 0.05 {
		t.Fatalf("extracted rotation off by %.3f rad", diff)
	}
}
