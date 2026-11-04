package mathx

import "math"

// Quat is a rotation quaternion (W + Xi + Yj + Zk).
type Quat struct{ W, X, Y, Z float64 }

// QuatIdent is the identity rotation.
var QuatIdent = Quat{W: 1}

// QuatFromAxisAngle builds a rotation of angle radians about a unit axis.
func QuatFromAxisAngle(axis Vec3, angle float64) Quat {
	s, c := math.Sincos(angle * 0.5)
	return Quat{c, axis.X * s, axis.Y * s, axis.Z * s}
}

// QuatFromYaw rotates about +Z.
func QuatFromYaw(yaw float64) Quat { return QuatFromAxisAngle(V(0, 0, 1), yaw) }

// Mul returns q*r (apply r first, then q).
func (q Quat) Mul(r Quat) Quat {
	return Quat{
		q.W*r.W - q.X*r.X - q.Y*r.Y - q.Z*r.Z,
		q.W*r.X + q.X*r.W + q.Y*r.Z - q.Z*r.Y,
		q.W*r.Y - q.X*r.Z + q.Y*r.W + q.Z*r.X,
		q.W*r.Z + q.X*r.Y - q.Y*r.X + q.Z*r.W,
	}
}

// Conj is the inverse for unit quaternions.
func (q Quat) Conj() Quat { return Quat{q.W, -q.X, -q.Y, -q.Z} }

// Normalize returns q scaled to unit length.
func (q Quat) Normalize() Quat {
	l := math.Sqrt(q.W*q.W + q.X*q.X + q.Y*q.Y + q.Z*q.Z)
	if l < 1e-12 {
		return QuatIdent
	}
	return Quat{q.W / l, q.X / l, q.Y / l, q.Z / l}
}

// Rotate applies the rotation to v.
func (q Quat) Rotate(v Vec3) Vec3 {
	u := Vec3{q.X, q.Y, q.Z}
	t := u.Cross(v).Scale(2)
	return v.Add(t.Scale(q.W)).Add(u.Cross(t))
}

// Mat3 converts to a rotation matrix.
func (q Quat) Mat3() Mat3 {
	w, x, y, z := q.W, q.X, q.Y, q.Z
	return Mat3{
		{1 - 2*(y*y+z*z), 2 * (x*y - w*z), 2 * (x*z + w*y)},
		{2 * (x*y + w*z), 1 - 2*(x*x+z*z), 2 * (y*z - w*x)},
		{2 * (x*z - w*y), 2 * (y*z + w*x), 1 - 2*(x*x+y*y)},
	}
}

// Angle returns the rotation angle in radians [0, pi].
func (q Quat) Angle() float64 {
	w := Clamp(math.Abs(q.W), 0, 1)
	return 2 * math.Acos(w)
}

// ExtractRotation finds the rotation closest to the linear map A, starting
// from the warm-start guess q. This is the iterative method of Müller et al.
// ("A Robust Method to Extract the Rotational Part of Deformations", 2016);
// it is stable even for degenerate or inverted A, which matters for
// crushed soft bodies.
func ExtractRotation(a Mat3, q Quat, iters int) Quat {
	a0, a1, a2 := a.Col(0), a.Col(1), a.Col(2)
	for i := 0; i < iters; i++ {
		r := q.Mat3()
		r0, r1, r2 := r.Col(0), r.Col(1), r.Col(2)
		num := r0.Cross(a0).Add(r1.Cross(a1)).Add(r2.Cross(a2))
		den := math.Abs(r0.Dot(a0)+r1.Dot(a1)+r2.Dot(a2)) + 1e-9
		omega := num.Scale(1 / den)
		w := omega.Len()
		if w < 1e-9 {
			break
		}
		q = QuatFromAxisAngle(omega.Scale(1/w), w).Mul(q).Normalize()
	}
	return q
}
