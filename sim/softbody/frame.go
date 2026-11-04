package softbody

import . "openroad/sim/mathx"

// Frame is a rigid reference frame fitted to a cluster of nodes by shape
// matching. It serves two purposes:
//
//   - reading the pose of a deformable structure (vehicle body orientation,
//     wheel mount orientation — a bent mount yields a misaligned wheel), and
//   - applying an external force at an arbitrary point to the cluster such
//     that both the net force and the net torque are reproduced exactly.
type Frame struct {
	Idx     []int32
	RestRel []Vec3 // rest offsets from the rest centroid
	RestC   Vec3   // rest centroid (body local)
	invI    Mat3   // inverse "unit mass" inertia of RestRel
	Q       Quat   // current rotation (local -> world)
	C       Vec3   // current centroid
	V       Vec3   // centroid velocity
	W       Vec3   // angular velocity
}

// NewFrame builds a frame over the given nodes using their rest positions.
// At least three non-collinear nodes are required for a valid frame.
func NewFrame(b *Body, idx []int32) *Frame {
	f := &Frame{Idx: idx, Q: QuatIdent}
	for _, i := range idx {
		f.RestC = f.RestC.Add(b.Nodes[i].Rest)
	}
	f.RestC = f.RestC.Scale(1 / float64(len(idx)))
	var inertia Mat3
	for _, i := range idx {
		r := b.Nodes[i].Rest.Sub(f.RestC)
		f.RestRel = append(f.RestRel, r)
		inertia = inertia.Add(PointInertia(r, 1))
	}
	if inv, ok := inertia.Inverse(); ok {
		f.invI = inv
	}
	return f
}

// Update refits the frame to current node positions and velocities.
func (f *Frame) Update(b *Body) {
	var c, v Vec3
	for _, i := range f.Idx {
		c = c.Add(b.Nodes[i].Pos)
		v = v.Add(b.Nodes[i].Vel)
	}
	n := 1 / float64(len(f.Idx))
	c, v = c.Scale(n), v.Scale(n)

	var a Mat3
	var l Vec3
	for k, i := range f.Idx {
		p := b.Nodes[i].Pos.Sub(c)
		a = a.Add(Outer(p, f.RestRel[k]))
		l = l.Add(p.Cross(b.Nodes[i].Vel.Sub(v)))
	}
	f.Q = ExtractRotation(a, f.Q, 16) // exits early once converged
	f.C, f.V = c, v
	f.W = f.worldInvInertia().MulVec(l)
}

func (f *Frame) worldInvInertia() Mat3 {
	r := f.Q.Mat3()
	return r.Mul(f.invI).Mul(r.Transpose())
}

// ToWorld maps a body-local rest-space point to world space.
func (f *Frame) ToWorld(local Vec3) Vec3 { return f.C.Add(f.Q.Rotate(local.Sub(f.RestC))) }

// Dir maps a local direction to world space.
func (f *Frame) Dir(local Vec3) Vec3 { return f.Q.Rotate(local) }

// VelocityAt returns the rigid-body velocity of a world point.
func (f *Frame) VelocityAt(p Vec3) Vec3 { return f.V.Add(f.W.Cross(p.Sub(f.C))) }

// ApplyForce distributes force F acting at world point p over the cluster
// so that ΣFᵢ = F and Σ rᵢ×Fᵢ = (p-c)×F.
func (f *Frame) ApplyForce(b *Body, p, force Vec3) {
	n := float64(len(f.Idx))
	tau := p.Sub(f.C).Cross(force)
	w := f.worldInvInertia().MulVec(tau)
	base := force.Scale(1 / n)
	for k, i := range f.Idx {
		r := f.Q.Rotate(f.RestRel[k])
		nd := &b.Nodes[i]
		nd.Force = nd.Force.Add(base).Add(w.Cross(r))
	}
}

// DropDisabled removes disabled nodes from the frame (keeping its current
// orientation). It reports false when fewer than three nodes remain, i.e.
// the structure the frame described has been torn away.
func (f *Frame) DropDisabled(b *Body) bool {
	var keep []int32
	for _, i := range f.Idx {
		if !b.Nodes[i].Disabled {
			keep = append(keep, i)
		}
	}
	if len(keep) == len(f.Idx) {
		return true
	}
	if len(keep) < 3 {
		return false
	}
	q := f.Q
	*f = *NewFrame(b, keep)
	f.Q = q
	f.Update(b)
	return true
}
