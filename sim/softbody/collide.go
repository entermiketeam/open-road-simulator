package softbody

import (
	"math"

	. "openroad/sim/mathx"
)

// Contact describes a penetration of a sphere into static geometry.
type Contact struct {
	Depth    float64
	Normal   Vec3 // points out of the obstacle
	Friction float64
	Surface  uint8
	Tag      uint8 // non-zero marks special geometry (e.g. the world boundary)
}

// StaticCollider is implemented by the environment (terrain + props).
// It appends all contacts of a sphere at p with radius r to dst.
type StaticCollider interface {
	SphereContacts(p Vec3, r float64, dst []Contact) []Contact
}

// TriCollider is optionally implemented by static colliders that can push
// skin triangles (thin obstacles such as poles and trees can otherwise
// slip between widely spaced nodes). It returns the push direction, depth
// and the barycentric point of deepest contact.
type TriCollider interface {
	TrianglePush(a, b, c Vec3) (normal Vec3, depth float64, bary [3]float64, friction float64, ok bool)
}

// Restitution of body-vs-world impacts. Crushed metal barely bounces.
const worldRestitution = 0.08

// maxProjection is the largest penetration correction per substep (m).
const maxProjection = 0.003

// CollideStatic resolves node penetrations against static geometry by
// projection plus a velocity-level Coulomb friction impulse. Returns the
// largest normal impact speed seen this step and the OR of all contact tags.
func (b *Body) CollideStatic(col StaticCollider) (float64, uint8) {
	maxImpact := 0.0
	var tags uint8
	for i := range b.Nodes {
		n := &b.Nodes[i]
		if !n.Collide || n.Disabled {
			continue
		}
		b.contacts = col.SphereContacts(n.Pos, n.Radius, b.contacts[:0])
		for _, c := range b.contacts {
			tags |= c.Tag
			// Limit the correction per substep so deep overlaps (spawned
			// debris, crushed parts) resolve gradually instead of
			// injecting large spring energy in one step.
			n.Pos = n.Pos.MulAdd(c.Normal, math.Min(c.Depth, maxProjection))
			vn := n.Vel.Dot(c.Normal)
			if vn >= 0 {
				continue
			}
			if -vn > maxImpact {
				maxImpact = -vn
			}
			n.Impulse += n.Mass * -vn * (1 + worldRestitution)
			vt := n.Vel.Sub(c.Normal.Scale(vn))
			dvn := -vn * (1 + worldRestitution)
			vtl := vt.Len()
			fr := c.Friction * n.Friction * dvn
			if vtl <= fr {
				vt = Vec3{}
			} else {
				vt = vt.Scale(1 - fr/vtl)
			}
			n.Vel = vt.MulAdd(c.Normal, -vn*worldRestitution)
		}
	}
	if tc, ok := col.(TriCollider); ok {
		b.collideTris(tc)
	}
	return maxImpact, tags
}

// collideTris pushes skin triangles out of thin static obstacles. The
// correction is shared between the three nodes by barycentric weight
// (position projection plus removal of the inward velocity).
func (b *Body) collideTris(tc TriCollider) {
	for i := range b.Tris {
		t := &b.Tris[i]
		ns := [3]*Node{&b.Nodes[t.A], &b.Nodes[t.B], &b.Nodes[t.C]}
		if t.Hidden || t.Ghost || ns[0].Disabled || ns[1].Disabled || ns[2].Disabled {
			continue
		}
		n, depth, w, fr, ok := tc.TrianglePush(ns[0].Pos, ns[1].Pos, ns[2].Pos)
		if !ok {
			continue
		}
		den := w[0]*w[0] + w[1]*w[1] + w[2]*w[2]
		corr := math.Min(depth, maxProjection) / den
		for k, nd := range ns {
			nd.Pos = nd.Pos.MulAdd(n, corr*w[k])
			if vn := nd.Vel.Dot(n); vn < 0 {
				nd.Impulse += nd.Mass * -vn * w[k]
				vt := nd.Vel.Sub(n.Scale(vn))
				// Coulomb friction on the tangential part, scaled by weight.
				red := fr * -vn * w[k]
				if l := vt.Len(); l > red {
					vt = vt.Scale(1 - red/l)
				} else {
					vt = Vec3{}
				}
				nd.Vel = vt.MulAdd(n, vn*(1-w[k]))
			}
		}
	}
}

// Body-vs-body contact parameters.
const (
	contactK        = 3.0e5 // N/m penalty stiffness
	contactC        = 2.0e3 // N·s/m normal damping
	contactFriction = 0.45
	contactDepthMax = 0.45 // ignore nodes deeper than this behind a face
	volumeRadius    = 0.17 // node sphere radius for volumetric node-node contact
	volumeK         = 2.0e5
	// Contact stiffness/damping are capped relative to the lightest node in
	// the contact so light parts (lights, plates, panels) stay stable when
	// several contacts act on them at once.
	contactKPerKg = 1.2e5
	contactCPerKg = 1.2e3
	// A contact never needs to accelerate a node beyond ~300 g; deep
	// overlaps (parts trapped between two cars) would otherwise fire light
	// nodes out at absurd speed.
	contactMaxAccel = 3000.0
)

func min3(a, b, c float64) float64 {
	if b < a {
		a = b
	}
	if c < a {
		a = c
	}
	return a
}

func max3(a, b, c float64) float64 {
	if b > a {
		a = b
	}
	if c > a {
		a = c
	}
	return a
}

func minf(a, b float64) float64 {
	if a < b {
		return a
	}
	return b
}

// CollideBodies applies penalty contact forces between two bodies:
// nodes of each body against skin triangles of the other. Forces are
// added to the accumulators, so call this after ClearForces and before
// Integrate. Returns the total normal force magnitude (N).
func CollideBodies(a, b *Body) float64 {
	amin, amax := a.aabbMin, a.aabbMax
	bmin, bmax := b.aabbMin, b.aabbMax
	if amax.X < bmin.X || bmax.X < amin.X || amax.Y < bmin.Y || bmax.Y < amin.Y ||
		amax.Z < bmin.Z || bmax.Z < amin.Z {
		return 0
	}
	return nodesVsTris(a, b) + nodesVsTris(b, a) + nodesVsNodes(a, b)
}

// CollideSurfaces is CollideBodies without the volumetric node spheres:
// used for small loose pieces, whose size is below the sphere radius.
func CollideSurfaces(a, b *Body) float64 {
	amin, amax := a.aabbMin, a.aabbMax
	bmin, bmax := b.aabbMin, b.aabbMax
	if amax.X < bmin.X || bmax.X < amin.X || amax.Y < bmin.Y || bmax.Y < amin.Y ||
		amax.Z < bmin.Z || bmax.Z < amin.Z {
		return 0
	}
	return nodesVsTris(a, b) + nodesVsTris(b, a)
}

// CollideShallow is CollideSurfaces with contacts limited to nodes at most
// depth behind a face (instead of the usual ~0.45 m). Used for small,
// light loads (cargo boxes) resting close to a vehicle's structure: a
// deep one-sided contact would drag a box sitting just above a face's
// back (an engine block under a bed floor, a wheel arch) into it.
func CollideShallow(a, b *Body, depth float64) float64 {
	// The bounding boxes span node centres: allow for the nodes' radii,
	// or two boxes resting on each other would never be tested.
	const m = 0.1
	amin, amax := a.aabbMin, a.aabbMax
	bmin, bmax := b.aabbMin, b.aabbMax
	if amax.X+m < bmin.X || bmax.X+m < amin.X || amax.Y+m < bmin.Y || bmax.Y+m < amin.Y ||
		amax.Z+m < bmin.Z || bmax.Z+m < amin.Z {
		return 0
	}
	return nodesVsTrisDepth(a, b, depth) + nodesVsTrisDepth(b, a, depth)
}

// nodesVsNodes treats every node as a sphere, giving the inside of the
// lattice volume so that bodies cannot pass through each other once their
// skins have been crushed.
func nodesVsNodes(a, b *Body) float64 {
	const m = 2 * volumeRadius
	in := func(p, mn, mx Vec3) bool {
		return p.X > mn.X-m && p.X < mx.X+m && p.Y > mn.Y-m && p.Y < mx.Y+m && p.Z > mn.Z-m && p.Z < mx.Z+m
	}
	var ia, ib []int32
	for i := range a.Nodes {
		if !a.Nodes[i].Disabled && !a.Nodes[i].NoVolume && in(a.Nodes[i].Pos, b.aabbMin, b.aabbMax) {
			ia = append(ia, int32(i))
		}
	}
	if len(ia) == 0 {
		return 0
	}
	for i := range b.Nodes {
		if !b.Nodes[i].Disabled && !b.Nodes[i].NoVolume && in(b.Nodes[i].Pos, a.aabbMin, a.aabbMax) {
			ib = append(ib, int32(i))
		}
	}
	total := 0.0
	const d2max = (2 * volumeRadius) * (2 * volumeRadius)
	for _, i := range ia {
		na := &a.Nodes[i]
		for _, j := range ib {
			nb := &b.Nodes[j]
			d := nb.Pos.Sub(na.Pos)
			l2 := d.LenSq()
			if l2 >= d2max || l2 < 1e-12 {
				continue
			}
			l := math.Sqrt(l2)
			n := d.Scale(1 / l)
			vrel := nb.Vel.Sub(na.Vel)
			vn := vrel.Dot(n)
			mEff := minf(na.Mass, nb.Mass)
			fn := minf(volumeK, contactKPerKg*mEff)*(2*volumeRadius-l) - minf(contactC, contactCPerKg*mEff)*vn
			if fn <= 0 {
				continue
			}
			fn = minf(fn, contactMaxAccel*mEff)
			f := n.Scale(fn)
			vt := vrel.Sub(n.Scale(vn))
			if vtl := vt.Len(); vtl > 1e-6 {
				f = f.Sub(vt.Scale(math.Min(contactFriction*fn, minf(4000, contactCPerKg*2*mEff)*vtl) / vtl)) // oppose sliding
			}
			nb.Force = nb.Force.Add(f)
			na.Force = na.Force.Sub(f)
			na.ContactF += fn
			nb.ContactF += fn
			total += fn
		}
	}
	return total
}

// nodesVsTris pushes nodes of n out of the triangles of t.
func nodesVsTris(n, t *Body) float64 { return nodesVsTrisDepth(n, t, 0) }

// nodesVsTrisDepth is nodesVsTris with a contact depth limit (0: the
// body's own, see nodeTri).
func nodesVsTrisDepth(n, t *Body, maxDepth float64) float64 {
	const margin = 0.1
	tmin, tmax := t.aabbMin.Sub(V(margin, margin, margin)), t.aabbMax.Add(V(margin, margin, margin))
	total := 0.0
	// A small body against a big one (a box against a vehicle): only the
	// triangles near the small body can be touched. The filter is
	// conservative (it keeps every triangle nodeTri could accept), so the
	// result is the same, just cheaper.
	var cand []int32
	if len(n.Nodes)*8 < len(t.Tris) {
		r := 0.0
		for i := range n.Nodes {
			r = math.Max(r, n.Nodes[i].Radius)
		}
		// nodeTri accepts a node at most max(radius, contact depth) from the
		// triangle's plane, projecting inside it (2 % barycentric tolerance).
		depth := contactDepthMax
		if t.DepthMax > 0 {
			depth = t.DepthMax
		}
		if maxDepth > 0 && maxDepth < depth {
			depth = maxDepth
		}
		e := r + depth + 0.05
		lo, hi := n.aabbMin.Sub(V(e, e, e)), n.aabbMax.Add(V(e, e, e))
		for k := range t.Tris {
			tr := &t.Tris[k]
			A, B, C := &t.Nodes[tr.A].Pos, &t.Nodes[tr.B].Pos, &t.Nodes[tr.C].Pos
			if max3(A.X, B.X, C.X) < lo.X || min3(A.X, B.X, C.X) > hi.X ||
				max3(A.Y, B.Y, C.Y) < lo.Y || min3(A.Y, B.Y, C.Y) > hi.Y ||
				max3(A.Z, B.Z, C.Z) < lo.Z || min3(A.Z, B.Z, C.Z) > hi.Z {
				continue
			}
			cand = append(cand, int32(k))
		}
		if len(cand) == 0 {
			return 0
		}
	}
	for i := range n.Nodes {
		nd := &n.Nodes[i]
		p := nd.Pos
		if !nd.Collide || nd.Disabled || p.X < tmin.X || p.X > tmax.X || p.Y < tmin.Y || p.Y > tmax.Y ||
			p.Z < tmin.Z || p.Z > tmax.Z {
			continue
		}
		if cand != nil {
			for _, k := range cand {
				total += nodeTri(nd, t, &t.Tris[k], maxDepth)
			}
			continue
		}
		for k := range t.Tris {
			total += nodeTri(nd, t, &t.Tris[k], maxDepth)
		}
	}
	return total
}

func nodeTri(nd *Node, body *Body, tr *Tri, maxDepth float64) float64 {
	A, B, C := &body.Nodes[tr.A], &body.Nodes[tr.B], &body.Nodes[tr.C]
	if tr.Hidden || tr.Ghost || A.Disabled || B.Disabled || C.Disabled {
		return 0
	}
	p, r := nd.Pos, nd.Radius
	// Cheap AABB reject (plain comparisons: positions are finite).
	if p.X+r < min3(A.Pos.X, B.Pos.X, C.Pos.X) ||
		p.X-r > max3(A.Pos.X, B.Pos.X, C.Pos.X) ||
		p.Y+r < min3(A.Pos.Y, B.Pos.Y, C.Pos.Y) ||
		p.Y-r > max3(A.Pos.Y, B.Pos.Y, C.Pos.Y) ||
		p.Z+r+contactDepthMax < min3(A.Pos.Z, B.Pos.Z, C.Pos.Z)-contactDepthMax ||
		p.Z-r-contactDepthMax > max3(A.Pos.Z, B.Pos.Z, C.Pos.Z)+contactDepthMax {
		return 0
	}
	e1, e2 := B.Pos.Sub(A.Pos), C.Pos.Sub(A.Pos)
	nrm := e1.Cross(e2)
	area2 := nrm.Len()
	if area2 < 1e-9 {
		return 0
	}
	nrm = nrm.Scale(1 / area2)
	d := p.Sub(A.Pos).Dot(nrm)
	depth := contactDepthMax
	if body.DepthMax > 0 {
		depth = body.DepthMax
	}
	if maxDepth > 0 && maxDepth < depth {
		depth = maxDepth
	}
	if d >= r || d < -depth {
		return 0
	}
	// Barycentric coordinates of the projection.
	q := p.Sub(nrm.Scale(d)).Sub(A.Pos)
	d00, d01, d11 := e1.Dot(e1), e1.Dot(e2), e2.Dot(e2)
	d20, d21 := q.Dot(e1), q.Dot(e2)
	den := d00*d11 - d01*d01
	if den < 1e-12 {
		return 0
	}
	v := (d11*d20 - d01*d21) / den
	w := (d00*d21 - d01*d20) / den
	u := 1 - v - w
	const tol = -0.02
	if u < tol || v < tol || w < tol {
		return 0
	}
	vt := A.Vel.Scale(u).Add(B.Vel.Scale(v)).Add(C.Vel.Scale(w))
	vrel := nd.Vel.Sub(vt)
	vn := vrel.Dot(nrm)
	pen := r - d
	mEff := minf(nd.Mass, minf(A.Mass, minf(B.Mass, C.Mass)))
	fn := minf(contactK, contactKPerKg*mEff)*pen - minf(contactC, contactCPerKg*mEff)*vn
	if fn <= 0 {
		return 0
	}
	fn = minf(fn, contactMaxAccel*mEff)
	f := nrm.Scale(fn)
	// Regularised Coulomb friction.
	vtan := vrel.Sub(nrm.Scale(vn))
	if vtl := vtan.Len(); vtl > 1e-6 {
		ft := math.Min(contactFriction*fn, minf(4000, contactCPerKg*2*mEff)*vtl)
		f = f.Sub(vtan.Scale(ft / vtl))
	}
	nd.Force = nd.Force.Add(f)
	nd.ContactF += fn
	A.ContactF += fn * u
	B.ContactF += fn * v
	C.ContactF += fn * w
	A.Force = A.Force.Sub(f.Scale(u))
	B.Force = B.Force.Sub(f.Scale(v))
	C.Force = C.Force.Sub(f.Scale(w))
	return fn
}
