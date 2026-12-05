// Package softbody implements a node/beam (mass-spring) soft-body solver
// with plastic deformation and fracture. Vehicles are built from one Body:
// every structural element (frame rails, pillars, panels, bumpers) is a set
// of beams between point masses, so crash damage is the result of the
// simulation itself, not an animation.
//
// Integration is symplectic Euler at a high fixed rate (typically 2000 Hz),
// which is stable as long as ω·dt < 2 for the stiffest node/beam pair.
package softbody

import (
	"math"

	. "openroad/sim/mathx"
)

// Node is a point mass.
type Node struct {
	Pos, Vel, Force Vec3
	Mass, InvMass   float64
	Radius          float64 // collision radius vs world / other bodies
	Friction        float64 // multiplier on surface friction
	Part            int     // part id, for damage bookkeeping
	Collide         bool    // participates in collisions
	Disabled        bool    // detached into another body: no longer simulated here
	NoVolume        bool    // excluded from the node-sphere contact between bodies (joint nodes)
	Rest            Vec3    // rest position in body-local space
	// Contact loading this substep (reset by ClearForces): impulse from
	// static contacts (N·s) and force from contacts with other bodies (N).
	Impulse, ContactF float64
}

// BeamSpec describes the material behaviour of a beam.
type BeamSpec struct {
	K           float64 // spring stiffness, N/m
	C           float64 // damping, N·s/m
	Deform      float64 // yield force (N); 0 = perfectly elastic
	Hardening   float64 // yield increase per unit plastic strain
	BreakForce  float64 // spring force at which the beam snaps; 0 = never
	BreakStrain float64 // plastic elongation ratio that tears the beam; 0 = never
	// CrushStrain is the plastic shortening ratio at which a brittle beam
	// (a cast block or head) cracks; 0 = never. Ductile metal only folds.
	CrushStrain float64
	// Gap > 0 makes a contact stop: the beam carries no force (and no
	// damping) until it is compressed by more than Gap·rest length, then
	// pushes back like a bump stop. Used where one structure must not pass
	// through another (a door skin bearing on the cabin) without gluing
	// them together.
	Gap float64
	// Cage makes a contact stop also count as a connection for the
	// connectivity check: a part caged inside a structure (a seat torn off
	// its rails inside the cabin) stays with it instead of being shed as
	// a loose piece; it can only rattle within its gaps.
	Cage bool
}

// Beam is a damped spring between two nodes. Its rest length moves when the
// force exceeds the yield force (plasticity), which is what makes metal stay
// bent after an impact.
type Beam struct {
	A, B        int32
	Rest, Rest0 float64
	K, C        float64
	Deform      float64 // current yield force (grows with hardening)
	Hardening   float64
	BreakForce  float64
	BreakStrain float64
	CrushStrain float64
	Part        int
	Broken      bool
	PlasticWork float64 // joules absorbed by plastic deformation
	LastForce   float64 // last spring+damper force, + = tension
	Gap         float64 // contact stop (see BeamSpec.Gap); 0 = ordinary beam
	Cage        bool    // contact stop that keeps its part with the body (BeamSpec.Cage)
	slack       bool    // contact stop not engaged this step
	dir         Vec3    // unit direction A->B from the last force pass
}

// Tri is a skin triangle: used for rendering and body-vs-body collision.
// Winding is outward (counter-clockwise seen from outside).
type Tri struct {
	A, B, C  int32
	Part     int
	Material uint8
	Rest     [3]float64 // rest edge lengths AB, BC, CA
	// Hidden: removed (e.g. a window taken out). Not drawn, no collision.
	Hidden bool
	// Ghost: drawn but never collides. The back face of a thin plate that
	// is skinned on both sides (contact is one-sided: two coincident faces
	// facing apart would push a touching body into the plate).
	Ghost bool
}

// Body is a soft body made of nodes, beams and skin triangles.
type Body struct {
	// DepthMax, if > 0, limits how deep behind one of this body's faces
	// a node still counts as touching it (default contactDepthMax). Small
	// solid bodies set it below their half thickness, so a node driven
	// deep into them is not pushed out through the far face.
	DepthMax float64
	Nodes    []Node
	Beams    []Beam
	Tris     []Tri

	NumParts    int
	PartWork    []float64 // accumulated plastic work per part (J)
	PartBroken  []int     // broken beams per part
	BrokenCount int       // total broken beams (cheap change detection)
	contacts    []Contact
	aabbMin     Vec3
	aabbMax     Vec3
}

// MaxSpeed is a safety clamp on node speed (m/s). Nothing in the sandbox
// legitimately moves faster; a node exceeding it is numerically unstable,
// and clamping stops one bad node from blowing up a whole body.
const MaxSpeed = 150.0

// dampYieldFraction caps a plastic beam's damping force relative to its
// current yield force.
const dampYieldFraction = 0.35

// NewBody creates an empty body with numParts damage buckets.
func NewBody(numParts int) *Body {
	return &Body{
		NumParts:   numParts,
		PartWork:   make([]float64, numParts),
		PartBroken: make([]int, numParts),
	}
}

// AddNode appends a node at pos and returns its index.
func (b *Body) AddNode(pos Vec3, mass, radius float64, part int) int32 {
	b.Nodes = append(b.Nodes, Node{
		Pos: pos, Rest: pos, Mass: mass, InvMass: 1 / mass,
		Radius: radius, Friction: 1, Part: part, Collide: true,
	})
	return int32(len(b.Nodes) - 1)
}

// AddBeam connects two nodes using the node rest positions for length.
func (b *Body) AddBeam(a, c int32, s BeamSpec, part int) int32 {
	l := b.Nodes[a].Rest.Dist(b.Nodes[c].Rest)
	b.Beams = append(b.Beams, Beam{
		A: a, B: c, Rest: l, Rest0: l, K: s.K, C: s.C,
		Deform: s.Deform, Hardening: s.Hardening,
		BreakForce: s.BreakForce, BreakStrain: s.BreakStrain, CrushStrain: s.CrushStrain, Part: part, Gap: s.Gap, Cage: s.Cage,
	})
	return int32(len(b.Beams) - 1)
}

// AddTri adds a skin triangle.
func (b *Body) AddTri(a, c, d int32, part int, mat uint8) {
	p := func(i int32) Vec3 { return b.Nodes[i].Rest }
	b.Tris = append(b.Tris, Tri{A: a, B: c, C: d, Part: part, Material: mat,
		Rest: [3]float64{p(a).Dist(p(c)), p(c).Dist(p(d)), p(d).Dist(p(a))}})
}

// TotalMass returns the summed node mass.
func (b *Body) TotalMass() float64 {
	m := 0.0
	for i := range b.Nodes {
		if !b.Nodes[i].Disabled {
			m += b.Nodes[i].Mass
		}
	}
	return m
}

// SetMass changes a node's mass.
func (b *Body) SetMass(i int32, m float64) {
	b.Nodes[i].Mass = m
	b.Nodes[i].InvMass = 1 / m
}

// ClearForces resets accumulators and applies gravity.
func (b *Body) ClearForces(g Vec3) {
	for i := range b.Nodes {
		n := &b.Nodes[i]
		n.Impulse, n.ContactF = 0, 0
		if n.Disabled {
			n.Force = Vec3{}
			continue
		}
		n.Force = g.Scale(n.Mass)
	}
}

// AccumulateBeams adds spring/damper forces of every beam, handling
// plastic yield and fracture.
func (b *Body) AccumulateBeams() {
	nodes := b.Nodes
	for i := range b.Beams {
		bm := &b.Beams[i]
		if bm.Broken {
			continue
		}
		na, nb := &nodes[bm.A], &nodes[bm.B]
		d := nb.Pos.Sub(na.Pos)
		l := d.Len()
		if l < 1e-9 {
			continue
		}
		dir := d.Scale(1 / l)
		if bm.Gap > 0 { // contact stop: force only once the gap is closed
			engage := bm.Rest * (1 - bm.Gap)
			bm.dir = dir
			if l >= engage {
				bm.slack, bm.LastForce = true, 0
				continue
			}
			bm.slack = false
			fs := bm.K * (l - engage)
			// A stop with a yield force stands for structure that crushes
			// (cross members, a pillar): past it, the stop gives way
			// plastically and the gap stays closed by that much.
			if bm.Deform > 0 && -fs > bm.Deform {
				newEngage := l + bm.Deform/bm.K
				work := (engage - newEngage) * bm.Deform
				bm.PlasticWork += work
				b.PartWork[bm.Part] += work
				bm.Rest = newEngage / (1 - bm.Gap)
				bm.Deform *= 1 + bm.Hardening*(engage-newEngage)/bm.Rest0
				fs = -bm.Deform
			}
			bm.LastForce = fs
			fv := dir.Scale(fs)
			na.Force = na.Force.Add(fv)
			nb.Force = nb.Force.Sub(fv)
			continue
		}
		fs := bm.K * (l - bm.Rest)

		// Plastic yield: clamp spring force at the yield force by moving the
		// rest length. The energy dissipated is recorded as damage.
		if bm.Deform > 0 && math.Abs(fs) > bm.Deform {
			target := l - Sign(fs)*bm.Deform/bm.K
			dRest := target - bm.Rest
			bm.PlasticWork += math.Abs(dRest) * bm.Deform
			b.PartWork[bm.Part] += math.Abs(dRest) * bm.Deform
			bm.Rest = target
			bm.Deform *= 1 + bm.Hardening*math.Abs(dRest)/bm.Rest0
			if bm.Rest < 0.05*bm.Rest0 { // fully crushed: stop shrinking
				bm.Rest = 0.05 * bm.Rest0
			}
			fs = bm.K * (l - bm.Rest)
			if bm.BreakStrain > 0 && (bm.Rest-bm.Rest0)/bm.Rest0 > bm.BreakStrain {
				b.breakBeam(bm)
				continue
			}
			if bm.CrushStrain > 0 && (bm.Rest0-bm.Rest)/bm.Rest0 > bm.CrushStrain {
				b.breakBeam(bm) // a brittle casting cracks instead of folding
				continue
			}
		}
		if bm.BreakForce > 0 && math.Abs(fs) > bm.BreakForce {
			b.breakBeam(bm)
			continue
		}
		// Elastic fasteners (no yield) also tear when distorted too far,
		// e.g. a bracket on a panel that is being crushed.
		if bm.Deform == 0 && bm.BreakStrain > 0 && math.Abs(l-bm.Rest)/bm.Rest0 > bm.BreakStrain {
			b.breakBeam(bm)
			continue
		}

		// Damping is applied implicitly in DampBeams; only the spring here.
		bm.dir = dir
		bm.LastForce = fs + bm.C*nb.Vel.Sub(na.Vel).Dot(dir)
		fv := dir.Scale(fs)
		na.Force = na.Force.Add(fv)
		nb.Force = nb.Force.Sub(fv)
	}
}

func (b *Body) breakBeam(bm *Beam) {
	bm.Broken = true
	bm.LastForce = 0
	b.PartBroken[bm.Part]++
	b.BrokenCount++
}

// Integrate advances velocities, applies implicit beam damping, then
// advances positions (symplectic Euler).
func (b *Body) Integrate(dt float64) {
	const max2 = MaxSpeed * MaxSpeed
	for i := range b.Nodes {
		n := &b.Nodes[i]
		if n.Disabled {
			continue
		}
		n.Vel = n.Vel.MulAdd(n.Force, n.InvMass*dt)
		if v2 := n.Vel.LenSq(); v2 > max2 {
			n.Vel = n.Vel.Scale(MaxSpeed / math.Sqrt(v2))
		}
	}
	b.DampBeams(dt)
	for i := range b.Nodes {
		n := &b.Nodes[i]
		if !n.Disabled {
			n.Pos = n.Pos.MulAdd(n.Vel, dt)
		}
	}
}

// DampBeams applies each beam's damper as an exact implicit velocity
// update: v_rel' = v_rel / (1 + c·dt·(1/mA + 1/mB)). Unlike explicit
// damping this is stable for any damping coefficient, which lets the
// structure dissipate crash energy like real metal instead of ringing.
//
// The beams are swept forwards then backwards with half the timestep each.
// A single one-directional sweep makes the combined damping operator
// non-symmetric, which together with the explicit spring update can feed
// a flutter instability in light, closely coupled structures (thin panels).
func (b *Body) DampBeams(dt float64) {
	h := dt / 2
	for i := range b.Beams {
		b.dampBeam(&b.Beams[i], h)
	}
	for i := len(b.Beams) - 1; i >= 0; i-- {
		b.dampBeam(&b.Beams[i], h)
	}
}

func (b *Body) dampBeam(bm *Beam, dt float64) {
	if bm.Broken || bm.C == 0 || (bm.Gap > 0 && bm.slack) {
		return
	}
	na, nb := &b.Nodes[bm.A], &b.Nodes[bm.B]
	inv := na.InvMass + nb.InvMass
	vrel := nb.Vel.Sub(na.Vel).Dot(bm.dir)
	dv := vrel * (1 - 1/(1+bm.C*dt*inv))
	// Metal has little viscous damping at crash speeds: cap the damping
	// force at a fraction of the yield force so fast impacts bend the
	// structure plastically instead of being absorbed by the damper.
	if bm.Deform > 0 {
		if max := dampYieldFraction * bm.Deform * dt * inv; math.Abs(dv) > max {
			dv = math.Copysign(max, dv)
		}
	}
	na.Vel = na.Vel.MulAdd(bm.dir, dv*na.InvMass/inv)
	nb.Vel = nb.Vel.MulAdd(bm.dir, -dv*nb.InvMass/inv)
}

// ApplyDrag adds a velocity-squared drag force distributed by mass, so it
// produces no spurious torque. f = 0.5·ρ·Cd·A.
func (b *Body) ApplyDrag(vel Vec3, f float64) {
	sp := vel.Len()
	if sp < 0.1 {
		return
	}
	drag := vel.Scale(-f * sp)
	inv := 1 / b.TotalMass()
	for i := range b.Nodes {
		n := &b.Nodes[i]
		if !n.Disabled {
			n.Force = n.Force.MulAdd(drag, n.Mass*inv)
		}
	}
}

// AverageVelocity returns the mass-weighted velocity.
func (b *Body) AverageVelocity() Vec3 {
	var p Vec3
	m := 0.0
	for i := range b.Nodes {
		n := &b.Nodes[i]
		if !n.Disabled {
			p = p.MulAdd(n.Vel, n.Mass)
			m += n.Mass
		}
	}
	if m == 0 {
		return Vec3{}
	}
	return p.Scale(1 / m)
}

// CenterOfMass returns the mass-weighted position.
func (b *Body) CenterOfMass() Vec3 {
	var p Vec3
	m := 0.0
	for i := range b.Nodes {
		n := &b.Nodes[i]
		if !n.Disabled {
			p = p.MulAdd(n.Pos, n.Mass)
			m += n.Mass
		}
	}
	if m == 0 {
		return Vec3{}
	}
	return p.Scale(1 / m)
}

// KineticEnergy is used by tests to detect instability.
func (b *Body) KineticEnergy() float64 {
	e := 0.0
	for i := range b.Nodes {
		n := &b.Nodes[i]
		if !n.Disabled {
			e += 0.5 * n.Mass * n.Vel.LenSq()
		}
	}
	return e
}

// Finite reports whether every active node has a finite position and
// velocity (false means the simulation of this body has blown up).
func (b *Body) Finite() bool {
	for i := range b.Nodes {
		n := &b.Nodes[i]
		if !n.Disabled && (!n.Pos.IsFinite() || !n.Vel.IsFinite()) {
			return false
		}
	}
	return true
}

// ApplyFluid adds buoyancy and drag to nodes below a fluid surface.
// level returns the surface height at (x, y) (ok=false: no fluid there);
// buoyancy is the fraction of weight supported when fully submerged and
// drag is a linear drag rate (1/s). maxLevel lets callers skip the lookup
// for bodies entirely above any fluid.
func (b *Body) ApplyFluid(level func(x, y float64) (float64, bool), maxLevel, buoyancy, drag float64, g Vec3) {
	if b.aabbMin.Z > maxLevel {
		return
	}
	for i := range b.Nodes {
		n := &b.Nodes[i]
		if n.Disabled || n.Pos.Z > maxLevel {
			continue
		}
		h, ok := level(n.Pos.X, n.Pos.Y)
		if !ok || n.Pos.Z >= h {
			continue
		}
		f := Smoothstep(0, 0.35, h-n.Pos.Z)
		n.Force = n.Force.Sub(g.Scale(n.Mass * buoyancy * f))
		n.Force = n.Force.Sub(n.Vel.Scale(n.Mass * drag * f))
	}
}

// UpdateAABB recomputes the world-space bounding box.
func (b *Body) UpdateAABB() (Vec3, Vec3) {
	inf := math.Inf(1)
	mn, mx := V(inf, inf, inf), V(-inf, -inf, -inf)
	for i := range b.Nodes {
		if b.Nodes[i].Disabled {
			continue
		}
		p := b.Nodes[i].Pos
		mn = V(math.Min(mn.X, p.X), math.Min(mn.Y, p.Y), math.Min(mn.Z, p.Z))
		mx = V(math.Max(mx.X, p.X), math.Max(mx.Y, p.Y), math.Max(mx.Z, p.Z))
	}
	b.aabbMin, b.aabbMax = mn, mx
	return mn, mx
}

// AABB returns the last computed bounding box.
func (b *Body) AABB() (Vec3, Vec3) { return b.aabbMin, b.aabbMax }

// TriVisible reports whether a skin triangle is still attached: a triangle
// whose edges have been torn apart (stretched far past rest) is hidden by
// the renderer and ignored by collision.
func (b *Body) TriVisible(t *Tri) bool {
	if t.Hidden || b.Nodes[t.A].Disabled || b.Nodes[t.B].Disabled || b.Nodes[t.C].Disabled {
		return false
	}
	p := func(i int32) Vec3 { return b.Nodes[i].Pos }
	return p(t.A).Dist(p(t.B)) < 1.8*t.Rest[0]+0.05 &&
		p(t.B).Dist(p(t.C)) < 1.8*t.Rest[1]+0.05 &&
		p(t.C).Dist(p(t.A)) < 1.8*t.Rest[2]+0.05
}

// Transform rigidly places the body at pos with rotation q, using rest
// positions, and zeroes velocities.
func (b *Body) Transform(pos Vec3, q Quat) {
	for i := range b.Nodes {
		n := &b.Nodes[i]
		n.Pos = pos.Add(q.Rotate(n.Rest))
		n.Vel = Vec3{}
	}
	b.UpdateAABB()
}

// ApplyForceAll applies a total force distributed by mass (no torque).
func (b *Body) ApplyForceAll(f Vec3) {
	inv := 1 / b.TotalMass()
	for i := range b.Nodes {
		n := &b.Nodes[i]
		if !n.Disabled {
			n.Force = n.Force.MulAdd(f, n.Mass*inv)
		}
	}
}
