package softbody

import (
	"math"
	"testing"

	. "openroad/sim/mathx"
)

// flatGround is a test collider: infinite plane at z=0.
type flatGround struct{}

func (flatGround) SphereContacts(p Vec3, r float64, dst []Contact) []Contact {
	if p.Z < r {
		dst = append(dst, Contact{Depth: r - p.Z, Normal: V(0, 0, 1), Friction: 0.6})
	}
	return dst
}

// wall at x = wx facing -X.
type wallAt struct{ x float64 }

func (w wallAt) SphereContacts(p Vec3, r float64, dst []Contact) []Contact {
	if p.X > w.x-r {
		dst = append(dst, Contact{Depth: p.X - (w.x - r), Normal: V(-1, 0, 0), Friction: 0.5})
	}
	return dst
}

var stiff = BeamSpec{K: 8e5, C: 300}

// cube builds a braced cube of side s with nodes of mass m.
func cube(s, m float64, spec BeamSpec) *Body {
	b := NewBody(1)
	var idx []int32
	for _, x := range []float64{0, s} {
		for _, y := range []float64{0, s} {
			for _, z := range []float64{0, s} {
				idx = append(idx, b.AddNode(V(x, y, z), m, 0.05, 0))
			}
		}
	}
	for i := 0; i < len(idx); i++ {
		for j := i + 1; j < len(idx); j++ {
			b.AddBeam(idx[i], idx[j], spec, 0)
		}
	}
	return b
}

func step(b *Body, col StaticCollider, n int) {
	for i := 0; i < n; i++ {
		b.ClearForces(V(0, 0, -9.81))
		b.AccumulateBeams()
		b.Integrate(0.0005)
		if col != nil {
			b.CollideStatic(col)
			_ = 0
		}
	}
}

func TestFreeFall(t *testing.T) {
	b := cube(1, 10, stiff)
	b.Transform(V(0, 0, 100), QuatIdent)
	step(b, nil, 2000) // 1 s
	z := b.CenterOfMass().Z
	want := 100.5 - 0.5*9.81
	if math.Abs(z-want) > 0.01 {
		t.Fatalf("free fall z=%.4f want %.4f", z, want)
	}
}

func TestRestsOnGroundAndIsStable(t *testing.T) {
	b := cube(1, 10, stiff)
	b.Transform(V(0, 0, 0.5), QuatIdent)
	step(b, flatGround{}, 6000)
	if ke := b.KineticEnergy(); ke > 1e-3 {
		t.Fatalf("cube did not settle, KE=%g", ke)
	}
	if z := b.CenterOfMass().Z; math.Abs(z-0.55) > 0.02 {
		t.Fatalf("resting height %.3f", z)
	}
}

func TestElasticWithoutYield(t *testing.T) {
	b := cube(1, 10, stiff)
	b.Transform(V(0, 0, 3), QuatIdent)
	step(b, flatGround{}, 6000)
	for _, bm := range b.Beams {
		if bm.Rest != bm.Rest0 {
			t.Fatal("beam deformed despite no yield limit")
		}
	}
}

func TestPlasticDeformationOnImpact(t *testing.T) {
	soft := BeamSpec{K: 4e5, C: 200, Deform: 8e3}
	b := cube(1, 20, soft)
	b.Transform(V(0, 0, 0.1), QuatIdent)
	for i := range b.Nodes {
		b.Nodes[i].Vel = V(15, 0, 0) // 54 km/h into a wall
	}
	step(b, wallAt{3}, 4000)
	work := b.PartWork[0]
	if work < 1000 {
		t.Fatalf("expected substantial plastic work, got %.1f J", work)
	}
	// The four edges along X (the impact axis) must be permanently shorter.
	for _, bm := range b.Beams {
		pa, pb := b.Nodes[bm.A].Rest, b.Nodes[bm.B].Rest
		if pa.Y == pb.Y && pa.Z == pb.Z && bm.Rest > 0.97*bm.Rest0 {
			t.Fatalf("X edge not crushed: rest %.3f of %.3f", bm.Rest, bm.Rest0)
		}
	}
	// Impact must be strongly inelastic: rebound far below 15 m/s.
	if vx := b.AverageVelocity().X; vx < -5 {
		t.Fatalf("rebound too elastic: %.2f m/s", vx)
	}
}

func TestBeamBreaks(t *testing.T) {
	b := NewBody(1)
	a := b.AddNode(V(0, 0, 0), 10, 0.05, 0)
	c := b.AddNode(V(1, 0, 0), 10, 0.05, 0)
	b.AddBeam(a, c, BeamSpec{K: 1e5, C: 10, BreakForce: 5000}, 0)
	b.Nodes[c].Vel = V(20, 0, 0)
	for i := 0; i < 400; i++ {
		b.ClearForces(Vec3{})
		b.AccumulateBeams()
		b.Integrate(0.0005)
	}
	if !b.Beams[0].Broken || b.PartBroken[0] != 1 {
		t.Fatal("beam should have snapped")
	}
}

func TestFrameRecoversPoseAndForce(t *testing.T) {
	b := cube(1, 10, stiff)
	q := QuatFromAxisAngle(V(0.3, 0.2, 1).Norm(), 0.8)
	b.Transform(V(5, -2, 1), q)
	f := NewFrame(b, []int32{0, 1, 2, 3, 4, 5, 6, 7})
	f.Update(b)
	if f.Q.Mul(q.Conj()).Angle() > 1e-6 {
		t.Fatal("frame rotation mismatch")
	}
	// Force distribution must reproduce force and torque.
	for i := range b.Nodes {
		b.Nodes[i].Force = Vec3{}
	}
	p, force := V(7, 0, 3), V(10, -40, 25)
	f.ApplyForce(b, p, force)
	var sumF, sumT Vec3
	for _, n := range b.Nodes {
		sumF = sumF.Add(n.Force)
		sumT = sumT.Add(n.Pos.Sub(f.C).Cross(n.Force))
	}
	wantT := p.Sub(f.C).Cross(force)
	if sumF.Sub(force).Len() > 1e-9 || sumT.Sub(wantT).Len() > 1e-6 {
		t.Fatalf("force %v torque %v want %v %v", sumF, sumT, force, wantT)
	}
}

func TestBodiesCollide(t *testing.T) {
	a := cube(1, 10, stiff)
	b := cube(1, 10, stiff)
	// Give cube b outward skin triangles on its -X face (x=0 plane).
	// Node order: index = x*4 + y*2 + z.
	b.AddTri(0, 1, 3, 0, 0)
	b.AddTri(0, 3, 2, 0, 0)
	a.Transform(V(-1.5, 0, 0), QuatIdent)
	b.Transform(V(0, 0, 0), QuatIdent)
	for i := range a.Nodes {
		a.Nodes[i].Vel = V(5, 0, 0)
	}
	for s := 0; s < 2000; s++ {
		a.ClearForces(Vec3{})
		b.ClearForces(Vec3{})
		a.UpdateAABB()
		b.UpdateAABB()
		CollideBodies(a, b)
		a.AccumulateBeams()
		b.AccumulateBeams()
		a.Integrate(0.0005)
		b.Integrate(0.0005)
	}
	if b.AverageVelocity().X < 1 {
		t.Fatalf("momentum not transferred: b vel %v", b.AverageVelocity())
	}
	if a.AverageVelocity().X > 4 {
		t.Fatalf("a not slowed: %v", a.AverageVelocity())
	}
}

func TestComponentsAndExtract(t *testing.T) {
	// Two cubes joined by a single breakable beam.
	b := NewBody(1)
	mk := func(ox float64) []int32 {
		var idx []int32
		for _, x := range []float64{0, 1} {
			for _, y := range []float64{0, 1} {
				for _, z := range []float64{0, 1} {
					idx = append(idx, b.AddNode(V(ox+x, y, z), 5, 0.05, 0))
				}
			}
		}
		for i := range idx {
			for j := i + 1; j < len(idx); j++ {
				b.AddBeam(idx[i], idx[j], stiff, 0)
			}
		}
		return idx
	}
	a, c := mk(0), mk(1.5)
	b.AddBeam(a[4], c[0], BeamSpec{K: 1e5, BreakForce: 1}, 0)
	b.AddTri(c[0], c[1], c[3], 0, 0)
	if _, n := b.Components(); n != 1 {
		t.Fatalf("joined cubes: %d components", n)
	}
	b.Beams[len(b.Beams)-1].Broken = true
	label, n := b.Components()
	if n != 2 || label[a[0]] == label[c[0]] {
		t.Fatalf("split cubes: %d components", n)
	}
	b.Nodes[c[0]].Vel = V(3, 0, 0)
	piece, orig := b.Extract(c)
	if len(piece.Nodes) != 8 || len(piece.Beams) != 28 || len(piece.Tris) != 1 || orig[0] != c[0] {
		t.Fatalf("extract: %d nodes %d beams %d tris", len(piece.Nodes), len(piece.Beams), len(piece.Tris))
	}
	if !b.Nodes[c[0]].Disabled || piece.Nodes[0].Vel.X != 3 {
		t.Fatal("extracted node state wrong")
	}
	if m := b.TotalMass(); m != 40 {
		t.Fatalf("remaining mass %.0f", m)
	}
	// The piece simulates on its own; the original no longer moves it.
	step(piece, flatGround{}, 6000)
	if !piece.Finite() || piece.CenterOfMass().Z > 0.6 {
		t.Fatalf("extracted piece did not settle: finite=%v com=%v", piece.Finite(), piece.CenterOfMass())
	}
}

func TestSpeedClampStopsRunaway(t *testing.T) {
	b := cube(1, 10, stiff)
	b.Nodes[0].Vel = V(1e6, 0, 0)
	b.ClearForces(Vec3{})
	b.Integrate(0.0005)
	if v := b.Nodes[0].Vel.Len(); v > MaxSpeed+1e-9 {
		t.Fatalf("speed not clamped: %g", v)
	}
}

func TestFluidBuoyancy(t *testing.T) {
	b := cube(1, 10, stiff)
	b.Transform(V(0, 0, -3), QuatIdent)
	level := func(x, y float64) (float64, bool) { return 0, true }
	for i := 0; i < 8000; i++ {
		b.ClearForces(V(0, 0, -9.81))
		b.AccumulateBeams()
		b.UpdateAABB()
		b.ApplyFluid(level, 0, 1.2, 2, V(0, 0, -9.81))
		b.Integrate(0.0005)
	}
	if z := b.CenterOfMass().Z; z < -0.9 || z > 0.6 || b.AverageVelocity().Len() > 0.05 {
		t.Fatalf("buoyant cube should float near the surface, z=%.2f", z)
	}
}

// A brittle beam (a casting) cracks once crushed past its CrushStrain; the
// same beam without it only folds, however far it is pushed.
func TestBrittleBeamCracksUnderCompression(t *testing.T) {
	squeeze := func(crush float64) *Beam {
		b := NewBody(1)
		a := b.AddNode(V(0, 0, 0), 10, 0.05, 0)
		c := b.AddNode(V(1, 0, 0), 10, 0.05, 0)
		b.AddBeam(a, c, BeamSpec{K: 1e5, C: 10, Deform: 2000, CrushStrain: crush}, 0)
		b.Nodes[a].Vel, b.Nodes[c].Vel = V(8, 0, 0), V(-8, 0, 0) // 640 J against a 2 kN yield
		for i := 0; i < 400; i++ {
			b.ClearForces(Vec3{})
			b.AccumulateBeams()
			b.Integrate(0.0005)
		}
		return &b.Beams[0]
	}
	if bm := squeeze(0.1); !bm.Broken {
		t.Fatalf("brittle beam crushed to %.2f of its length did not crack", bm.Rest/bm.Rest0)
	}
	if bm := squeeze(0); bm.Broken || bm.Rest > 0.9 {
		t.Fatalf("ductile beam: broken %v, rest %.2f", bm.Broken, bm.Rest)
	}
}
