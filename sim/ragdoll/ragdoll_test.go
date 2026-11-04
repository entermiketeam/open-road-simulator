package ragdoll

import (
	"math"
	"testing"

	. "openroad/sim/mathx"
	"openroad/sim/softbody"
)

type ground struct{}

func (ground) SphereContacts(p Vec3, r float64, dst []softbody.Contact) []softbody.Contact {
	if p.Z < r {
		dst = append(dst, softbody.Contact{Depth: r - p.Z, Normal: V(0, 0, 1), Friction: 0.6})
	}
	return dst
}

func sim(b *softbody.Body, seconds float64, kick func(int)) {
	for i := 0; i < int(seconds*2000); i++ {
		if kick != nil {
			kick(i)
		}
		b.ClearForces(V(0, 0, -9.81))
		b.AccumulateBeams()
		b.Integrate(0.0005)
		b.CollideStatic(ground{})
	}
}

func TestStandsAndIsStable(t *testing.T) {
	b := New(V(0, 0, 0), 0.3)
	if m := b.TotalMass(); math.Abs(m-70) > 1 {
		t.Fatalf("dummy mass %.1f kg", m)
	}
	sim(b, 5, nil)
	if !b.Finite() || !Standing(b) {
		t.Fatalf("dummy should keep standing: head at %.2f", b.Nodes[Head].Pos.Z)
	}
	if b.BrokenCount > 0 {
		t.Fatal("posture broke while standing still")
	}
}

func TestKnockedOverBecomesRagdoll(t *testing.T) {
	b := New(V(0, 0, 0), 0)
	sim(b, 0.5, nil)
	// A car-like hit at hip height: 12 m/s into the pelvis and knees.
	for _, j := range []int{Pelvis, HipL, HipR, KneeL, KneeR} {
		b.Nodes[j].Vel = V(12, 0, 2)
	}
	sim(b, 4, nil)
	if !b.Finite() {
		t.Fatal("ragdoll blew up")
	}
	if Standing(b) || b.BrokenCount == 0 {
		t.Fatalf("dummy should collapse after the hit (broken posture beams: %d)", b.BrokenCount)
	}
	if c := b.CenterOfMass(); c.X < 2 || c.Z > 0.6 {
		t.Fatalf("dummy should be thrown and lie on the ground: %v", c)
	}
	// Bones stay intact: limbs keep their lengths.
	l := b.Nodes[HipL].Pos.Dist(b.Nodes[KneeL].Pos)
	if math.Abs(l-0.42) > 0.08 {
		t.Fatalf("thigh length %.2f", l)
	}
}
