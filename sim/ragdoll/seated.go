package ragdoll

import (
	"math"

	. "openroad/sim/mathx"
	"openroad/sim/softbody"
)

// SeatSpec describes how a dummy sits, in some local frame (X forward,
// Y left, Z up): where its pelvis rests, how far its back reclines, how
// big it is (cabins vary) and where its heels and hands go.
type SeatSpec struct {
	Pelvis  Vec3
	Recline float64 // rad back from vertical
	Scale   float64 // 1 = the standard dummy
	Heels   [2]Vec3 // left, right heel targets (footwell)
	Hands   [2]Vec3 // left, right hand targets (steering wheel or lap)
}

// SeatedPose returns the joint positions of a dummy sitting as described.
// Bone lengths are the standard dummy's (times Scale); limbs reach their
// targets with bent knees and elbows, or stop short if they can't.
func SeatedPose(s SeatSpec) [NumJoints]Vec3 {
	var p [NumJoints]Vec3
	sc := s.Scale
	if sc <= 0 {
		sc = 1
	}
	c, sn := math.Cos(s.Recline), math.Sin(s.Recline)
	// The torso and head keep their standing shape, tipped back.
	for _, j := range []int{Head, Neck, ShoulderL, ShoulderR, Chest, Pelvis, HipL, HipR} {
		d := rest[j].Sub(rest[Pelvis]).Scale(sc)
		p[j] = s.Pelvis.Add(V(d.X*c-d.Z*sn, d.Y, d.X*sn+d.Z*c))
	}
	bone := func(a, b int) float64 { return rest[a].Dist(rest[b]) * sc }
	for side, j := range [][5]int{{HipL, KneeL, HeelL, ToeL, ShoulderL}, {HipR, KneeR, HeelR, ToeR, ShoulderR}} {
		hip, knee, heel, toe := j[0], j[1], j[2], j[3]
		p[knee], p[heel] = twoBone(p[hip], s.Heels[side], bone(hip, knee), bone(knee, heel), V(0.3, 0, 1))
		p[toe] = p[heel].Add(rest[toe].Sub(rest[heel]).Scale(sc))
	}
	out := []float64{1, -1}
	for side, j := range [][3]int{{ShoulderL, ElbowL, HandL}, {ShoulderR, ElbowR, HandR}} {
		sh, el, hand := j[0], j[1], j[2]
		p[el], p[hand] = twoBone(p[sh], s.Hands[side], bone(sh, el), bone(el, hand), V(-0.2, 0.5*out[side], -1))
	}
	return p
}

// twoBone places the middle joint of a two-bone limb from root towards
// target, bending towards hint. It returns the middle and end joints.
func twoBone(root, target Vec3, l1, l2 float64, hint Vec3) (Vec3, Vec3) {
	d := target.Sub(root)
	dist := Clamp(d.Len(), math.Abs(l1-l2)+1e-3, l1+l2-1e-3)
	u := d.Norm()
	if d.Len() < 1e-9 {
		u = V(1, 0, 0)
	}
	a := (l1*l1 - l2*l2 + dist*dist) / (2 * dist)
	h := math.Sqrt(math.Max(l1*l1-a*a, 0))
	w := hint.Sub(u.Scale(hint.Dot(u)))
	if w.Len() < 1e-6 {
		w = V(0, 0, 1).Sub(u.Scale(u.Z))
	}
	w = w.Norm()
	return root.Add(u.Scale(a)).Add(w.Scale(h)), root.Add(u.Scale(dist))
}

// NewSeated builds a dummy in a seated pose (world positions). It is the
// same dummy as New — joints, masses and bones — scaled, but without the
// standing posture muscles: a seat holds it in place instead.
func NewSeated(pose [NumJoints]Vec3, scale float64) *softbody.Body {
	b := softbody.NewBody(1)
	for j := 0; j < NumJoints; j++ {
		r := 0.07
		switch j {
		case Head:
			r = 0.12
		case Chest, Pelvis:
			r = 0.13
		case HeelL, HeelR, ToeL, ToeR:
			r = 0.05
		}
		id := b.AddNode(pose[j], masses[j]*scale*scale*scale, r*scale, 0)
		b.Nodes[id].Friction = 1.4
	}
	bone := func(a, c int, k float64) {
		b.AddBeam(int32(a), int32(c), softbody.BeamSpec{K: k, C: 300}, 0)
	}
	torso := []int{Neck, ShoulderL, ShoulderR, Chest, Pelvis, HipL, HipR}
	for i := range torso {
		for j := i + 1; j < len(torso); j++ {
			bone(torso[i], torso[j], 6e4)
		}
	}
	for _, s := range [][2]int{
		{Head, Neck}, {Head, ShoulderL}, {Head, ShoulderR}, {Head, Chest},
		{ShoulderL, ElbowL}, {ElbowL, HandL}, {ShoulderR, ElbowR}, {ElbowR, HandR},
		{HipL, KneeL}, {KneeL, HeelL}, {KneeL, ToeL}, {HeelL, ToeL},
		{HipR, KneeR}, {KneeR, HeelR}, {KneeR, ToeR}, {HeelR, ToeR},
	} {
		bone(s[0], s[1], 2.5e4)
	}
	b.UpdateAABB()
	return b
}

// Mass returns a joint's mass for a dummy of the given scale.
func Mass(j int, scale float64) float64 { return masses[j] * scale * scale * scale }
