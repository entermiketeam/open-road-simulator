// Package ragdoll builds a crash test dummy as a node/beam ragdoll.
//
// The skeleton is a set of stiff "bone" beams between joint nodes; the
// joints themselves are free, so once knocked over the dummy flops like a
// ragdoll. A set of weak, breakable "posture" beams holds it upright until
// something hits it hard enough to snap them. It collides with the world
// and with vehicles through the regular soft-body contact code.
package ragdoll

import (
	. "openroad/sim/mathx"
	"openroad/sim/softbody"
)

// Joint indices.
const (
	Head = iota
	Neck
	ShoulderL
	ShoulderR
	ElbowL
	ElbowR
	HandL
	HandR
	Chest
	Pelvis
	HipL
	HipR
	KneeL
	KneeR
	HeelL
	HeelR
	ToeL
	ToeR
	NumJoints
)

// Segment is a limb drawn between two joints.
type Segment struct {
	A      int     `json:"a"`
	B      int     `json:"b"`
	Radius float64 `json:"r"`
}

// Segments describes the dummy's shape for renderers.
var Segments = []Segment{
	{Head, Neck, 0.11}, {Neck, Chest, 0.13}, {Chest, Pelvis, 0.15},
	{ShoulderL, ShoulderR, 0.09}, {HipL, HipR, 0.11},
	{ShoulderL, ElbowL, 0.055}, {ElbowL, HandL, 0.045},
	{ShoulderR, ElbowR, 0.055}, {ElbowR, HandR, 0.045},
	{HipL, KneeL, 0.075}, {KneeL, HeelL, 0.06}, {HeelL, ToeL, 0.045},
	{HipR, KneeR, 0.075}, {KneeR, HeelR, 0.06}, {HeelR, ToeR, 0.045},
}

// joint positions in the dummy's local frame (X forward, Y left, Z up), metres.
var rest = [NumJoints]Vec3{
	Head: V(0, 0, 1.70), Neck: V(0, 0, 1.50),
	ShoulderL: V(0, 0.2, 1.45), ShoulderR: V(0, -0.2, 1.45),
	ElbowL: V(0, 0.25, 1.15), ElbowR: V(0, -0.25, 1.15),
	HandL: V(0.02, 0.27, 0.88), HandR: V(0.02, -0.27, 0.88),
	Chest: V(0.05, 0, 1.27), Pelvis: V(0, 0, 0.98),
	HipL: V(0, 0.1, 0.92), HipR: V(0, -0.1, 0.92),
	KneeL: V(0.02, 0.1, 0.5), KneeR: V(0.02, -0.1, 0.5),
	HeelL: V(-0.09, 0.12, 0.05), HeelR: V(-0.09, -0.12, 0.05),
	ToeL: V(0.17, 0.14, 0.05), ToeR: V(0.17, -0.14, 0.05),
}

var masses = [NumJoints]float64{
	Head: 5, Neck: 3, ShoulderL: 4, ShoulderR: 4, ElbowL: 2.5, ElbowR: 2.5,
	HandL: 1.2, HandR: 1.2, Chest: 12, Pelvis: 10, HipL: 6, HipR: 6,
	KneeL: 4, KneeR: 4, HeelL: 1.5, HeelR: 1.5, ToeL: 1, ToeR: 1,
}

// New builds a standing dummy with its feet on the ground at pos.
func New(pos Vec3, yaw float64) *softbody.Body {
	b := softbody.NewBody(1)
	q := QuatFromYaw(yaw)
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
		id := b.AddNode(rest[j], masses[j], r, 0)
		b.Nodes[id].Friction = 1.4 // rubber-skinned dummy
	}
	bone := func(a, c int, k float64) {
		b.AddBeam(int32(a), int32(c), softbody.BeamSpec{K: k, C: 300}, 0)
	}
	// Torso box: rigid.
	torso := []int{Neck, ShoulderL, ShoulderR, Chest, Pelvis, HipL, HipR}
	for i := range torso {
		for j := i + 1; j < len(torso); j++ {
			bone(torso[i], torso[j], 6e4)
		}
	}
	// Head and limbs: free joints.
	for _, s := range [][2]int{
		{Head, Neck}, {Head, ShoulderL}, {Head, ShoulderR}, {Head, Chest},
		{ShoulderL, ElbowL}, {ElbowL, HandL}, {ShoulderR, ElbowR}, {ElbowR, HandR},
		{HipL, KneeL}, {KneeL, HeelL}, {KneeL, ToeL}, {HeelL, ToeL},
		{HipR, KneeR}, {KneeR, HeelR}, {KneeR, ToeR}, {HeelR, ToeR},
	} {
		bone(s[0], s[1], 2.5e4)
	}
	// Posture "muscles": hold the standing pose until struck.
	// The feet, knees and pelvis are cross-braced so the standing pose is
	// a rigid truss (no hinge lines); any of these snapping lets it fold.
	muscle := softbody.BeamSpec{K: 5e4, C: 400, BreakForce: 900}
	for _, s := range [][2]int{
		{HipL, HeelL}, {HipR, HeelR}, {HipL, ToeL}, {HipR, ToeR}, {Pelvis, KneeL}, {Pelvis, KneeR},
		{Chest, KneeL}, {Chest, KneeR}, {HipL, HeelR}, {HipR, HeelL}, {Pelvis, ToeL}, {Pelvis, ToeR},
		{HipL, ToeR}, {HipR, ToeL}, {KneeL, KneeR}, {KneeL, HeelR}, {KneeR, HeelL},
		{HeelL, HeelR}, {ToeL, ToeR}, {HeelL, ToeR}, {HeelR, ToeL},
		{ShoulderL, HandL}, {ShoulderR, HandR}, {Chest, ElbowL}, {Chest, ElbowR}, {Pelvis, HandL}, {Pelvis, HandR},
		{Head, Pelvis}, {Neck, Pelvis},
	} {
		b.AddBeam(int32(s[0]), int32(s[1]), muscle, 0)
	}
	b.Transform(pos.Add(V(0, 0, 0.01)), q)
	for i := range b.Nodes { // keep Rest = local pose for renderers
		b.Nodes[i].Rest = rest[i]
	}
	return b
}

// Standing reports whether the dummy is still upright.
func Standing(b *softbody.Body) bool {
	return b.Nodes[Head].Pos.Z-minZ(b) > 1.3
}

func minZ(b *softbody.Body) float64 {
	z := b.Nodes[0].Pos.Z
	for i := range b.Nodes {
		if b.Nodes[i].Pos.Z < z {
			z = b.Nodes[i].Pos.Z
		}
	}
	return z
}
