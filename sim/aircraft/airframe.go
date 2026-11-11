package aircraft

import (
	"math"

	. "openroad/sim/mathx"
	"openroad/sim/softbody"
)

// The airframe is a soft body like the cars: point masses joined by beams
// that spring, yield (staying bent) and snap. Each part has its own nodes
// and beams and is fixed to the rest by its own mount beams, so a wing, the
// tailplane, the fin, the engine or a gear leg can bend, crumple or tear
// off on its own.

// Part ids.
const (
	PartFuselage = iota
	PartCabin
	PartEngine
	PartWingL
	PartWingR
	PartTail // tailplane (horizontal stabiliser and elevator)
	PartFin  // fin and rudder
	PartGearNose
	PartGearL
	PartGearR
	PartEngineL // twin: left and right engine nacelles
	PartEngineR
	NumParts
)

// PartNames name the parts (for the damage display).
var PartNames = [NumParts]string{"Fuselage", "Cabin", "Engine", "Left wing", "Right wing", "Tailplane", "Fin",
	"Nose gear", "Left gear", "Right gear", "Left engine", "Right engine"}

// Skin materials (colours for renderers).
const (
	MatPaint uint8 = iota
	MatTrim
	MatGlass
	MatMetal
	MatDark
)

// Type describes an aircraft model.
type Type struct {
	ID, Name    string
	Mass        float64 // kg
	WingArea    float64 // m²
	Span, Chord float64 // m
	MaxThrust   float64 // N at rest (all engines)
	PropVmax    float64 // m/s: thrust falls to zero here
	Twin        bool    // two engines on the wings (else one in the nose)
	LowWing     bool
	Scale       float64 // geometry scale against the Skylark's layout
	WheelR      float64
	Paint, Trim [3]float32
}

// Types are the aircraft in the game.
var (
	Skylark = Type{ID: "skylark", Name: "Skylark trainer", Mass: 980, WingArea: 17, Span: 10.6, Chord: 1.6,
		MaxThrust: 3400, PropVmax: 85, Scale: 1, WheelR: 0.3,
		Paint: [3]float32{0.92, 0.92, 0.9}, Trim: [3]float32{0.75, 0.12, 0.1}}
	Heron = Type{ID: "heron", Name: "Heron 40 commuter", Mass: 15000, WingArea: 62, Span: 26, Chord: 2.4,
		MaxThrust: 42000, PropVmax: 150, Twin: true, LowWing: true, Scale: 2.45, WheelR: 0.5,
		Paint: [3]float32{0.9, 0.91, 0.93}, Trim: [3]float32{0.1, 0.3, 0.65}}
)

// station is a fuselage cross-section: x, half width, bottom and top z
// (Skylark scale).
type station struct{ x, hw, zb, zt float64 }

var fuselage = []station{
	{2.75, 0.18, -0.15, 0.18}, // spinner / nose
	{2.2, 0.45, -0.45, 0.45},  // engine
	{1.4, 0.55, -0.6, 0.6},    // firewall
	{0.4, 0.56, -0.62, 0.8},   // cabin: front seats
	{-0.8, 0.55, -0.6, 0.8},   // cabin: rear
	{-2.0, 0.4, -0.35, 0.6},
	{-3.4, 0.28, -0.1, 0.45},
	{-4.8, 0.18, 0.05, 0.38},
	{-5.5, 0.1, 0.12, 0.32}, // tail
}

// airframe is the built structure.
type airframe struct {
	body      *softbody.Body
	core      []int32           // cabin nodes: the plane's reference frame
	mounts    [NumParts][]int32 // beams that fix each part to the rest
	partBeams [NumParts]int     // beams of each part
	wheels    [3]int32          // nose, left, right wheel hubs
	engines   []int32           // nodes the thrust acts on (nose, or the nacelles)
	props     []int32           // propeller hub nodes
	tips      [2]int32          // wing tips (left, right)
	tail      int32             // top of the fin
}

// build makes a type's airframe in body coordinates (X forward, Y left,
// Z up; the wheels' contact points 1.25·Scale below the origin).
func build(t Type) *airframe {
	s := t.Scale
	b := softbody.NewBody(NumParts)
	af := &airframe{body: b}
	S := func(x, y, z float64) Vec3 { return V(x*s, y*s, z*s) }
	stiff := s * s // bigger structures, stronger beams
	spec := func(k, c, yield, brk float64) softbody.BeamSpec {
		return softbody.BeamSpec{K: k * stiff, C: c * stiff, Deform: yield * stiff, Hardening: 1.5, BreakForce: brk * stiff, BreakStrain: 0.35}
	}
	var (
		frame = spec(1.6e6, 2500, 22e3, 0)
		skin  = spec(6e5, 900, 5e3, 0)
		wingB = spec(1.2e6, 1800, 7e3, 0)
		mount = spec(1.4e6, 2200, 20e3, 45e3)
		gear  = spec(9e5, 1500, 6e3, 12e3)
		tailB = spec(1.6e6, 1500, 5e3, 0)
	)
	beam := func(a, c int32, sp softbody.BeamSpec, part int) int32 {
		af.partBeams[part]++
		return b.AddBeam(a, c, sp, part)
	}
	mountBeam := func(a, c int32, part int) {
		af.mounts[part] = append(af.mounts[part], beam(a, c, mount, part))
	}
	tri := func(a, c, d int32, part int, mat uint8) { b.AddTri(a, c, d, part, mat) }
	node := func(p Vec3, m, r float64, part int) int32 { return b.AddNode(p, m, r*s, part) }

	// Fuselage: four corner nodes per station (bottom L/R, top L/R).
	type ring [4]int32 // BL, BR, TL, TR
	rings := make([]ring, len(fuselage))
	for i, st := range fuselage {
		part := PartFuselage
		m := 6.0
		switch {
		case i <= 1:
			part, m = PartEngine, 24
		case i <= 4:
			part, m = PartCabin, 25
		}
		if t.Twin && part == PartEngine { // the airliner's nose is just structure
			part, m = PartFuselage, 10
		}
		rings[i] = ring{
			node(S(st.x, st.hw, st.zb), m, 0.14, part), node(S(st.x, -st.hw, st.zb), m, 0.14, part),
			node(S(st.x, st.hw, st.zt), m, 0.14, part), node(S(st.x, -st.hw, st.zt), m, 0.14, part)}
		r := rings[i]
		sp := frame
		if part == PartFuselage {
			sp = skin
		}
		beam(r[0], r[1], sp, part)
		beam(r[2], r[3], sp, part)
		beam(r[0], r[2], sp, part)
		beam(r[1], r[3], sp, part)
		beam(r[0], r[3], sp, part)
		beam(r[1], r[2], sp, part)
		if i == 0 {
			continue
		}
		p := rings[i-1]
		lp := part
		if fuselage[i-1].x > 1.0 && part != PartEngine && !t.Twin {
			lp = PartEngine // the engine mount: the engine's own beams to the firewall
		}
		for k := 0; k < 4; k++ {
			if lp == PartEngine && part != PartEngine {
				mountBeam(p[k], r[k], PartEngine)
			} else {
				beam(p[k], r[k], sp, part)
			}
		}
		for _, d := range [][2]int{{0, 1}, {1, 0}, {2, 3}, {3, 2}, {0, 2}, {2, 0}, {1, 3}, {3, 1}} {
			beam(p[d[0]], r[d[1]], sp, part)
		}
		// Skin: bottom, top, sides (glass along the cabin).
		side := MatPaint
		if i == 3 || i == 4 {
			side = MatGlass
		}
		top := MatPaint
		if i == 3 && !t.Twin {
			top = MatGlass // windscreen
		}
		if t.Twin && i == 2 {
			top, side = MatGlass, MatPaint // the airliner's cockpit windows
		}
		tri(p[0], r[0], r[1], part, MatTrim)
		tri(p[0], r[1], p[1], part, MatTrim)
		tri(p[2], p[3], r[3], part, top)
		tri(p[2], r[3], r[2], part, top)
		tri(p[0], p[2], r[2], part, side)
		tri(p[0], r[2], r[0], part, side)
		tri(p[1], r[1], r[3], part, side)
		tri(p[1], r[3], p[3], part, side)
	}
	nose, last := rings[0], rings[len(rings)-1]
	tri(nose[0], nose[1], nose[3], PartFuselage, MatMetal)
	tri(nose[0], nose[3], nose[2], PartFuselage, MatMetal)
	tri(last[0], last[2], last[3], PartFuselage, MatPaint)
	tri(last[0], last[3], last[1], PartFuselage, MatPaint)
	for _, i := range []int{2, 3, 4} {
		af.core = append(af.core, rings[i][:]...)
	}
	if t.Twin {
		af.core = append(af.core, rings[5][:]...)
	}

	// Wings: three nodes per spanwise station (leading edge, spar top,
	// trailing edge), from the root on the cabin to the tip.
	wingZ := 0.8
	rootRing := [2]ring{rings[3], rings[4]} // fixed at the cabin's front and rear frames
	if t.LowWing {
		wingZ = -0.55
	}
	ys := []float64{0.62, 1.8, 3.0, 4.2, 5.3}
	le, te := 0.5, -1.1
	spar := spec(5e6, 3000, 16e3, 0) // the spar caps: they carry the bending
	for side, sg := range []float64{1, -1} {
		part := PartWingL + side
		var prev [4]int32 // leading edge, spar top, trailing edge, spar bottom
		for k, y := range ys {
			m := 4.0
			if k == 0 {
				m = 6
			}
			cur := [4]int32{node(S(le, sg*y, wingZ), m, 0.1, part), node(S(-0.15, sg*y, wingZ+0.13), m, 0.1, part),
				node(S(te, sg*y, wingZ), m, 0.08, part), node(S(-0.15, sg*y, wingZ-0.11), m, 0.1, part)}
			for a := 0; a < 4; a++ {
				for c := a + 1; c < 4; c++ {
					beam(cur[a], cur[c], wingB, part)
				}
			}
			if k == 0 { // root: to the cabin frames (the wing's mounts)
				zi := 2 // top corners for a high wing
				if t.LowWing {
					zi = 0
				}
				near, rear := rootRing[0][zi+side], rootRing[1][zi+side]
				for _, c := range cur {
					mountBeam(c, near, part)
					mountBeam(c, rear, part)
				}
				mountBeam(cur[0], rootRing[0][zi+1-side], part)
				mountBeam(cur[2], rootRing[1][zi+1-side], part)
				mountBeam(cur[3], rootRing[0][(zi+2)%4+side], part) // down to the frames' other corners
				mountBeam(cur[3], rootRing[1][(zi+2)%4+side], part)
			} else {
				for a := 0; a < 4; a++ {
					sp := wingB
					if a == 1 || a == 3 {
						sp = spar
					}
					beam(prev[a], cur[a], sp, part)
					beam(prev[a], cur[(a+1)%4], wingB, part)
					beam(prev[(a+1)%4], cur[a], wingB, part)
				}
				mat := MatPaint
				if k == len(ys)-1 {
					mat = MatTrim // coloured tips
				}
				tri(prev[0], cur[0], cur[1], part, mat) // upper surface
				tri(prev[0], cur[1], prev[1], part, mat)
				tri(prev[1], cur[1], cur[2], part, mat)
				tri(prev[1], cur[2], prev[2], part, mat)
				tri(prev[0], prev[3], cur[3], part, MatPaint) // underside
				tri(prev[0], cur[3], cur[0], part, MatPaint)
				tri(prev[3], prev[2], cur[2], part, MatPaint)
				tri(prev[3], cur[2], cur[3], part, MatPaint)
			}
			if k == 2 && !t.LowWing { // the strut: wing to the cabin floor
				mountBeam(cur[3], rings[3][side], part)
				mountBeam(cur[0], rings[3][side], part)
				mountBeam(cur[3], rings[4][side], part)
			}
			if t.Twin && k == 1 { // engine nacelle under the wing
				ep := PartEngineL + side
				n0 := node(S(1.2, sg*y, wingZ-0.05), 90, 0.25, ep)
				n1 := node(S(0.0, sg*y, wingZ-0.35), 90, 0.25, ep)
				for _, c := range cur {
					mountBeam(n0, c, ep)
					mountBeam(n1, c, ep)
				}
				beam(n0, n1, frame, ep)
				af.engines = append(af.engines, n0)
				af.props = append(af.props, n0)
			}
			if k == len(ys)-1 {
				af.tips[side] = cur[0]
			}
			prev = cur
		}
	}
	if !t.Twin {
		af.engines = []int32{nose[0], nose[1], nose[2], nose[3]}
		af.props = []int32{nose[0]} // the hub sits on the nose ring's centre (renderers average it)
	}

	// Tailplane and fin on the last two stations.
	r7, r8 := rings[7], rings[8]
	for side, sg := range []float64{1, -1} {
		a := node(S(-4.55, sg*1.8, 0.32), 3, 0.08, PartTail)
		c := node(S(-5.4, sg*1.8, 0.32), 3, 0.08, PartTail)
		beam(a, c, tailB, PartTail)
		for _, n := range []int32{r7[2], r7[3], r8[2], r8[3]} {
			mountBeam(a, n, PartTail)
			mountBeam(c, n, PartTail)
		}
		tri(a, c, r8[2+side], PartTail, MatPaint)
		tri(a, r8[2+side], r7[2+side], PartTail, MatPaint)
	}
	fa := node(S(-4.95, 0, 1.6), 2.5, 0.08, PartFin)
	fb := node(S(-5.6, 0, 1.65), 2.5, 0.08, PartFin)
	beam(fa, fb, tailB, PartFin)
	for _, n := range []int32{r7[2], r7[3], r8[2], r8[3]} {
		mountBeam(fa, n, PartFin)
		mountBeam(fb, n, PartFin)
	}
	tri(r7[2], fa, fb, PartFin, MatTrim)
	tri(r7[2], fb, r8[2], PartFin, MatTrim)
	af.tail = fb

	// Landing gear: wheel hubs on legs to the fuselage bottom.
	wr := t.WheelR / s // in layout units
	hubs := []Vec3{V(1.6, 0, -1.25+wr), V(-0.35, 1.25, -1.25+wr), V(-0.35, -1.25, -1.25+wr)}
	if t.Twin {
		hubs = []Vec3{V(3.6, 0, -1.25+wr), V(-0.2, 1.6, -1.25+wr), V(-0.2, -1.6, -1.25+wr)}
	}
	for i, h := range hubs {
		part := PartGearNose + i
		n := node(S(h.X, h.Y, h.Z), 12, 0.1, part)
		b.Nodes[n].Collide = false // the tyre model handles the ground (see substep)
		var to []int32
		switch { // braced to the frames' bottom and top corners: a leg can't fold up
		case i == 0:
			to = []int32{rings[1][0], rings[1][1], rings[2][0], rings[2][1], rings[1][2], rings[1][3], rings[2][2], rings[2][3]}
		default:
			to = []int32{rings[3][i-1], rings[4][i-1], rings[3][2-i], rings[4][2-i], rings[3][i+1], rings[4][i+1]}
		}
		for _, c := range to {
			af.mounts[part] = append(af.mounts[part], beam(n, c, gear, part))
		}
		af.wheels[i] = n
	}

	// Scale the node masses to the type's mass.
	k := t.Mass / b.TotalMass()
	for i := range b.Nodes {
		b.SetMass(int32(i), b.Nodes[i].Mass*k)
	}
	return af
}

// Inertia returns the airframe's principal moments about its centre of
// mass (body axes), for tests and tuning.
func (af *airframe) inertia() Vec3 {
	b := af.body
	var c Vec3
	m := 0.0
	for _, n := range b.Nodes {
		c = c.Add(n.Rest.Scale(n.Mass))
		m += n.Mass
	}
	c = c.Scale(1 / m)
	var I Vec3
	for _, n := range b.Nodes {
		r := n.Rest.Sub(c)
		I = I.Add(V((r.Y*r.Y+r.Z*r.Z)*n.Mass, (r.X*r.X+r.Z*r.Z)*n.Mass, (r.X*r.X+r.Y*r.Y)*n.Mass))
	}
	return I
}

func sq(x float64) float64 { return x * x }

var _ = math.Pi
