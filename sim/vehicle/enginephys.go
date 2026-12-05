package vehicle

import (
	"math"

	. "openroad/sim/mathx"
	pt "openroad/sim/powertrain"
	"openroad/sim/softbody"
)

// Engine state for presentation (sound, smoke), derived only from the
// simulated engine: whether it is really running, how badly it misfires,
// and the smoke its actual damage makes. Nothing here is random or kept
// from earlier: a repaired engine reads clean again, a stopped one silent.

// EngineRunning reports whether the engine is actually running: switched
// on, fuelled, not seized and turning at least at a stumbling idle.
func (v *Vehicle) EngineRunning() bool {
	if v.engineOff() || v.PT.Engine.Health <= 0 {
		return false
	}
	return v.PT.Engine.RPM() > 0.4*v.Def.Powertrain.Engine.IdleRPM
}

// EngineMisfire is the current misfire fraction (0 clean .. 1).
func (v *Vehicle) EngineMisfire() float64 {
	m := math.Max(v.PT.Engine.Misfire, v.fuelMisfire())
	if v.rough {
		m = math.Max(m, 0.25)
	}
	return Clamp01(m)
}

// Smoke kinds.
const (
	SmokeNone  = ""
	SmokeSteam = "steam" // white: coolant boiling off a damaged radiator or an overheating engine
	SmokeOil   = "oil"   // blue-grey: oil burning on a damaged engine
	SmokeBlack = "black" // black: rich, misfiring combustion under load
)

// EngineSmoke returns where smoke comes from (the engine), how much (0..1)
// and what kind, from the engine's actual condition. A healthy engine makes
// none.
func (v *Vehicle) EngineSmoke() (Vec3, float64, string) {
	bb := v.build
	if len(bb.Engine) == 0 || v.Def.Powertrain.Engine.Electric || v.noEngine {
		return Vec3{}, 0, SmokeNone
	}
	var p Vec3
	n := 0.0
	for _, e := range bb.Engine {
		if !v.Body.Nodes[e].Disabled {
			p = p.Add(v.Body.Nodes[e].Pos)
			n++
		}
	}
	if n == 0 {
		return Vec3{}, 0, SmokeNone
	}
	p = p.Scale(1 / n).Add(v.Frame.Dir(V(0, 0, 1)).Scale(0.35)) // out of the bay, above the block
	running := v.EngineRunning()
	d := v.Damage
	hot := Clamp01((v.EngineTemp - 108) / 25)
	leak := 0.0
	if !v.noRadiator && d.Radiator > 0.2 && v.coolant > 0.02 {
		leak = Clamp01((d.Radiator - 0.2) / 0.6) // a holed radiator steams while there is coolant to lose
	}
	steam := math.Max(hot, leak*(0.4+0.6*Clamp01((v.EngineTemp-60)/40)))
	if g := d.EngineParts.Gasket; running && g > 0.15 && v.coolant > 0.02 { // coolant burning in the cylinders
		steam = math.Max(steam, Clamp01((g-0.15)/0.5))
	}
	oil := 0.0
	if running {
		oil = Clamp01((d.Engine-0.25)/0.5) * (0.5 + 0.5*v.PT.Engine.Throttle)
	} else if d.Engine > 0.5 && v.EngineTemp > 70 {
		oil = 0.3 * Clamp01((d.Engine-0.5)/0.5) // a wrecked hot engine keeps smoking after it stops
	}
	if running && v.motor.init && v.motor.oil < 0.98 { // oil leaking onto the hot engine and exhaust
		oil = math.Max(oil, 0.25+0.5*(1-v.motor.oil))
	}
	black := 0.0
	if running {
		black = Clamp01((v.EngineMisfire()-0.3)/0.5) * v.PT.Engine.Throttle
	}
	switch {
	case oil >= steam && oil >= black && oil > 0.02:
		return p, oil, SmokeOil
	case steam >= black && steam > 0.02:
		return p, steam, SmokeSteam
	case black > 0.02:
		return p, black, SmokeBlack
	}
	return p, 0, SmokeNone
}

// ------------------------------------------------------------- engine block --

// The engine is a soft-body assembly of separate components, each with its
// own nodes, beams, mass and material, built in the same engine-local
// frame as its decor (engine.go), so its size and layout follow the
// vehicle's own engine. Every combustion vehicle gets it: it is built from
// the engine's name, size and mass, never per model. Each component is a
// cage of eight nodes (some shared with the component it bolts to), and
// the decor drawn on it deforms with that cage (Lattice): what the physics
// crushes is what the player sees crushed.
//
//   - block: eight corners around the two engine mass nodes, cast iron
//     (aluminium on light engines, heavier on diesels). It takes a heavy
//     squeeze to bend it, and it cracks (CrushStrain) rather than folds;
//   - cylinder head: an eight-node casting per bank (an inline engine has
//     one, a V two), bolted to the block deck by breakable beams that stand
//     for the head bolts and gasket. A head that is bent or lifted off its
//     deck loses compression; a blown gasket leaks coolant into the
//     cylinders;
//   - oil pan: thin stamped steel under the block, the engine's lowest
//     part, held by its flange. Dented or torn off, it leaks oil;
//   - intake manifold: a light casting on the side of an inline head, in
//     the valley of a V. Bent or cracked, it leaks air (misfire, power);
//   - exhaust manifold: steel headers on the other side, held by studs.
//     Cracked or torn off, it leaks exhaust (a little power);
//   - accessory drive: timing cover, pulleys, belt, water pump, alternator
//     and fan on brackets at the front of the block, the first part of the
//     engine a crushing nose reaches. Wrecked, the belt comes off and the
//     water pump stops (overheating);
//   - gearbox: the bellhousing and gearbox bolted behind the block, on its
//     own mount. Cracked or misaligned the clutch slips; torn off the
//     block, it drives nothing;
//   - coolant hoses: elastic lines from the radiator to the water pump.
//     They tear when the engine is shoved back or the nose torn away;
//   - radiator: a crushable core on the nose (bodygen.go).
//
// Contact stops connect the components to what can hit them: the nose and
// the radiator to the front of the engine, the engine to the firewall, the
// inner fenders to the sides of the engine, the hood to the heads, intake
// and accessories. Blows to the engine itself (another car, a pole, the
// ground) reach it through its own colliding nodes. Damage is never
// scripted: it is the plastic work and broken beams of each component, so
// it depends on how hard and from where the engine was hit.

// engineBuild lists the engine's components and their beams.
type engineBuild struct {
	style   string
	block   []int32   // the eight block corners (lattice order)
	heads   [][]int32 // per bank: eight head nodes (lattice order)
	pan     []int32   // four corners
	sump    []int32   // two nodes on the pan's centreline
	intake  []int32   // four
	exhaust [][]int32 // per bank: four
	acc     []int32   // accessory drive: four
	gearbox []int32   // four
	// Beams of each component (indices into Body.Beams).
	blockBeams, headBeams, gasketBeams, panBeams, flangeBeams, intakeBeams []int32
	exhaustBeams, studBeams, accBeams, bracketBeams, gearboxBeams, bellBeams, gearMount, hoseBeams []int32
	// impact: the engine's colliding nodes whose contact loads reach the block.
	impact []int32
}

// engineMaterial scales the yield strength of an engine's castings: cast
// iron blocks are the reference, aluminium yields and cracks sooner, a
// truck diesel is heavier still.
func engineMaterial(style string) (block, head float64) {
	switch style {
	case "v6tt": // all-aluminium sports engine
		return 0.8, 0.6
	case "twin": // small aluminium twin
		return 0.8, 0.6
	case "i4d", "i6d": // iron diesel block and head
		return 1.3, 1.0
	}
	return 1, 0.7 // iron block, aluminium head
}

// Strengths of the engine's castings and fittings (yield force per beam at
// Strength 1, iron). The block and gearbox are far stronger than any body
// panel, but not unbreakable: squeezed between a crushed nose and the
// firewall in a heavy crash they bend and crack.
const (
	blockYield   = 22e3
	headYield    = 6e3
	gasketYield  = 12e3
	gearboxYield = 12e3
)

// cageCorner is the local position of corner i of a box cage (bit 0 picks
// x0/x1, bit 1 y0/y1, bit 2 z0/z1).
func cageCorner(i int, x0, x1, y0, y1, z0, z1 float64) Vec3 {
	x, y, z := x0, y0, z0
	if i&1 == 1 {
		x = x1
	}
	if i&2 == 2 {
		y = y1
	}
	if i&4 == 4 {
		z = z1
	}
	return V(x, y, z)
}

// engineBlock builds the engine's components in the engine frame e (its
// length, height and orientation are already set).
func (bb *BodyBuild) engineBlock(def *Def, e *eng) {
	b := bb.Body
	sh := bb.shape
	k := def.Strength
	em := def.EngineMass
	l, h := e.l, e.h
	eb := &engineBuild{style: e.style}
	bb.Eng = eb
	matBlock, matHead := engineMaterial(e.style)
	vee := e.style == "v8" || e.style == "v6tt"
	bw, pw, z0, z1 := 0.17, 0.13, 0.18*h, 0.62*h // block half-width, pan half-width, block bottom and deck
	if vee {
		bw, pw, z0, z1 = 0.2, 0.15, 0.16*h, 0.56*h
	}
	// beam joins two nodes, unless they are too close for a stable beam.
	beam := func(a, c int32, s softbody.BeamSpec, p Part, out *[]int32) {
		if b.Nodes[a].Rest.Dist(b.Nodes[c].Rest) < 0.035 {
			return
		}
		id := b.AddBeam(a, c, s, int(p))
		if out != nil {
			*out = append(*out, id)
		}
	}
	full := func(ns []int32, s softbody.BeamSpec, p Part, out *[]int32) {
		for i := range ns {
			for j := i + 1; j < len(ns); j++ {
				beam(ns[i], ns[j], s, p, out)
			}
		}
	}
	// bolt joins every node of ns to its n nearest nodes among to.
	bolt := func(ns []int32, n int, to []int32, s softbody.BeamSpec, p Part, out *[]int32) {
		for _, a := range ns {
			var far []int32
			for _, c := range to {
				if b.Nodes[a].Rest.Dist(b.Nodes[c].Rest) >= 0.035 {
					far = append(far, c)
				}
			}
			for _, c := range bb.nearest(b.Nodes[a].Rest, n, far) {
				beam(a, c, s, p, out)
			}
		}
	}
	e0, e1 := bb.Engine[0], bb.Engine[1]
	// The components are built around the engine's mass nodes. Where the
	// decor is drawn elsewhere (a rear engine shown ahead of the axle) it
	// rides on them at that offset.
	pe := *e
	if mx := (b.Nodes[e0].Rest.X + b.Nodes[e1].Rest.X) / 2; math.Abs(pe.o.X-mx) > 0.3 {
		pe.o.X = mx
	}
	off := e.o.Sub(pe.o)
	add := func(local Vec3, m, r float64, p Part) int32 { return b.AddNode(pe.at(local), m, r, int(p)) }
	lat := func(n [8]int32, own []int32) kit {
		return bb.latticeKit(n, [3]int32{own[0], own[1], own[2]}, off)
	}

	// Masses: 40 % of the engine stays on the two mass nodes (on the
	// mounts), the rest is spread over the components.
	mc, mhTotal, mp, mi := em*0.04, em*0.12, em*0.01, em*0.005
	mxTotal, ma, mg := em*0.03, em*0.01, em*0.0075
	for _, n := range []int32{e0, e1} {
		b.SetMass(n, b.Nodes[n].Mass-em*0.3)
	}

	// Block.
	for i := 0; i < 8; i++ {
		eb.block = append(eb.block, add(cageCorner(i, -l/2, l/2, -bw, bw, z0, z1), mc, 0.06, PartEngine))
	}
	block := softbody.BeamSpec{K: math.Min(6e6, mc*2.5e5), C: mc * 60, Deform: blockYield * k * matBlock,
		Hardening: 2.5, BreakStrain: 0.05, CrushStrain: 0.08}
	full(eb.block, block, PartEngine, &eb.blockBeams)
	for _, n := range eb.block {
		beam(n, e0, block, PartEngine, &eb.blockBeams)
		beam(n, e1, block, PartEngine, &eb.blockBeams)
	}
	var c Vec3 // the block's own centre (the mass nodes may sit elsewhere)
	for _, n := range eb.block {
		c = c.Add(b.Nodes[n].Rest.Scale(1.0 / 8))
	}
	// Collision faces of the block (material MatBayDeck: not drawn), so
	// other vehicles hit a hard block, not empty space.
	for _, f := range [][4]int{{0, 1, 3, 2}, {4, 6, 7, 5}, {0, 4, 5, 1}, {2, 3, 7, 6}, {0, 2, 6, 4}, {1, 5, 7, 3}} {
		for _, t := range [][3]int{{f[0], f[1], f[2]}, {f[0], f[2], f[3]}} {
			b.AddTri(eb.block[t[0]], eb.block[t[1]], eb.block[t[2]], int(PartEngine), MatBayDeck)
			orientLast(b, c)
		}
	}
	bl := eb.block
	deck := []int32{bl[4], bl[5], bl[6], bl[7]}
	bottom := []int32{bl[0], bl[1], bl[2], bl[3]}

	// Cylinder heads: an eight-node casting per bank on the deck.
	banks := 1
	if vee {
		banks = 2
	}
	mh := mhTotal / float64(8*banks)
	casting := softbody.BeamSpec{K: mh * 2e5, C: mh * 60, Deform: headYield * k * matHead, Hardening: 2, BreakStrain: 0.1, CrushStrain: 0.15}
	gasket := softbody.BeamSpec{K: mh * 2e5, C: mh * 60, Deform: gasketYield * k * matHead, Hardening: 0.5, BreakStrain: 0.08}
	for bank := 0; bank < banks; bank++ {
		var nodes []int32
		for i := 0; i < 8; i++ {
			var p Vec3
			if vee { // each bank leans outward
				s := 1.0 - 2*float64(bank)
				q := QuatFromAxisAngle(V(1, 0, 0), -s*0.65)
				hz := math.Max(0.03, 0.08*h)
				p = V(0, s*0.19, 0.66*h).Add(q.Rotate(cageCorner(i, -l*0.47, l*0.47, -0.09, 0.09, -hz, hz)))
			} else {
				p = cageCorner(i, -l*0.48, l*0.48, -0.11, 0.11, z1+0.06*h, math.Max(0.92*h, z1+0.06*h+0.05))
				if i&4 == 4 { // the head and its cam cover are a little wider on top
					p.Y *= 0.14 / 0.11
				}
			}
			nodes = append(nodes, add(p, mh, 0.05, PartCylinderHead))
		}
		full(nodes, casting, PartCylinderHead, &eb.headBeams)
		// Head bolts run the full height of the head: every head node is
		// held to the deck, which keeps the head from rocking on it. (Very
		// short ties would read millimetres of shake as a lifted head.)
		for _, n := range nodes {
			for _, d := range deck {
				if b.Nodes[n].Rest.Dist(b.Nodes[d].Rest) >= 0.1 {
					beam(n, d, gasket, PartCylinderHead, &eb.gasketBeams)
				}
			}
		}
		eb.heads = append(eb.heads, nodes)
	}
	var headAll []int32
	for _, hn := range eb.heads {
		headAll = append(headAll, hn...)
	}

	// Oil pan under the block, held by its flange.
	pan := softbody.BeamSpec{K: mp * 1.5e5, C: mp * 40, Deform: 1.6e3 * k, Hardening: 2, BreakStrain: 0.35}
	flange := softbody.BeamSpec{K: mp * 1.5e5, C: mp * 40, Deform: 5e3 * k, Hardening: 1, BreakStrain: 0.15, CrushStrain: 0.4}
	for i := 0; i < 4; i++ {
		eb.pan = append(eb.pan, add(cageCorner(i, -l*0.42, l*0.42, -pw, pw, 0, 0), mp*0.75, 0.03, PartOilPan))
	}
	// The sump along the pan's centreline, so a rock narrower than the pan
	// cannot slip between its corners.
	for _, x := range []float64{-l * 0.21, l * 0.21} {
		eb.sump = append(eb.sump, add(V(x, 0, 0), mp/2, 0.03, PartOilPan))
	}
	panAll := append(append([]int32{}, eb.pan...), eb.sump...)
	full(panAll, pan, PartOilPan, &eb.panBeams)
	for _, n := range panAll {
		for _, d := range bottom {
			beam(n, d, flange, PartOilPan, &eb.flangeBeams)
		}
	}

	// Intake manifold: on the side of an inline head, in the valley of a V.
	runner := softbody.BeamSpec{K: mi * 1.5e5, C: mi * 40, Deform: 4e3 * k, Hardening: 1.5, BreakStrain: 0.3}
	bolts := softbody.BeamSpec{K: mi * 1.5e5, C: mi * 40, Deform: 6e3 * k, Hardening: 0.5, BreakStrain: 0.15, CrushStrain: 0.3}
	var intakeLat [8]int32
	if vee {
		for i := 0; i < 4; i++ {
			eb.intake = append(eb.intake, add(cageCorner(i, -l*0.4, l*0.4, -0.12, 0.12, 0.9*h, 0.9*h), mi, 0.04, PartIntake))
		}
		// The cage's floor is the inner lower edge of each bank's head.
		inner := func(bank int) [2]int32 {
			var r [2]int32
			for _, x := range []int{0, 1} {
				best, bi := math.Inf(1), int32(-1)
				for i, n := range eb.heads[bank] {
					if i&1 == x && i&4 == 0 {
						if y := math.Abs(b.Nodes[n].Rest.Sub(pe.o).Y); y < best {
							best, bi = y, n
						}
					}
				}
				r[x] = bi
			}
			return r
		}
		neg, pos := inner(1), inner(0) // bank 1 leans to -y'
		intakeLat = [8]int32{neg[0], neg[1], pos[0], pos[1], eb.intake[0], eb.intake[1], eb.intake[2], eb.intake[3]}
	} else {
		for _, i := range []int{0, 1, 4, 5} {
			eb.intake = append(eb.intake, add(cageCorner(i, -l*0.4, l*0.4, 0.32, 0.32, 0.6*h, 0.76*h), mi, 0.04, PartIntake))
		}
		hd := eb.heads[0]
		intakeLat = [8]int32{hd[2], hd[3], eb.intake[0], eb.intake[1], hd[6], hd[7], eb.intake[2], eb.intake[3]}
	}
	full(eb.intake, runner, PartIntake, &eb.intakeBeams)
	bolt(eb.intake, 2, headAll, bolts, PartIntake, &eb.intakeBeams)
	bolt(eb.intake, 1, deck, bolts, PartIntake, &eb.intakeBeams)

	// Exhaust manifolds: steel headers on the outer side of each bank.
	mx := mxTotal / float64(4*banks)
	manifold := softbody.BeamSpec{K: mx * 1.5e5, C: mx * 40, Deform: 5e3 * k, Hardening: 1.5, BreakStrain: 0.25}
	studs := softbody.BeamSpec{K: mx * 1.5e5, C: mx * 40, Deform: 4e3 * k, Hardening: 0.5, BreakStrain: 0.12, CrushStrain: 0.3}
	var exhaustLat [][8]int32
	for bank := 0; bank < banks; bank++ {
		s, y, zl, zh := -1.0, -0.3, 0.15*h, 0.62*h // inline: opposite the intake
		if vee {
			s = 1.0 - 2*float64(bank)
			y, zl, zh = s*0.37, 0.12*h, 0.5*h
		}
		var ex []int32
		for _, i := range []int{0, 1, 4, 5} {
			ex = append(ex, add(cageCorner(i, -l*0.42, l*0.42, y, y, zl, zh), mx, 0.04, PartExhaustManifold))
		}
		in := []int32{bl[0], bl[1], bl[4], bl[5]} // the block's side under this bank
		if s > 0 {
			in = []int32{bl[2], bl[3], bl[6], bl[7]}
		}
		full(ex, manifold, PartExhaustManifold, &eb.exhaustBeams)
		bolt(ex, 2, append(append([]int32{}, in...), eb.heads[bank]...), studs, PartExhaustManifold, &eb.studBeams)
		exhaustLat = append(exhaustLat, [8]int32{in[0], in[1], ex[0], ex[1], in[2], in[3], ex[2], ex[3]})
		eb.exhaust = append(eb.exhaust, ex)
	}

	// Accessory drive on brackets at the front (pulley end) of the block.
	casingA := softbody.BeamSpec{K: ma * 1.5e5, C: ma * 40, Deform: 8e3 * k, Hardening: 1.5, BreakStrain: 0.2}
	bracket := softbody.BeamSpec{K: ma * 1.5e5, C: ma * 40, Deform: 6e3 * k, Hardening: 1, BreakStrain: 0.2, CrushStrain: 0.3}
	front := []int32{bl[1], bl[3], bl[5], bl[7]}
	da := 0.13 // depth of the drive ahead of the block, up to the room left before the radiator
	if r := bb.Radiator; r >= 0 && pe.q == QuatIdent && def.EngineX >= sh.CabinFront {
		blockFront := math.Inf(-1)
		for _, n := range front {
			blockFront = math.Max(blockFront, b.Nodes[n].Rest.X)
		}
		if room := b.Nodes[r].Rest.X - 0.08 - blockFront; room < da {
			da = math.Max(0.06, room)
		}
	}
	for _, i := range []int{0, 2, 4, 6} {
		eb.acc = append(eb.acc, add(cageCorner(i, 0, 0, -0.17, 0.17, 0.15*h, 0.75*h).Add(V(l/2+da, 0, 0)), ma, 0.04, PartAccessories))
	}
	full(eb.acc, casingA, PartAccessories, &eb.accBeams)
	bolt(eb.acc, 3, front, bracket, PartAccessories, &eb.bracketBeams)
	a := eb.acc
	accLat := [8]int32{bl[1], a[0], bl[3], a[1], bl[5], a[2], bl[7], a[3]}

	// Gearbox behind the block, on its own mount.
	gl := 0.18
	if e.style == "i4d" {
		gl = 0.28
	}
	gcase := softbody.BeamSpec{K: mg * 2e5, C: mg * 60, Deform: gearboxYield * k, Hardening: 1.5, BreakStrain: 0.1, CrushStrain: 0.12}
	bell := softbody.BeamSpec{K: mg * 2e5, C: mg * 60, Deform: 8e3 * k, Hardening: 0.5, BreakStrain: 0.08, CrushStrain: 0.15}
	rearFace := []int32{bl[0], bl[2], bl[4], bl[6]}
	for _, i := range []int{0, 2, 4, 6} {
		eb.gearbox = append(eb.gearbox, add(cageCorner(i, 0, 0, -0.13, 0.13, 0.2*h, 0.6*h).Add(V(-l/2-gl, 0, 0)), mg, 0.05, PartGearbox))
	}
	full(eb.gearbox, gcase, PartGearbox, &eb.gearboxBeams)
	bolt(eb.gearbox, 3, rearFace, bell, PartGearbox, &eb.bellBeams)
	g := eb.gearbox
	gearLat := [8]int32{g[0], bl[0], g[1], bl[2], g[2], bl[4], g[3], bl[6]}
	{ // the gearbox mount: the low end of the box on the nearest floor cross
		// member that is not part of a wheel's mount cluster (tying it into
		// a cluster would stiffen that wheel's suspension). With none
		// within reach the gearbox hangs off the block alone.
		cluster := map[int32]bool{}
		for _, ns := range bb.Clusters {
			for _, n := range ns {
				cluster[n] = true
			}
		}
		gx := (b.Nodes[g[0]].Rest.X + b.Nodes[g[1]].Rest.X) / 2
		best := -1
		for i := 1; i < len(bb.sts)-1; i++ {
			st := &bb.sts[i]
			if cluster[st.F[0]] || cluster[st.F[1]] || math.Abs(st.x-gx) > 0.8 {
				continue
			}
			if best < 0 || math.Abs(st.x-gx) < math.Abs(bb.sts[best].x-gx) {
				best = i
			}
		}
		if best >= 0 {
			mount := softbody.BeamSpec{K: math.Min(2e5, mg*1.2e5), C: mg * 40, Deform: 6e3 * k, Hardening: 1, BreakStrain: 0.35}
			for _, n := range g[:2] {
				for _, f := range bb.sts[best].F {
					beam(n, f, mount, PartGearbox, &eb.gearMount)
				}
			}
		}
	}

	// Coolant hoses from the radiator's tanks to the water pump.
	if r := bb.Radiator; r >= 0 && len(bb.RadCore) == 4 {
		hose := softbody.BeamSpec{K: 3e3, C: 8, Deform: 150, BreakStrain: 0.25}
		for _, rn := range []int32{bb.RadCore[1], bb.RadCore[3]} { // upper and lower tank
			p := b.Nodes[rn].Rest
			t := bb.nearest(p, 1, a)[0]
			if d := p.Dist(b.Nodes[t].Rest); d > 0.06 && d < 1.2 {
				beam(rn, t, hose, PartCooling, &eb.hoseBeams)
			}
		}
	}

	bb.keepEngineHeight(em, e0, e1, func(zl float64) float64 { return pe.at(V(0, 0, zl)).Z }, (z0+z1)/2, vee, h)

	// Mounts tear when stretched far enough (they used to be unbreakable).
	isEng := func(i int32) bool { return Part(b.Nodes[i].Part) == PartEngine }
	for i := range b.Beams {
		bm := &b.Beams[i]
		if Part(bm.Part) == PartEngine && isEng(bm.A) != isEng(bm.B) && bm.Gap == 0 {
			bm.BreakStrain = 0.35
		}
	}

	// Decor follows (and deforms with) the components it belongs to.
	e.kb = lat([8]int32(eb.block), eb.block)
	e.kp = lat([8]int32{eb.pan[0], eb.pan[1], eb.pan[2], eb.pan[3], bl[0], bl[1], bl[2], bl[3]}, eb.pan)
	for i, hn := range eb.heads {
		e.kh[i] = lat([8]int32(hn), hn)
		e.kx[i] = lat(exhaustLat[i], eb.exhaust[i])
	}
	if banks == 1 {
		e.kh[1], e.kx[1] = e.kh[0], e.kx[0]
	}
	e.ki = lat(intakeLat, eb.intake)
	e.ka = lat(accLat, eb.acc)
	e.kg = lat(gearLat, eb.gearbox)

	// Every colliding engine node passes the blows it takes to the block.
	for i := range b.Nodes {
		if p := Part(b.Nodes[i].Part); engineComponent(p) && p != PartOilPan && b.Nodes[i].Collide {
			eb.impact = append(eb.impact, int32(i))
		}
	}

	// stop adds a contact stop from engine node a to body node t that
	// engages once they have closed to clearance along the given axis
	// (0 X, 1 Y).
	stop := func(a, t int32, clearance float64, axis int) {
		pa, pt := b.Nodes[a].Rest, b.Nodes[t].Rest
		d := pa.Dist(pt)
		along, perp := math.Abs(pa.X-pt.X), math.Hypot(pa.Y-pt.Y, pa.Z-pt.Z)
		if axis == 1 {
			along, perp = math.Abs(pa.Y-pt.Y), math.Hypot(pa.X-pt.X, pa.Z-pt.Z)
		}
		if d < 0.1 || along <= clearance {
			return
		}
		gap := math.Max(0.01, d-math.Hypot(clearance, perp))
		b.AddBeam(a, t, softbody.BeamSpec{K: math.Min(8e5, b.Nodes[t].Mass*1.2e5), C: 400, Gap: gap / d}, b.Nodes[a].Part)
	}

	// The sides: an inner fender (and the wheel behind it) pushed in by a
	// side impact reaches the side of the engine.
	all := append(append(append(append(append([]int32{}, eb.block...), headAll...), eb.acc...), eb.gearbox...), eb.intake...)
	for _, ex := range eb.exhaust {
		all = append(all, ex...)
	}
	x0, x1 := math.Inf(1), math.Inf(-1)
	for _, n := range eb.block {
		x0, x1 = math.Min(x0, b.Nodes[n].Rest.X), math.Max(x1, b.Nodes[n].Rest.X)
	}
	// (Only an engine in a front bay: an engine hung under the floor sits
	// between frame rails, and stops a few centimetres from the body sides
	// made it a rigid cross brace that stiffened the chassis in roll.)
	bay := def.EngineX >= sh.CabinFront
	for sd, s := range []float64{1, -1} { // station side 0 is +Y
		if !bay {
			break
		}
		outer := 0.0
		for _, n := range all {
			outer = math.Max(outer, s*b.Nodes[n].Rest.Y)
		}
		var side []int32
		for _, n := range all {
			if s*b.Nodes[n].Rest.Y > outer-0.06 {
				side = append(side, n)
			}
		}
		for i := 1; i < len(bb.sts)-1; i++ {
			st := &bb.sts[i]
			// Only the bay's own sides: the cabin's doors and pillars
			// behind the firewall must not be held up by the engine.
			lo, hi := math.Max(x0-0.2, sh.CabinFront+0.05), x1+0.2
			if st.x < lo || st.x > hi {
				continue
			}
			inner := st.hw - 0.12 // body side to the frame rail
			if fa, ax := sh.Wheelbase/2, def.Front; ax.HalfTrack > 0 && math.Abs(st.x-fa) < ax.Radius+0.3 {
				inner = math.Min(inner, ax.HalfTrack-ax.Width/2-0.05) // the inner wheel arch
			}
			for _, n := range side {
				dy := st.hw - s*b.Nodes[n].Rest.Y
				clr := math.Max(0.1, st.hw-inner+0.03)
				if dy-clr < 0.05 { // at least 5 cm of crush before the side meets the engine
					clr = dy - 0.05
				}
				if clr < 0.03 {
					continue
				}
				for _, t := range []int32{st.F[sd], st.T[sd]} {
					stop(n, t, clr, 1)
				}
			}
		}
	}

	if def.EngineX < sh.CabinFront { // cab-over: the engine hangs under the bed, away from the nose
		return
	}
	// The front: the nose (stations ahead of the engine) crumples onto the
	// accessory drive, then onto the block; the block is driven into the
	// firewall.
	maxX := math.Inf(-1)
	for _, n := range all {
		maxX = math.Max(maxX, b.Nodes[n].Rest.X)
	}
	var fronts, rear []int32
	for _, n := range all {
		if x := b.Nodes[n].Rest.X; x > maxX-0.06 {
			fronts = append(fronts, n)
		}
	}
	for _, n := range eb.block {
		if x := b.Nodes[n].Rest.X; x > x1-0.02 {
			fronts = append(fronts, n)
		} else if x < x0+0.02 {
			rear = append(rear, n)
		}
	}
	for i := range bb.sts {
		st := &bb.sts[i]
		if i == len(bb.sts)-1 {
			continue
		}
		for _, a := range fronts {
			if ax := b.Nodes[a].Rest.X; st.x > ax+0.05 && st.x < ax+0.7 {
				for _, n := range []int32{st.F[0], st.F[1], st.T[0], st.T[1]} {
					stop(a, n, 0.04, 0)
				}
			}
		}
		if st.x < x0-0.02 && st.x > x0-0.5 && st.x >= sh.CabinFront-0.3 {
			for _, n := range []int32{st.F[0], st.F[1], st.T[0], st.T[1]} {
				for _, a := range rear {
					stop(a, n, 0.03, 0)
				}
			}
		}
	}
	// The top of the crushing nose (the upper radiator support) reaches
	// the front of the heads, the intake and the accessories.
	var tops []int32
	for _, hn := range eb.heads {
		tops = append(tops, hn[4:]...)
	}
	tops = append(append(tops, eb.intake...), eb.acc[2:]...)
	headFront := math.Inf(-1)
	for _, n := range tops {
		headFront = math.Max(headFront, b.Nodes[n].Rest.X)
	}
	var upper []int32
	for _, n := range tops {
		if b.Nodes[n].Rest.X > headFront-0.05 {
			upper = append(upper, n)
		}
	}
	for i := range bb.sts {
		st := &bb.sts[i]
		if st.x > headFront+0.05 && st.x < headFront+0.7 && i < len(bb.sts)-1 {
			for _, n := range st.T {
				for _, a := range upper {
					stop(a, n, 0.04, 0)
				}
			}
		}
	}
	// The radiator core is crushed between the nose and the engine.
	for _, r := range append([]int32{bb.Radiator}, bb.RadCore...) {
		if r < 0 {
			continue
		}
		p := b.Nodes[r].Rest
		for _, f := range bb.nearest(p, 2, fronts) {
			if dx := p.X - b.Nodes[f].Rest.X; dx > 0.05 && dx < 0.8 {
				b.AddBeam(r, f, radStop(p, b.Nodes[f].Rest, 0.04), int(PartRadiator))
			}
		}
	}
	// The hood crumples down onto the heads, the intake and the accessories.
	for _, n := range tops {
		p := b.Nodes[n].Rest
		best, bi := math.Inf(1), int32(-1)
		for _, hn := range bb.HoodNodes {
			q := b.Nodes[hn].Rest
			if d := math.Hypot(q.X-p.X, q.Y-p.Y); d < 0.3 && q.Z-p.Z > 0.05 && d < best {
				best, bi = d, hn
			}
		}
		if bi >= 0 {
			q := b.Nodes[bi].Rest
			b.AddBeam(bi, n, stopSpec(b.Nodes[bi].Mass, q.Z-p.Z-0.03, q.Dist(p)), b.Nodes[n].Part)
		}
	}
}

// keepEngineHeight keeps the engine's centre of mass as high as it was
// before the engine had its fittings: the mass taken from the two mount
// nodes (high, on the mounts) for the new low-hung components would lower
// it, and a lower engine changes how a vehicle leans and tips (a
// three-wheeler most of all). The damage model must not change the
// handling, so the share left on the mount nodes is chosen to restore the
// original height: half on the mounts, the block, a head at 0.78 h (V:
// 0.69 h), the pan, and an intake at 0.68 h (V: 0.8 h). Total mass is
// unchanged.
func (bb *BodyBuild) keepEngineHeight(em float64, e0, e1 int32, z func(local float64) float64, blockZ float64, vee bool, h float64) {
	b := bb.Body
	zm := (b.Nodes[e0].Rest.Z + b.Nodes[e1].Rest.Z) / 2
	headZ, intakeZ := 0.78*h, 0.68*h
	if vee {
		headZ, intakeZ = 0.69*h, 0.8*h
	}
	target := 0.5*zm + 0.32*z(blockZ) + 0.12*z(headZ) + 0.04*z(0) + 0.02*z(intakeZ)
	var comp []int32
	mc, zc := 0.0, 0.0
	for i := range b.Nodes {
		n := &b.Nodes[i]
		if int32(i) == e0 || int32(i) == e1 || !engineComponent(Part(n.Part)) {
			continue
		}
		comp = append(comp, int32(i))
		mc += n.Mass
		zc += n.Mass * n.Rest.Z
	}
	if mc <= 0 || math.Abs(zm-zc/mc) < 1e-3 {
		return
	}
	zc /= mc
	f := Clamp((target-zc)/(zm-zc), 0.3, 0.65) // share on the mount nodes
	b.SetMass(e0, f*em/2)
	b.SetMass(e1, f*em/2)
	k := (1 - f) * em / mc
	in := map[int32]bool{}
	for _, n := range comp {
		b.SetMass(n, b.Nodes[n].Mass*k)
		in[n] = true
	}
	// The components' beams were sized for their masses: lighter, they get
	// proportionally softer, so every node stays as stable to integrate.
	if k < 1 {
		for i := range b.Beams {
			if bm := &b.Beams[i]; in[bm.A] || in[bm.B] {
				bm.K *= k
				bm.C *= k
			}
		}
	}
}

// beamDamage is the damage (0..1) of a group of beams: their plastic work
// against their capacity (times gain), plus the share of them broken.
// Beams broken by removing components are not damage.
func (v *Vehicle) beamDamage(ids []int32, gain float64) (dmg, broken float64) {
	b := v.Body
	var work, cap float64
	n, nb := 0, 0
	for _, id := range ids {
		if v.preBroken[id] {
			continue
		}
		bm := &b.Beams[id]
		n++
		if bm.Broken {
			nb++
		}
		work += bm.PlasticWork
		cap += bm.Deform*bm.Rest0*0.15 + 1
	}
	if n == 0 {
		return 0, 0
	}
	broken = float64(nb) / float64(n)
	return Clamp01(work/cap*gain + broken*1.5), broken
}

// EngineDamage is the state of each engine component (0 intact .. 1
// destroyed), all measured from the soft body.
type EngineDamage struct {
	Block       float64 `json:"block"`       // bent or cracked block
	Head        float64 `json:"head"`        // warped or cracked cylinder head(s)
	Gasket      float64 `json:"gasket"`      // head bolts and gasket: lifted, stretched or blown
	OilPan      float64 `json:"oilPan"`      // dented or holed oil pan
	PanTorn     float64 `json:"panTorn"`     // share of the pan's flange torn off
	Intake      float64 `json:"intake"`      // bent or cracked intake manifold
	Radiator    float64 `json:"radiator"`    // crushed radiator core
	Mounts      float64 `json:"mounts"`      // yielded or torn engine mounts
	Shift       float64 `json:"shift"`       // engine shoved out of place
	Internal    float64 `json:"internal"`    // blows to the block (bent rods, cracked castings)
	Wear        float64 `json:"wear"`        // from running short of oil
	Compression float64 `json:"compression"` // compression lost (head and gasket)
	Exhaust     float64 `json:"exhaust"`     // bent, cracked or torn-off exhaust manifold
	Drive       float64 `json:"drive"`       // accessory drive: pulleys, belt, water pump, alternator
	BeltOff     bool    `json:"beltOff"`     // the belt is off: the water pump no longer turns
	Gearbox     float64 `json:"gearbox"`     // bellhousing, gearbox case and its mount
	Decoupled   float64 `json:"decoupled"`   // clutch capacity lost to the gearbox damage (1: no drive)
	Cooling     float64 `json:"cooling"`     // coolant circuit: hoses torn, pump stopped
	Hoses       float64 `json:"hoses"`       // share of the coolant hoses torn (they pour coolant out)
	Deform      float64 `json:"deform"`      // how far the engine's castings are bent out of shape (m)
}

// engineCondition measures every engine component and returns the
// mechanical damage (0..1) they cause together.
func (v *Vehicle) engineCondition() (EngineDamage, float64) {
	var d EngineDamage
	b := v.Body
	eb := v.build.Eng
	if eb == nil {
		return d, 0
	}
	d.Block, _ = v.beamDamage(eb.blockBeams, 6)
	d.Head, _ = v.beamDamage(eb.headBeams, 6)
	d.Gasket = v.gasketDamage()
	d.OilPan, _ = v.beamDamage(eb.panBeams, 3)
	flange, torn := v.beamDamage(eb.flangeBeams, 3)
	d.OilPan, d.PanTorn = math.Max(d.OilPan, flange), torn
	d.Intake, _ = v.beamDamage(eb.intakeBeams, 3)
	// The radiator's tubes split at small strains: it is wrecked long
	// before its beams have absorbed what a panel's would.
	rad, _ := v.beamDamage(v.build.RadBeams, 3)
	d.Radiator = math.Max(v.Damage.Parts[PartRadiator], rad)
	if !v.removedPart[PartRadiator] {
		v.Damage.Parts[PartRadiator] = d.Radiator
	}

	isEng := func(i int32) bool { return Part(b.Nodes[i].Part) == PartEngine }
	var mWork, mCap float64
	nm, broken := 0, 0
	for i := range b.Beams {
		bm := &b.Beams[i]
		if Part(bm.Part) != PartEngine || bm.Gap > 0 || isEng(bm.A) == isEng(bm.B) || v.preBroken[int32(i)] {
			continue
		}
		nm++
		if bm.Broken {
			broken++
		}
		mWork += bm.PlasticWork
		mCap += bm.Deform*bm.Rest0*0.15 + 1
	}
	if nm > 0 {
		d.Mounts = Clamp01(float64(broken)/float64(nm)*1.5 + mWork/math.Max(mCap, 1))
	}
	bb := v.build
	if len(bb.Engine) >= 2 && v.Frame != nil {
		var l, r Vec3
		n := 0.0
		for _, e := range bb.Engine[:2] {
			if !b.Nodes[e].Disabled {
				l, r = l.Add(v.local(e)), r.Add(b.Nodes[e].Rest)
				n++
			}
		}
		if n > 0 {
			d.Shift = Clamp01((l.Scale(1/n).Dist(r.Scale(1/n)) - 0.06) / 0.3)
		}
	}
	// A bent head or a lifted, blown gasket loses compression.
	d.Compression = Clamp01(math.Max(0.9*d.Head, d.Gasket))

	// Exhaust manifold: the pipes themselves and the studs holding them.
	pipes, _ := v.beamDamage(eb.exhaustBeams, 3)
	studs, studsOff := v.beamDamage(eb.studBeams, 3)
	d.Exhaust = Clamp01(math.Max(pipes, studs) + studsOff)
	// Accessory drive: crushed pulleys and brackets throw the belt; with the
	// belt off (or the drive torn away) the water pump stops.
	acc, _ := v.beamDamage(eb.accBeams, 2)
	brk, brkOff := v.beamDamage(eb.bracketBeams, 2)
	d.Drive = Clamp01(math.Max(acc, brk) + brkOff)
	d.BeltOff = d.Drive > 0.5
	// Gearbox: a cracked case or bellhousing and a torn mount misalign the
	// input shaft (the clutch slips); torn off the block it drives nothing.
	gcase, _ := v.beamDamage(eb.gearboxBeams, 4)
	bell, bellOff := v.beamDamage(eb.bellBeams, 4)
	mount, _ := v.beamDamage(eb.gearMount, 2)
	d.Gearbox = Clamp01(math.Max(math.Max(gcase, bell), 0.5*mount) + bellOff)
	d.Decoupled = 0
	if d.Gearbox > 0.3 {
		d.Decoupled = Clamp01((d.Gearbox - 0.3) / 0.6)
	}
	if bellOff > 0.75 {
		d.Decoupled = 1
	}
	// Coolant circuit: torn hoses, a stopped pump.
	_, d.Hoses = v.beamDamage(eb.hoseBeams, 1)
	d.Cooling = d.Hoses
	if d.BeltOff {
		d.Cooling = math.Max(d.Cooling, 0.8)
	}
	d.Deform = v.engineDeform()

	total := 1 - (1-d.Block)*(1-0.45*d.Mounts)*(1-0.55*d.Shift)*(1-0.75*d.Compression)*(1-0.35*d.Intake)*
		(1-0.15*d.Exhaust)*(1-0.2*d.Drive)
	return d, total
}

// gasketDamage: the head gasket seals while the head sits on it. It blows
// when the head is lifted or shoved across the deck (head bolts stretched:
// a few millimetres are enough) or crushed down hard onto it; torn head
// bolts blow it outright.
func (v *Vehicle) gasketDamage() float64 {
	b := v.Body
	lift, crush := 0.0, 0.0
	n, broken := 0, 0
	for _, id := range v.build.Eng.gasketBeams {
		if v.preBroken[id] {
			continue
		}
		bm := &b.Beams[id]
		n++
		if bm.Broken {
			broken++
			continue
		}
		lift = math.Max(lift, bm.Rest-bm.Rest0)
		crush = math.Max(crush, bm.Rest0-bm.Rest)
	}
	if n == 0 {
		return 0
	}
	return Clamp01(math.Max(0, lift-0.0005)/0.005 + math.Max(0, crush-0.003)/0.02 + 1.5*float64(broken)/float64(n))
}

// engineDeform measures how far the engine's castings (block, heads,
// gearbox) are bent out of their shape: the largest change of distance
// between two nodes of one casting, broken beams counting as fully
// cracked. 0 for an engine that has only moved on its mounts.
func (v *Vehicle) engineDeform() float64 {
	eb := v.build.Eng
	b := v.Body
	worst := 0.0
	for _, ids := range [][]int32{eb.blockBeams, eb.headBeams, eb.gearboxBeams} {
		for _, id := range ids {
			bm := &b.Beams[id]
			if v.preBroken[id] {
				continue
			}
			if bm.Broken {
				worst = math.Max(worst, 0.1*bm.Rest0)
				continue
			}
			worst = math.Max(worst, math.Abs(bm.Rest-bm.Rest0))
		}
	}
	return worst
}

// ------------------------------------------------------------ engine state --

// motorState is what the engine remembers between steps: internal damage
// from blows to the block, its oil, and wear from running without oil.
type motorState struct {
	init  bool
	stops []int32 // the block's contact stops (impact load on the block)
	shock float64 // internal damage from impacts (bent rods, cracked castings) 0..1
	oil   float64 // oil level, 1 full .. 0 empty
	wear  float64 // damage from running short of oil 0..1
	last  float64 // vehicle time of the last engineDamage call
	stall float64 // seconds the engine has been stalled with the ignition on
	peak  float64 // largest load on the engine so far (N)
}

// engineStep measures the load on the engine block every substep: when the
// crushed nose or the firewall presses on it harder than its castings can
// take, the engine is damaged inside in proportion to the overload and its
// duration.
func (v *Vehicle) engineStep(dt float64) {
	m := &v.motor
	b := v.Body
	if !m.init {
		m.init, m.oil = true, 1
		for i := range b.Beams {
			if bm := &b.Beams[i]; bm.Gap > 0 && engineComponent(Part(bm.Part)) {
				m.stops = append(m.stops, int32(i))
			}
		}
	}
	// A damaged engine that stalls (misfiring, under load) is cranked again
	// when the driver asks for throttle, as a driver would turn the key. A
	// seized engine (no health left) stays dead.
	spec := &v.Def.Powertrain.Engine
	if !v.engineOff() && !spec.Electric && v.PT.Engine.Health > 0 && v.PT.Engine.RPM() < 0.3*spec.IdleRPM {
		m.stall += dt
		if m.stall > 1.5 && v.Input.Throttle > 0.05 {
			v.PT.Engine.Omega = math.Max(v.PT.Engine.Omega, spec.IdleRPM*1.1*pt.RPMToRad)
			m.stall = 0
		}
	} else {
		m.stall = 0
	}
}

// engineShock measures the load on the engine every substep, after the
// collisions: the crushed nose, the firewall or the fenders pressing on it
// through its contact stops, and blows straight onto it (a pole, another
// car, the ground). Beyond what its castings can take, the engine is
// damaged inside (bent rods, cracked webs) in proportion to the overload
// and its duration.
func (v *Vehicle) engineShock(dt float64) {
	m := &v.motor
	eb := v.build.Eng
	if !m.init || eb == nil {
		return
	}
	b := v.Body
	f := 0.0
	for _, id := range m.stops {
		if bm := &b.Beams[id]; !bm.Broken && bm.LastForce < 0 {
			f -= bm.LastForce
		}
	}
	for _, n := range eb.impact {
		if nd := &b.Nodes[n]; !nd.Disabled {
			f += nd.Impulse/dt + nd.ContactF
		}
	}
	m.peak = math.Max(m.peak, f)
	thr := shockLoad * v.Def.Strength
	if f > thr {
		m.shock = math.Min(1, m.shock+(f-thr)/thr*dt*3)
	}
}

// shockLoad is the load (N, at Strength 1) the engine takes without
// internal damage.
const shockLoad = 1.2e5

// engineDamage is the engine's mechanical damage (0..1) for the damage
// model: its components (engineCondition), internal damage from blows,
// and wear from oil starvation. A cracked block or a holed or torn-off oil
// pan leaks the oil; run low on oil, the engine wears quickly and finally
// seizes. The component states are kept in Damage.EngineParts.
func (v *Vehicle) engineDamage() float64 {
	m := &v.motor
	if !m.init {
		m.init, m.oil = true, 1
	}
	dt := math.Max(0, v.time-m.last)
	m.last = v.time
	d, total := v.engineCondition()
	leak := math.Max(0, d.Block-0.15) + math.Max(0, m.shock-0.25) + 1.2*math.Max(0, d.OilPan-0.15) + 4*d.PanTorn
	if leak > 0 {
		m.oil = math.Max(0, m.oil-leak*0.1*dt) // a badly cracked block runs dry in about half a minute, a torn-off pan in seconds
	}
	if m.oil < 0.2 && v.EngineRunning() {
		load := 0.3 + 0.7*v.PT.Engine.RPM()/v.Def.Powertrain.Engine.RedlineRPM
		m.wear = math.Min(1, m.wear+(0.2-m.oil)*0.25*load*dt)
	}
	d.Internal, d.Wear = m.shock, m.wear
	v.Damage.EngineParts = d
	return Clamp01(1 - (1-total)*(1-m.shock)*(1-m.wear))
}

// HasEngineParts reports whether the vehicle has a physical engine
// (combustion, not removed by its configuration).
func (v *Vehicle) HasEngineParts() bool { return v.build.Eng != nil && !v.removedPart[PartEngine] }

// OilLevel is the engine oil level (1 full .. 0 empty).
func (v *Vehicle) OilLevel() float64 {
	if !v.motor.init {
		return 1
	}
	return v.motor.oil
}
