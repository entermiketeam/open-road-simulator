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
// vehicle's own engine:
//
//   - block: eight corner nodes around the two engine mass nodes, very
//     stiff cast iron (aluminium on light engines, heavier on diesels);
//   - cylinder head: one per bank (an inline engine has one, a V two),
//     bolted to the block deck by breakable beams that stand for the head
//     bolts and gasket. A head that is bent or lifted off its deck loses
//     compression; a blown gasket leaks coolant into the cylinders;
//   - oil pan: thin stamped steel under the block, the engine's lowest
//     part, held by its flange. Dented or torn off, it leaks oil;
//   - intake manifold: a light, weak casting on the head that a crushing
//     hood or nose bends and cracks (air leaks: misfire, less power);
//   - radiator: a crushable core on the nose (bodygen.go), stopped by the
//     block when the nose is driven back.
//
// Contact stops connect the components to what can hit them: the nose and
// the radiator to the block's front face, the block to the firewall, the
// hood to the heads and intake. Damage is never scripted: it is the
// plastic work and broken beams of each component, so it depends on how
// hard and from where the engine was hit.

// engineBuild lists the engine's components and their beams.
type engineBuild struct {
	style  string
	block  []int32   // the eight block corners
	heads  [][]int32 // per bank: four head nodes
	pan    []int32
	intake []int32
	// Beams of each component (indices into Body.Beams).
	blockBeams, headBeams, gasketBeams, panBeams, flangeBeams, intakeBeams []int32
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
	beam := func(a, c int32, s softbody.BeamSpec, p Part) int32 { return b.AddBeam(a, c, s, int(p)) }
	e0, e1 := bb.Engine[0], bb.Engine[1]
	// The components are built around the engine's mass nodes. Where the
	// decor is drawn elsewhere (a rear engine shown ahead of the axle) it
	// rides on them at that offset.
	pe := *e
	if mx := (b.Nodes[e0].Rest.X + b.Nodes[e1].Rest.X) / 2; math.Abs(pe.o.X-mx) > 0.3 {
		pe.o.X = mx
	}
	add := func(local Vec3, m, r float64, p Part) int32 { return b.AddNode(pe.at(local), m, r, int(p)) }

	// Masses: half the engine stays on the two mass nodes (on the mounts),
	// the rest is spread over the components.
	mc, mhTotal, mp, mi := em*0.04, em*0.12, em*0.01, em*0.01
	for _, n := range []int32{e0, e1} {
		b.SetMass(n, b.Nodes[n].Mass-em*0.25)
	}

	// Block.
	for i := 0; i < 8; i++ {
		z := z0
		if i>>2&1 == 1 {
			z = z1
		}
		eb.block = append(eb.block, add(V(float64(i&1*2-1)*l/2, float64(i>>1&1*2-1)*bw, z), mc, 0.06, PartEngine))
	}
	block := softbody.BeamSpec{K: math.Min(6e6, mc*2.5e5), C: mc * 60, Deform: 60e3 * k * matBlock, Hardening: 1.2, BreakStrain: 0.25}
	for i := 0; i < 8; i++ {
		for j := i + 1; j < 8; j++ {
			eb.blockBeams = append(eb.blockBeams, beam(eb.block[i], eb.block[j], block, PartEngine))
		}
		eb.blockBeams = append(eb.blockBeams, beam(eb.block[i], e0, block, PartEngine), beam(eb.block[i], e1, block, PartEngine))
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
	deck := []int32{eb.block[4], eb.block[5], eb.block[6], eb.block[7]}
	bottom := []int32{eb.block[0], eb.block[1], eb.block[2], eb.block[3]}

	// Cylinder heads, bolted to the deck.
	var heads [][4]Vec3
	if vee {
		for _, s := range []float64{1, -1} { // each bank leans outward
			heads = append(heads, [4]Vec3{V(l*0.47, s*0.08, 0.66*h), V(-l*0.47, s*0.08, 0.66*h),
				V(l*0.47, s*0.28, 0.72*h), V(-l*0.47, s*0.28, 0.72*h)})
		}
	} else {
		heads = append(heads, [4]Vec3{V(l*0.48, 0.15, 0.78*h), V(-l*0.48, 0.15, 0.78*h),
			V(l*0.48, -0.15, 0.78*h), V(-l*0.48, -0.15, 0.78*h)})
	}
	mh := mhTotal / float64(4*len(heads))
	casting := softbody.BeamSpec{K: mh * 2e5, C: mh * 60, Deform: 40e3 * k * matHead, Hardening: 1.2, BreakStrain: 0.2}
	gasket := softbody.BeamSpec{K: mh * 2e5, C: mh * 60, Deform: 25e3 * k * matHead, Hardening: 0.5, BreakStrain: 0.1}
	for _, hp := range heads {
		var nodes []int32
		for _, p := range hp {
			nodes = append(nodes, add(p, mh, 0.05, PartCylinderHead))
		}
		for i := range nodes {
			for j := i + 1; j < len(nodes); j++ {
				eb.headBeams = append(eb.headBeams, beam(nodes[i], nodes[j], casting, PartCylinderHead))
			}
			for _, d := range deck {
				eb.gasketBeams = append(eb.gasketBeams, beam(nodes[i], d, gasket, PartCylinderHead))
			}
		}
		eb.heads = append(eb.heads, nodes)
	}

	// Oil pan under the block, held by its flange.
	pan := softbody.BeamSpec{K: mp * 1.5e5, C: mp * 40, Deform: 2.5e3 * k, Hardening: 2, BreakStrain: 0.35}
	flange := softbody.BeamSpec{K: mp * 1.5e5, C: mp * 40, Deform: 5e3 * k, Hardening: 1, BreakStrain: 0.15}
	for _, p := range [][2]float64{{1, 1}, {-1, 1}, {1, -1}, {-1, -1}} {
		eb.pan = append(eb.pan, add(V(p[0]*l*0.42, p[1]*pw, 0), mp, 0.03, PartOilPan))
	}
	for i, n := range eb.pan {
		for j := i + 1; j < len(eb.pan); j++ {
			eb.panBeams = append(eb.panBeams, beam(n, eb.pan[j], pan, PartOilPan))
		}
		for _, d := range bottom {
			eb.flangeBeams = append(eb.flangeBeams, beam(n, d, flange, PartOilPan))
		}
	}

	// Intake manifold: on the side of an inline head, in the valley of a V.
	in := [2]Vec3{V(l*0.4, 0.27, 0.68*h), V(-l*0.4, 0.27, 0.68*h)}
	if vee {
		in = [2]Vec3{V(l*0.4, 0, 0.8*h), V(-l*0.4, 0, 0.8*h)}
	}
	runner := softbody.BeamSpec{K: mi * 1.5e5, C: mi * 40, Deform: 4e3 * k, Hardening: 1.5, BreakStrain: 0.3}
	bolts := softbody.BeamSpec{K: mi * 1.5e5, C: mi * 40, Deform: 6e3 * k, Hardening: 0.5, BreakStrain: 0.15}
	var headAll []int32
	for _, hn := range eb.heads {
		headAll = append(headAll, hn...)
	}
	for _, p := range in {
		eb.intake = append(eb.intake, add(p, mi, 0.04, PartIntake))
	}
	eb.intakeBeams = append(eb.intakeBeams, beam(eb.intake[0], eb.intake[1], runner, PartIntake))
	for _, n := range eb.intake {
		for _, t := range append(bb.nearest(b.Nodes[n].Rest, 2, headAll), bb.nearest(b.Nodes[n].Rest, 1, deck)...) {
			eb.intakeBeams = append(eb.intakeBeams, beam(n, t, bolts, PartIntake))
		}
	}

	// Mounts tear when stretched far enough (they used to be unbreakable).
	isEng := func(i int32) bool { return Part(b.Nodes[i].Part) == PartEngine }
	for i := range b.Beams {
		bm := &b.Beams[i]
		if Part(bm.Part) == PartEngine && isEng(bm.A) != isEng(bm.B) && bm.Gap == 0 {
			bm.BreakStrain = 0.35
		}
	}

	// Decor follows the components it belongs to.
	e.kb = bb.kit(bb.anchor(eb.block[0], eb.block[3], eb.block[5]))
	e.kp = bb.kit(bb.anchor(eb.pan[0], eb.pan[1], eb.pan[2]))
	for i, hn := range eb.heads {
		e.kh[i] = bb.kit(bb.anchor(hn[0], hn[1], hn[2]))
	}
	if len(eb.heads) == 1 {
		e.kh[1] = e.kh[0]
	}
	e.ki = bb.kit(bb.anchor(eb.intake[0], eb.intake[1], bb.nearest(b.Nodes[eb.intake[0]].Rest, 1, headAll)[0]))

	if def.EngineX < sh.CabinFront { // cab-over: the engine hangs under the bed, away from the nose
		return
	}
	// Contact stops: the nose (stations ahead of the block) crumples onto
	// the block; the block is driven into the firewall.
	// stop engages once a and t have closed to clearance along X.
	stop := func(a, t int32, clearance float64, p Part) {
		pa, pt := b.Nodes[a].Rest, b.Nodes[t].Rest
		d := pa.Dist(pt)
		if d < 0.1 || math.Abs(pa.X-pt.X) <= clearance {
			return
		}
		b.AddBeam(a, t, softbody.BeamSpec{K: math.Min(8e5, b.Nodes[t].Mass*1.2e5), C: 400, Gap: xGap(pa, pt, clearance) / d}, int(p))
	}
	minX, maxX := math.Inf(1), math.Inf(-1)
	for _, n := range eb.block {
		minX, maxX = math.Min(minX, b.Nodes[n].Rest.X), math.Max(maxX, b.Nodes[n].Rest.X)
	}
	var front, rear []int32
	for _, n := range eb.block {
		if x := b.Nodes[n].Rest.X; x > maxX-0.02 {
			front = append(front, n)
		} else if x < minX+0.02 {
			rear = append(rear, n)
		}
	}
	for i := range bb.sts {
		st := &bb.sts[i]
		switch {
		case st.x > maxX+0.05 && st.x < maxX+0.7 && i < len(bb.sts)-1:
			for _, n := range []int32{st.F[0], st.F[1], st.T[0], st.T[1]} {
				for _, a := range front {
					stop(a, n, 0.04, PartEngine)
				}
			}
		case st.x < minX-0.02 && st.x > minX-0.5 && st.x >= sh.CabinFront-0.3:
			for _, n := range []int32{st.F[0], st.F[1], st.T[0], st.T[1]} {
				for _, a := range rear {
					stop(a, n, 0.03, PartEngine)
				}
			}
		}
	}
	// The top of the crushing nose (the upper radiator support) reaches
	// the front of the heads and the intake.
	headFront := maxX
	for _, n := range headAll {
		headFront = math.Max(headFront, b.Nodes[n].Rest.X)
	}
	var upper []int32
	for _, n := range append(append([]int32{}, headAll...), eb.intake...) {
		if b.Nodes[n].Rest.X > headFront-0.05 {
			upper = append(upper, n)
		}
	}
	for i := range bb.sts {
		st := &bb.sts[i]
		if st.x > headFront+0.05 && st.x < headFront+0.7 && i < len(bb.sts)-1 {
			for _, n := range st.T {
				for _, a := range upper {
					stop(a, n, 0.04, Part(b.Nodes[a].Part))
				}
			}
		}
	}
	// The radiator core is crushed between the nose and the block.
	for _, r := range append([]int32{bb.Radiator}, bb.RadCore...) {
		if r < 0 {
			continue
		}
		p := b.Nodes[r].Rest
		for _, f := range bb.nearest(p, 2, front) {
			if dx := p.X - b.Nodes[f].Rest.X; dx > 0.05 && dx < 0.8 {
				b.AddBeam(r, f, radStop(p, b.Nodes[f].Rest, 0.04), int(PartRadiator))
			}
		}
	}
	// The hood crumples down onto the heads and the intake.
	tops := map[int32]Part{}
	for _, n := range headAll {
		tops[n] = PartCylinderHead
	}
	for _, n := range eb.intake {
		tops[n] = PartIntake
	}
	for n, part := range tops {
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
			b.AddBeam(bi, n, stopSpec(b.Nodes[bi].Mass, q.Z-p.Z-0.03, q.Dist(p)), int(part))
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
	d.Gasket, _ = v.beamDamage(eb.gasketBeams, 4)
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
	total := 1 - (1-d.Block)*(1-0.45*d.Mounts)*(1-0.55*d.Shift)*(1-0.75*d.Compression)*(1-0.35*d.Intake)
	return d, total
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
			if bm := &b.Beams[i]; bm.Gap > 0 && Part(bm.Part) == PartEngine {
				m.stops = append(m.stops, int32(i))
			}
		}
	}
	f := 0.0
	for _, id := range m.stops {
		if bm := &b.Beams[id]; !bm.Broken && bm.LastForce < 0 {
			f -= bm.LastForce
		}
	}
	thr := 1.2e5 * v.Def.Strength
	if f > thr {
		m.shock = math.Min(1, m.shock+(f-thr)/thr*dt*3)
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
