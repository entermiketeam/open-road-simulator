package vehicle

import (
	"math"

	. "openroad/sim/mathx"
	"openroad/sim/softbody"
)

// Dump truck tipping body.
//
// The tipper is its own node/beam box (floor, side walls, front wall with
// a cab protector) sitting on the chassis. It is joined to the chassis by
//   - a rear hinge: the two rear floor nodes are pinned to the frame by
//     stiff (but breakable) beams, so the body can only rotate about the
//     line through them;
//   - a hydraulic ram: one beam from a mount on the frame behind the cab to
//     the top of the front wall. Tipping changes the ram's rest length, so
//     the body is pushed up and round the hinge by ordinary beam forces,
//     against its own weight and its load;
//   - rest pads: contact stops under the front of the body that carry it
//     on the frame when lowered (they only push, so they let it rise).
// The tailgate hangs from its top edge; its bottom latch lets go once the
// body starts to rise and catches again when it comes back down.
//
// Everything is ordinary soft body: the body dents, the hinge can tear out,
// the load (separate rock bodies, see world) slides out under gravity and
// friction when the body is raised.
//
// The controls are two physical buttons on the outside of the chassis
// (green: raise, red: lower), operated by a player standing next to them.

// TipperSpec configures a tipping body.
type TipperSpec struct {
	Height    float64 // side wall height (m)
	Mass      float64 // empty body (kg)
	MaxAngle  float64 // fully raised (rad)
	RaiseTime float64 // s, fully down to fully up
	LowerTime float64
	Load      float64 // kg of rock loaded when the truck is spawned
	LoadRocks int     // in that many pieces
}

// tipBuild is the generated tipper structure.
type tipBuild struct {
	bed           []int32 // body nodes
	hinge         [2]int32
	ram           int32 // beam index
	ramMin        float64
	ramMax        float64
	front         int32 // ram top node (front wall)
	latch         []int32
	gate          []int32 // tailgate nodes
	buttons       [2]Vec3 // rest positions: raise, lower
	buttonAnchor  [3]int32
	x0, x1, zb, h float64
	hw            float64
	Struts        [][2]int32 // node pairs drawn as the hydraulic ram
}

// tipperState is the runtime state of the tipper.
type tipperState struct {
	pos     float64 // 0 down .. 1 fully raised (ram extension)
	cmd     int     // +1 raising, -1 lowering, 0 holding
	pressed [2]float64
}

func (bb *BodyBuild) buildTipper(def *Def) {
	ts := def.Tipper
	sh := bb.shape
	b := bb.Body
	k := def.Strength
	tb := &tipBuild{}
	bb.Tip = tb
	x0 := bb.xr + 0.05
	x1 := sh.CabinRear - 0.12
	zb := sh.DeckZ + 0.2 // on a subframe above the rails
	h := ts.Height
	hw := sh.HalfWidth - 0.02
	tb.x0, tb.x1, tb.zb, tb.h, tb.hw = x0, x1, zb, h, hw
	n := int(math.Max(3, math.Ceil((x1-x0)/1.0))) + 1
	m := ts.Mass / float64(4*n+1)
	spec := softbody.BeamSpec{K: 8e6 * def.Stiffness, C: 6000, Deform: 90e3 * k, Hardening: 1.5, BreakStrain: 0.5}
	type ring struct {
		x              float64
		fl, fr, tl, tr int32
	}
	rs := make([]ring, n)
	for i := range rs {
		x := x0 + (x1-x0)*float64(i)/float64(n-1)
		r := &rs[i]
		r.x = x
		r.fl = bb.addPartNode(V(x, hw, zb), m, 0.06, PartTipper)
		r.fr = bb.addPartNode(V(x, -hw, zb), m, 0.06, PartTipper)
		r.tl = bb.addPartNode(V(x, hw, zb+h), m, 0.05, PartTipper)
		r.tr = bb.addPartNode(V(x, -hw, zb+h), m, 0.05, PartTipper)
		tb.bed = append(tb.bed, r.fl, r.fr, r.tl, r.tr)
	}
	beam := func(a, c int32) { b.AddBeam(a, c, spec, int(PartTipper)) }
	for i, r := range rs {
		beam(r.fl, r.fr)
		beam(r.fl, r.tl)
		beam(r.fr, r.tr)
		beam(r.fl, r.tr)
		beam(r.fr, r.tl)
		if i == n-1 { // front wall is closed across the top
			beam(r.tl, r.tr)
		}
		if i+1 < n {
			c := rs[i+1]
			for _, p := range [][2]int32{{r.fl, c.fl}, {r.fr, c.fr}, {r.tl, c.tl}, {r.tr, c.tr},
				{r.fl, c.fr}, {r.fr, c.fl}, // floor
				{r.fl, c.tl}, {r.tl, c.fl}, {r.fr, c.tr}, {r.tr, c.fr}} { // walls
				beam(p[0], p[1])
			}
		}
	}
	// Ram top on the front wall.
	f := rs[n-1]
	tb.front = bb.addPartNode(V(x1, 0, zb+h*0.8), m, 0.05, PartTipper)
	tb.bed = append(tb.bed, tb.front)
	for _, c := range []int32{f.fl, f.fr, f.tl, f.tr, rs[n-2].tl, rs[n-2].tr} {
		beam(tb.front, c)
	}

	// Skin: floor, walls (painted outside, bare steel inside), front wall.
	// The faces towards the load collide; their backs are drawn only
	// (see softbody.Tri.Ghost).
	quad := func(a, c, d, e int32, mat uint8, ref Vec3, ghost bool) {
		for _, t := range [][3]int32{{a, c, d}, {a, d, e}} {
			b.AddTri(t[0], t[1], t[2], int(PartTipper), mat)
			orientLast(b, ref)
			b.Tris[len(b.Tris)-1].Ghost = ghost
		}
	}
	mid := V((x0+x1)/2, 0, zb+h/2)
	for i := 0; i+1 < n; i++ {
		a, c := rs[i], rs[i+1]
		quad(a.fl, c.fl, c.fr, a.fr, MatTrim, V(mid.X, 0, zb-1), false)     // floor, seen from above
		quad(a.fl, c.fl, c.fr, a.fr, MatUnderbody, V(mid.X, 0, zb+1), true) // underside
		quad(a.fl, c.fl, c.tl, a.tl, MatPaint, V(mid.X, -3, mid.Z), true)   // left wall outside
		quad(a.fl, c.fl, c.tl, a.tl, MatTrim, V(mid.X, 3, mid.Z), false)    // inside
		quad(a.fr, c.fr, c.tr, a.tr, MatPaint, V(mid.X, 3, mid.Z), true)
		quad(a.fr, c.fr, c.tr, a.tr, MatTrim, V(mid.X, -3, mid.Z), false)
	}
	quad(f.fl, f.fr, f.tr, f.tl, MatPaint, V(x1-3, 0, mid.Z), true)
	quad(f.fl, f.fr, f.tr, f.tl, MatTrim, V(x1+3, 0, mid.Z), false)

	// The chassis faces under the body are covered by it: drawn, but no
	// collision (contact is one-sided, and the deck and underbody faces
	// facing down would pull the load in the body down through it).
	for i := range b.Tris {
		t := &b.Tris[i]
		if Part(t.Part) == PartTipper {
			continue
		}
		pa, pb, pc := b.Nodes[t.A].Rest, b.Nodes[t.B].Rest, b.Nodes[t.C].Rest
		cx := (pa.X + pb.X + pc.X) / 3
		cz := math.Max(pa.Z, math.Max(pb.Z, pc.Z))
		if cx > x0-0.1 && cx < x1+0.1 && cz < zb+0.01 && pb.Sub(pa).Cross(pc.Sub(pa)).Z < 0 {
			t.Ghost = true
		}
	}

	// The hinge brackets reinforce the rear frame (no soft crumple zone
	// behind the axle on a tipper chassis), and the body's subframe
	// stiffens the rails under it.
	for i := range b.Beams {
		bm := &b.Beams[i]
		switch {
		case Part(bm.Part) == PartChassisRear && bm.Deform > 0:
			bm.K, bm.Deform, bm.Hardening = 6*bb.st.Frame.K, 2*bb.st.Frame.Deform, bb.st.Frame.Hardening
		case Part(bm.Part) == PartFrame && bm.Deform > 0 && b.Nodes[bm.A].Rest.X < x1+0.3 && b.Nodes[bm.B].Rest.X < x1+0.3:
			// The subframe under the body stiffens the rails several times over.
			bm.K *= 5
		}
	}

	// Rear hinge: the rear floor nodes pinned to the frame.
	hinge := softbody.BeamSpec{K: 3e7, C: 8000, BreakForce: 9e5 * k}
	// Each hinge node is braced to the rail below it on the two frame
	// stations ahead of the bumper (floor and top nodes) and across to the
	// other rail: a pin that holds in every direction.
	s1, s2 := &bb.sts[1], &bb.sts[2]
	for sd, hn := range []int32{rs[0].fl, rs[0].fr} {
		for _, t := range []int32{s1.F[sd], s1.T[sd], s2.F[sd], s2.T[sd], s1.T[1-sd]} {
			id := b.AddBeam(hn, t, hinge, int(PartTipper))
			bb.MountBeams[PartTipper] = append(bb.MountBeams[PartTipper], id)
		}
	}
	tb.hinge = [2]int32{rs[0].fl, rs[0].fr}

	// Ram base on the frame behind the cab, below the front wall.
	baseP := V(x1+0.1, 0, sh.FloorZ+0.05)
	base := bb.addPartNode(baseP, 80, 0.05, PartFrame)
	b.Nodes[base].Collide = false
	for _, t := range bb.stationNodes(x1-0.6, x1+0.7, false) {
		if bb.attached[t] {
			continue
		}
		b.AddBeam(base, t, softbody.BeamSpec{K: 6e6, C: 3000}, int(PartFrame))
	}
	front := b.Nodes[tb.front].Rest
	tb.ramMin = front.Dist(baseP)
	// Fully raised: the ram top rotated about the hinge axis by MaxAngle.
	hz := zb
	rel := V(front.X-x0, 0, front.Z-hz)
	ca, sa := math.Cos(ts.MaxAngle), math.Sin(ts.MaxAngle)
	up := V(x0+rel.X*ca-rel.Z*sa, 0, hz+rel.X*sa+rel.Z*ca)
	tb.ramMax = up.Dist(baseP)
	tb.ram = b.AddBeam(base, tb.front, softbody.BeamSpec{K: 6e6, C: 2.5e4}, int(PartTipper))
	tb.Struts = append(tb.Struts, [2]int32{base, tb.front})

	// Rest pads: contact stops from the floor down onto the frame rails.
	for _, r := range []ring{rs[n-1], rs[n/2]} {
		for _, fn := range []int32{r.fl, r.fr} {
			p := b.Nodes[fn].Rest
			for _, t := range bb.nearest(p, 1, frame0(bb, p.X, 0.6)) {
				l := p.Dist(b.Nodes[t].Rest)
				b.AddBeam(fn, t, softbody.BeamSpec{K: 6e6, C: 4000, Gap: 0.001 / l}, int(PartTipper))
			}
		}
	}

	// Tailgate, hung from its top edge; the bottom latch is released by
	// the tipper (see tipperStep).
	gx := x0 - 0.04
	c := [4]Vec3{V(gx, hw, zb+0.02), V(gx, -hw, zb+0.02), V(gx, -hw, zb+h-0.02), V(gx, hw, zb+h-0.02)}
	nt, nbm := len(b.Tris), len(b.Beams)
	pr := bb.panel(PartTrunk, c, 2, 1, V(1, 0, 0), 0.05, 140, MatPaint, MatTrim)
	tb.gate = pr.all
	for i := nbm; i < len(b.Beams); i++ { // a braced steel gate, not a sheet-metal door skin
		b.Beams[i].K, b.Beams[i].C = 2e6, 1600
	}
	for i := nt; i < len(b.Tris); i++ { // only the face towards the load collides
		b.Tris[i].Ghost = b.Tris[i].Material == MatPaint
	}
	top := []int32{rs[0].tl, rs[0].tr, rs[1].tl, rs[1].tr}
	// Heavy hinges along the top edge (a 140 kg steel gate: the generic
	// part mounts would let it sag).
	gateHinge := softbody.BeamSpec{K: 2e6, C: 1500, BreakForce: 60e3 * k, BreakStrain: 0.06}
	for _, gn := range pr.edge(-1, 1) {
		for _, t := range bb.spanning(b.Nodes[gn].Rest, 3, top) {
			id := b.AddBeam(gn, t, gateHinge, int(PartTrunk))
			bb.MountBeams[PartTrunk] = append(bb.MountBeams[PartTrunk], id)
		}
	}
	for _, gn := range pr.edge(-1, 0) {
		for _, t := range bb.spanning(b.Nodes[gn].Rest, 2, []int32{rs[0].fl, rs[0].fr, rs[1].fl, rs[1].fr}) {
			id := b.AddBeam(gn, t, softbody.BeamSpec{K: 1.5e6, C: 1200, BreakForce: 25e3 * k, BreakStrain: 0.06}, int(PartTrunk))
			tb.latch = append(tb.latch, id)
		}
	}
	bb.newGroup(PartTipper, tb.bed)
	bb.groups[len(bb.groups)-1].mounts = bb.MountBeams[PartTipper]

	// Decor: wall ribs, top rails, cab protector, ram, tailgate bar.
	for i := 0; i+1 < n; i++ {
		a, c := rs[i], rs[i+1]
		for sd, ys := range []float64{1, -1} {
			kr := bb.kit(bb.anchor([2]int32{a.fl, a.fr}[sd], [2]int32{c.fl, c.fr}[sd], [2]int32{a.tl, a.tr}[sd]))
			kr.box(V((a.x+c.x)/2, ys*(hw+0.03), zb+h-0.04), V((c.x-a.x)/2+0.01, 0.03, 0.05), QuatIdent, scaleCol(def.Color, 0.8), "")
			kr.box(V(c.x, ys*(hw+0.025), zb+h/2), V(0.04, 0.025, h/2), QuatIdent, scaleCol(def.Color, 0.85), "")
		}
	}
	kf := bb.kit(bb.anchor(f.fl, f.fr, f.tl))
	kf.box(V(x1+0.45, 0, zb+h+0.03), V(0.5, hw-0.05, 0.02), QuatIdent, scaleCol(def.Color, 0.9), "") // cab protector
	for _, y := range []float64{-0.6, 0, 0.6} {
		kf.box(V(x1+0.45, y, zb+h+0.06), V(0.5, 0.03, 0.03), QuatIdent, scaleCol(def.Color, 0.7), "")
	}
	kf.box(V(x1+0.02, 0, zb+h*0.8), V(0.05, 0.12, 0.08), QuatIdent, colBlack, "") // ram top bracket

	// The control panel with the two buttons, on the left chassis rail
	// just ahead of the rear wheels, at hand height.
	bx := math.Max(x1-0.2, -sh.Wheelbase/2+bb.archHalf+0.35)
	bz := sh.FloorZ + 0.12
	by := sh.HalfWidth + 0.06
	a := bb.stationAnchor(bx, false)
	ka := bb.kit(a)
	ka.box(V(bx, by-0.04, bz), V(0.2, 0.05, 0.13), QuatIdent, V3c(0.85, 0.7, 0.05), "")     // yellow box
	ka.box(V(bx, by+0.012, bz), V(0.18, 0.004, 0.11), QuatIdent, V3c(0.05, 0.05, 0.05), "") // black face
	tb.buttons = [2]Vec3{V(bx+0.08, by+0.035, bz), V(bx-0.08, by+0.035, bz)}
	for i, col := range [][3]float32{{0.05, 1.2, 0.1}, {1.3, 0.05, 0.03}} {
		tag := []string{"btn_raise", "btn_lower"}[i]
		p := tb.buttons[i]
		ka.cyl(p.Add(V(0, -0.015, 0)), V(0, 1, 0), 0.06, 0.012, V3c(0.75, 0.75, 0.75), "") // bezel
		ka.cyl(p, V(0, 1, 0), 0.045, 0.02, col, "emit").animate(tag, p, V(0, -1, 0))
		// Arrow above the button: up for raise, down for lower.
		s := 1.0 - 2*float64(i)
		ka.box(p.Add(V(0, 0.02, 0.085)), V(0.008, 0.004, 0.022), QuatIdent, V3c(0.9, 0.9, 0.9), "")
		for _, dx := range []float64{-1, 1} {
			ka.box(p.Add(V(dx*0.012, 0.02, 0.085+s*0.012)), V(0.006, 0.004, 0.016), QuatFromAxisAngle(V(0, 1, 0), dx*s*0.8), V3c(0.9, 0.9, 0.9), "")
		}
	}
	tb.buttonAnchor = bb.Anchors[a]
}

// frame0 returns the chassis frame nodes within r of x: the rails and
// cross members, not the bumpers (they are bolted on and come off) or
// anything attached.
func frame0(bb *BodyBuild, x, r float64) []int32 {
	var out []int32
	for _, n := range bb.stationNodes(x-r, x+r, false) {
		p := Part(bb.Body.Nodes[n].Part)
		if p != PartTipper && p != PartRearBumper && p != PartFrontBumper && !bb.attached[n] {
			out = append(out, n)
		}
	}
	return out
}

// ---------------------------------------------------------------- runtime --

// HasTipper reports whether the vehicle has a tipping body.
func (v *Vehicle) HasTipper() bool { return v.build.Tip != nil && !v.removedPart[PartTipper] }

// TipperState returns the ram extension (0 down .. 1 up) and the current
// command (+1 raising, -1 lowering, 0 holding).
func (v *Vehicle) TipperState() (pos float64, cmd int) { return v.tip.pos, v.tip.cmd }

// TipperMoving reports whether the tipper is running (keeps the truck awake).
func (v *Vehicle) TipperMoving() bool { return v.HasTipper() && v.tip.cmd != 0 }

// TipperAngle is the current angle of the body floor relative to the
// chassis (rad), measured from the soft body.
func (v *Vehicle) TipperAngle() float64 {
	tb := v.build.Tip
	if tb == nil {
		return 0
	}
	b := v.Body
	h := b.Nodes[tb.hinge[0]].Pos.Add(b.Nodes[tb.hinge[1]].Pos).Scale(0.5)
	f := b.Nodes[tb.front].Pos.Sub(h)
	fl := v.Frame.Q.Conj().Rotate(f)
	r := b.Nodes[tb.front].Rest.Sub(V(tb.x0, 0, tb.zb))
	return math.Atan2(fl.Z, fl.X) - math.Atan2(r.Z, r.X)
}

// TipperButton is the world position of a control button (raise or lower).
func (v *Vehicle) TipperButton(raise bool) Vec3 {
	tb := v.build.Tip
	i := 1
	if raise {
		i = 0
	}
	return anchorXform(v.Body, tb.buttonAnchor, tb.buttons[i])
}

// OperateTipper starts raising (dir +1) or lowering (dir -1) the body. The
// hydraulic pump runs off the engine, so the engine must be running. It
// returns a message for the player.
func (v *Vehicle) OperateTipper(dir int) string {
	if !v.HasTipper() {
		return "This vehicle has no tipper"
	}
	if v.build.Tip != nil && v.Damage.Detached[PartTipper] {
		return "The tipping body has been torn off"
	}
	if v.engineOff() || v.PT.Engine.RPM() < 0.5*v.Def.Powertrain.Engine.IdleRPM {
		return "Start the engine first: the tipper pump runs off the engine"
	}
	v.tip.pressed[map[int]int{1: 0, -1: 1}[dir]] = 0.4
	switch {
	case dir > 0 && v.tip.pos >= 1:
		return "The body is fully raised"
	case dir < 0 && v.tip.pos <= 0:
		return "The body is already down"
	}
	v.tip.cmd = dir
	if dir > 0 {
		return "Raising the body"
	}
	return "Lowering the body"
}

// ButtonPressed reports for how much longer (s) each button shows pressed.
func (v *Vehicle) ButtonPressed() [2]float64 { return v.tip.pressed }

// tipperStep runs the hydraulics: moves the ram, releases and catches the
// tailgate latch.
func (v *Vehicle) tipperStep(dt float64) {
	tb := v.build.Tip
	if tb == nil {
		return
	}
	ts := v.Def.Tipper
	for i := range v.tip.pressed {
		v.tip.pressed[i] = math.Max(0, v.tip.pressed[i]-dt)
	}
	b := v.Body
	if v.tip.cmd != 0 && (v.engineOff() || v.Damage.Detached[PartTipper]) {
		v.tip.cmd = 0 // the pump stopped
	}
	switch v.tip.cmd {
	case 1:
		v.tip.pos = math.Min(1, v.tip.pos+dt/ts.RaiseTime)
		if v.tip.pos >= 1 {
			v.tip.cmd = 0
		}
	case -1:
		v.tip.pos = math.Max(0, v.tip.pos-dt/ts.LowerTime)
		if v.tip.pos <= 0 {
			v.tip.cmd = 0
		}
	}
	// Smooth start and stop of the ram (valve ramp).
	s := v.tip.pos * v.tip.pos * (3 - 2*v.tip.pos)
	ram := &b.Beams[tb.ram]
	ram.Rest = Lerp(tb.ramMin, tb.ramMax, s)
	// Tailgate latch: open as soon as the body lifts; catch again when
	// it is down and the gate has swung back into place.
	if v.tip.pos > 0.02 {
		for _, id := range tb.latch {
			b.Beams[id].Broken = true
		}
	} else if v.tip.cmd == 0 {
		for _, id := range tb.latch {
			bm := &b.Beams[id]
			if !bm.Broken || b.Nodes[bm.A].Disabled || b.Nodes[bm.B].Disabled {
				continue
			}
			if l := b.Nodes[bm.A].Pos.Dist(b.Nodes[bm.B].Pos); math.Abs(l-bm.Rest0) < 0.03 {
				bm.Broken, bm.Rest = false, bm.Rest0
			}
		}
	}
}

// anchorXform maps a rest-space point through the rigid transform taking
// an anchor's rest triangle onto its current one (as renderers do for
// decor).
func anchorXform(b *softbody.Body, a [3]int32, p Vec3) Vec3 {
	frame := func(pos func(int32) Vec3) (o, e1, e2, e3 Vec3) {
		o = pos(a[0])
		e1 = pos(a[1]).Sub(o).Norm()
		e3 = e1.Cross(pos(a[2]).Sub(o)).Norm()
		return o, e1, e3.Cross(e1), e3
	}
	ro, r1, r2, r3 := frame(func(i int32) Vec3 { return b.Nodes[i].Rest })
	co, c1, c2, c3 := frame(func(i int32) Vec3 { return b.Nodes[i].Pos })
	d := p.Sub(ro)
	return co.Add(c1.Scale(d.Dot(r1))).Add(c2.Scale(d.Dot(r2))).Add(c3.Scale(d.Dot(r3)))
}

// TipperLoadSpots returns where the rock load sits in the body (world
// positions of the rock centres) and the rocks' half size, for count
// rocks of mass kg each.
func (v *Vehicle) TipperLoadSpots(count int, kg float64) ([]Vec3, float64) {
	tb := v.build.Tip
	if tb == nil || count <= 0 {
		return nil, 0
	}
	half := 0.5 * math.Cbrt(kg/1600) // broken rock, ~1600 kg/m³ with voids
	rows := 2
	cols := (count + rows - 1) / rows
	var out []Vec3
	for i := 0; i < count; i++ {
		c, r := i/rows, i%rows
		x := tb.x0 + 0.15 + half + (tb.x1-tb.x0-0.3-2*half)*(float64(c)+0.5)/float64(cols)
		y := (float64(r) - 0.5) * (tb.hw - half - 0.05)
		out = append(out, v.Frame.ToWorld(V(x, y, tb.zb+half+0.05)))
	}
	return out, half
}

// Struts are node pairs renderers draw as hydraulic rams.
func (v *Vehicle) Struts() [][2]int32 {
	if v.build.Tip == nil {
		return nil
	}
	return v.build.Tip.Struts
}
