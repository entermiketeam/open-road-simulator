package vehicle

import (
	"math"
	"sort"

	. "openroad/sim/mathx"
	"openroad/sim/softbody"
)

// Detachable parts.
//
// Every bolt-on part (doors, hood, trunk lid / tailgate / hatch, grille,
// lights, mirrors, plates, exhaust, extras) is its own small node/beam
// structure fastened to the body with breakable "mount" beams. Nothing
// decides in code that a part "falls off": when the mounts fail under load
// the part is no longer connected to the chassis, the vehicle's
// connectivity check finds the severed piece and moves it into an
// independent body (see Vehicle.splitCheck).

// Explicit integration at 2000 Hz is stable while, for every node, the sum
// of attached beam stiffness over the node mass stays below ~4e6 s⁻².
// Bolt-on parts have light nodes, so their beam stiffness is scaled with
// node mass (TestNodeStiffnessIsStable enforces the limit).

// mountSpec is a fastener: elastic until it snaps at force f.
func mountSpec(f, strength, nodeMass float64) softbody.BeamSpec {
	return softbody.BeamSpec{K: math.Min(2.5e5, nodeMass*1.5e5), C: 400, BreakForce: f * strength, BreakStrain: 0.06}
}

// unitSpec is the rigid frame of a small part (light, mirror, grille...).
func unitSpec(nodeMass float64) softbody.BeamSpec {
	return softbody.BeamSpec{K: math.Min(1.5e5, nodeMass*2e5), C: 250}
}

func (bb *BodyBuild) addPartNode(p Vec3, mass, radius float64, part Part) int32 {
	id := bb.Body.AddNode(p, mass, radius, int(part))
	bb.attached[id] = true
	return id
}

// newGroup registers a bolted assembly made of nodes.
func (bb *BodyBuild) newGroup(part Part, nodes []int32) {
	if bb.nodeGroup == nil {
		bb.nodeGroup = map[int32]int{}
	}
	bb.groups = append(bb.groups, partGroup{part: part, label: part.String(), nodes: nodes})
	for _, n := range nodes {
		bb.nodeGroup[n] = len(bb.groups) - 1
	}
}

// nearest returns up to k candidate nodes closest to p. With cand == nil
// the candidates are all structural (non-attachment, non-engine) nodes.
func (bb *BodyBuild) nearest(p Vec3, k int, cand []int32) []int32 {
	type d struct {
		i int32
		d float64
	}
	var ds []d
	consider := func(i int32) {
		ds = append(ds, d{i, bb.Body.Nodes[i].Rest.Dist(p)})
	}
	if cand == nil {
		for i := range bb.Body.Nodes {
			pt := Part(bb.Body.Nodes[i].Part)
			if !bb.attached[int32(i)] && pt != PartEngine && pt != PartRadiator {
				consider(int32(i))
			}
		}
	} else {
		for _, i := range cand {
			consider(i)
		}
	}
	sort.Slice(ds, func(a, b int) bool { return ds[a].d < ds[b].d })
	var out []int32
	for i := 0; i < k && i < len(ds); i++ {
		out = append(out, ds[i].i)
	}
	return out
}

// spanning picks k mount targets for a node whose directions span 3D:
// the nearest, then the nearest at a clearly different angle, then the
// nearest out of that plane. Beams that all lie in one plane would leave
// the part free to slide perpendicular to it.
func (bb *BodyBuild) spanning(p Vec3, k int, cand []int32) []int32 {
	// Very short beams flip direction as soon as their nodes pass each
	// other, so mount targets must be at least minMount away.
	const minMount = 0.08
	var all []int32
	for _, c := range bb.nearest(p, 60, cand) {
		if bb.Body.Nodes[c].Rest.Dist(p) >= minMount {
			all = append(all, c)
		}
	}
	var picked []int32
	var dirs []Vec3
	used := map[int32]bool{}
	for _, c := range all {
		d := bb.Body.Nodes[c].Rest.Sub(p).Norm()
		ok := true
		switch len(dirs) {
		case 0:
		case 1:
			ok = math.Abs(d.Dot(dirs[0])) < 0.85
		case 2:
			ok = math.Abs(d.Dot(dirs[0].Cross(dirs[1]).Norm())) > 0.3
		default:
			for _, e := range dirs {
				if math.Abs(d.Dot(e)) > 0.95 {
					ok = false
				}
			}
		}
		if ok {
			picked = append(picked, c)
			dirs = append(dirs, d)
			used[c] = true
			if len(picked) == k {
				return picked
			}
		}
	}
	for _, c := range all { // fall back to plain nearest
		if len(picked) == k {
			break
		}
		if !used[c] {
			picked = append(picked, c)
		}
	}
	return picked
}

// mount fastens each node to three targets spanning all directions.
func (bb *BodyBuild) mount(part Part, nodes []int32, cand []int32, force float64, strength float64) {
	for _, n := range nodes {
		for _, t := range bb.spanning(bb.Body.Nodes[n].Rest, 3, cand) {
			if t == n {
				continue
			}
			id := bb.Body.AddBeam(n, t, mountSpec(force, strength, bb.Body.Nodes[n].Mass), int(part))
			bb.MountBeams[part] = append(bb.MountBeams[part], id)
			if g, ok := bb.nodeGroup[n]; ok {
				bb.groups[g].mounts = append(bb.groups[g].mounts, id)
			}
		}
	}
}

// panelResult describes a generated panel.
type panelResult struct {
	grid   [][2][]int32 // [u][layer][v]
	all    []int32
	anchor int
}

// edge returns the nodes (both layers) of the u=iu column or, if iu < 0,
// the v=iv row.
func (p *panelResult) edge(iu, iv int) []int32 {
	var out []int32
	if iu >= 0 {
		for l := 0; l < 2; l++ {
			out = append(out, p.grid[iu][l]...)
		}
		return out
	}
	for u := range p.grid {
		for l := 0; l < 2; l++ {
			out = append(out, p.grid[u][l][iv])
		}
	}
	return out
}

// panel builds a two-layer braced panel spanning the quad c0..c3 (u from
// c0 to c1, v from c0 to c3), offset inward for its thickness. The outer
// face is skinned with outMat, the inner face with inMat.
func (bb *BodyBuild) panel(part Part, c [4]Vec3, nu, nv int, inward Vec3, thick, mass float64, outMat, inMat uint8) *panelResult {
	b := bb.Body
	n := float64(2 * (nu + 1) * (nv + 1))
	pr := &panelResult{grid: make([][2][]int32, nu+1)}
	at := func(u, v float64) Vec3 {
		return c[0].Scale((1 - u) * (1 - v)).Add(c[1].Scale(u * (1 - v))).Add(c[2].Scale(u * v)).Add(c[3].Scale((1 - u) * v))
	}
	for iu := 0; iu <= nu; iu++ {
		for l := 0; l < 2; l++ {
			for iv := 0; iv <= nv; iv++ {
				p := at(float64(iu)/float64(nu), float64(iv)/float64(nv)).Add(inward.Scale(thick * float64(l)))
				id := bb.addPartNode(p, mass/n, 0.04, part)
				pr.grid[iu][l] = append(pr.grid[iu][l], id)
				pr.all = append(pr.all, id)
			}
		}
	}
	spec := bb.st.Panel
	spec.K = math.Min(spec.K, mass/n*1.8e5)
	beam := func(a, c int32) { b.AddBeam(a, c, spec, int(part)) }
	g := pr.grid
	for iu := 0; iu <= nu; iu++ {
		for iv := 0; iv <= nv; iv++ {
			beam(g[iu][0][iv], g[iu][1][iv]) // through thickness
			for l := 0; l < 2; l++ {
				if iu < nu {
					beam(g[iu][l][iv], g[iu+1][l][iv])
					beam(g[iu][l][iv], g[iu+1][1-l][iv])
				}
				if iv < nv {
					beam(g[iu][l][iv], g[iu][l][iv+1])
					beam(g[iu][l][iv], g[iu][1-l][iv+1])
				}
				if iu < nu && iv < nv {
					beam(g[iu][l][iv], g[iu+1][l][iv+1])
					beam(g[iu+1][l][iv], g[iu][l][iv+1])
				}
			}
		}
	}
	center := at(0.5, 0.5).Add(inward.Scale(thick / 2))
	for iu := 0; iu < nu; iu++ {
		for iv := 0; iv < nv; iv++ {
			for l, mat := range []uint8{outMat, inMat} {
				ref := center.Add(inward.Scale(1))
				if l == 1 {
					ref = center.Sub(inward.Scale(1))
				}
				q := [4]int32{g[iu][l][iv], g[iu+1][l][iv], g[iu+1][l][iv+1], g[iu][l][iv+1]}
				for _, t := range [][3]int32{{q[0], q[1], q[2]}, {q[0], q[2], q[3]}} {
					b.AddTri(t[0], t[1], t[2], int(part), mat)
					orientLast(b, ref)
				}
			}
		}
	}
	pr.anchor = bb.anchor(g[0][0][0], g[nu][0][0], g[0][0][nv])
	bb.newGroup(part, pr.all)
	return pr
}

// unit builds a small rigid part: a tetrahedron of four nodes at p,
// p+ax, p+ay, p+az (ax/ay/az span the part). Returns its anchor.
func (bb *BodyBuild) unit(part Part, p, ax, ay, az Vec3, mass float64) ([]int32, int) {
	ids := []int32{
		bb.addPartNode(p, mass/4, 0.04, part),
		bb.addPartNode(p.Add(ax), mass/4, 0.04, part),
		bb.addPartNode(p.Add(ay), mass/4, 0.04, part),
		bb.addPartNode(p.Add(az), mass/4, 0.04, part),
	}
	for i := 0; i < 4; i++ {
		for j := i + 1; j < 4; j++ {
			bb.Body.AddBeam(ids[i], ids[j], unitSpec(mass/4), int(part))
		}
	}
	bb.newGroup(part, ids)
	return ids, bb.anchor(ids[0], ids[1], ids[2])
}

// anchor registers a node triplet whose motion carries decor items.
func (bb *BodyBuild) anchor(a, b, c int32) int {
	k := [3]int32{a, b, c}
	if i, ok := bb.anchorRef[k]; ok {
		return i
	}
	bb.Anchors = append(bb.Anchors, k)
	bb.anchorRef[k] = len(bb.Anchors) - 1
	return len(bb.Anchors) - 1
}

// stationAnchor returns the anchor of the structural station nearest x.
func (bb *BodyBuild) stationAnchor(x float64, roof bool) int {
	best, bi := math.Inf(1), 1
	for i := 1; i < len(bb.sts)-1; i++ {
		s := &bb.sts[i]
		if roof && !s.hasRoof {
			continue
		}
		if d := math.Abs(s.x - x); d < best {
			best, bi = d, i
		}
	}
	s := &bb.sts[bi]
	if roof {
		return bb.anchor(s.R[0], s.R[1], s.T[0])
	}
	return bb.anchor(s.F[0], s.F[1], s.T[0])
}

// topAt interpolates the top (belt / hood / deck) height at x.
func (bb *BodyBuild) topAt(x float64) float64 {
	s := bb.sts
	for i := 0; i+1 < len(s); i++ {
		if x >= s[i].x && x <= s[i+1].x {
			t := (x - s[i].x) / (s[i+1].x - s[i].x)
			return Lerp(s[i].topZ, s[i+1].topZ, t)
		}
	}
	if x < s[0].x {
		return s[0].topZ
	}
	return s[len(s)-1].topZ
}

func (bb *BodyBuild) hwAt(x float64) float64 {
	s := bb.sts
	for i := 0; i+1 < len(s); i++ {
		if x >= s[i].x && x <= s[i+1].x {
			return Lerp(s[i].hw, s[i+1].hw, (x-s[i].x)/(s[i+1].x-s[i].x))
		}
	}
	return s[0].hw
}

// stationNodes returns all structural nodes of stations within [x0, x1].
func (bb *BodyBuild) stationNodes(x0, x1 float64, roof bool) []int32 {
	var out []int32
	for i := range bb.sts {
		s := &bb.sts[i]
		if s.x < x0 || s.x > x1 {
			continue
		}
		if roof {
			if s.hasRoof {
				out = append(out, s.R[0], s.R[1])
			}
			continue
		}
		out = append(out, s.F[0], s.F[1], s.M[0], s.M[1], s.T[0], s.T[1])
		if s.TC >= 0 {
			out = append(out, s.TC)
		}
	}
	return out
}

// addParts builds every detachable part of a vehicle.
func (bb *BodyBuild) addParts(def *Def) {
	sh := bb.shape
	k := def.Strength
	look := def.Look
	last := len(bb.sts) - 1
	nose, tail := &bb.sts[last], &bb.sts[0]

	// --- Doors (two layers, hinged at the front edge, latched at the rear).
	doorParts := [][2]Part{{PartDoorFL, PartDoorFR}, {PartDoorRL, PartDoorRR}}
	for di, dr := range bb.doors {
		for side := 0; side < 2; side++ {
			ys := 1.0 - 2*float64(side)
			y := ys * (sh.HalfWidth + 0.02 + sh.sideBulge())
			zb, zt := sh.FloorZ+0.05, sh.BeltZ-0.01
			c := [4]Vec3{V(dr[0], y, zb), V(dr[1], y, zb), V(dr[1], y, zt), V(dr[0], y, zt)}
			part := doorParts[di][side]
			mass, hold := 20.0, k
			switch look.Doors { // customized doors
			case "carbon":
				mass, hold = 11, k*0.7
			case "armored":
				mass, hold = 34, k*1.9
			}
			pr := bb.panel(part, c, 2, 1, V(0, -ys, 0), 0.05, mass, MatPaint, MatInterior)
			bb.mount(part, pr.edge(2, 0), nil, 6000, hold) // hinges
			bb.mount(part, pr.edge(0, 0), nil, 3000, hold) // latch
			bb.doorSkin(look, pr, dr, y, ys, zb, zt)
			bb.doorDecor(def, pr, dr, y, ys, zb, zt, di)
			bb.doorStops(part, pr, dr, side)
		}
	}

	trailer := def.Category == CategoryTrailer
	// --- Hood: hinged at the windshield, latched at the nose.
	if !trailer {
		x0 := sh.CabinFront + 0.03
		x1 := bb.sts[last-1].x - 0.03
		if sh.BoxNose { // flat box nose: the hood runs to the front face
			x1 = bb.xf - 0.06
		}
		w0, w1 := bb.hwAt(x0)*0.9, bb.hwAt(x1)*0.9
		z0, z1 := bb.topAt(x0)+0.05, bb.topAt(x1)+0.05
		c := [4]Vec3{V(x0, w0, z0), V(x1, w1, z1), V(x1, -w1, z1), V(x0, -w0, z0)}
		pr := bb.panel(PartHood, c, 2, 2, V(0, 0, -1), 0.04, 16, MatPaint, MatEngineBay)
		bb.mount(PartHood, pr.edge(0, 0), nil, 7000, k)
		n0 := len(bb.MountBeams[PartHood])
		bb.mount(PartHood, pr.edge(2, 0), nil, 3500, k)
		bb.HoodLatch = bb.MountBeams[PartHood][n0:]
		bb.HoodNodes = pr.all
		bb.hoodStops(pr)
		bb.hoodDecor(def, pr, x0, x1, z0, z1)
	}

	// --- Trunk lid, tailgate or hatch.
	var trunkNodes []int32
	switch {
	case def.Tipper != nil: // dump truck: the tipping body brings its own tailgate (tipper.go)
	case sh.OpenBed: // pickup tailgate, hinged at the bottom
		x := bb.xr - 0.035
		w := tail.hw * 0.92
		zl, zt := (tail.floorZ+tail.topZ)/2+0.02, tail.topZ-0.01
		c := [4]Vec3{V(x, w, zl), V(x, -w, zl), V(x, -w, zt), V(x, w, zt)}
		pr := bb.panel(PartTrunk, c, 2, 1, V(1, 0, 0), 0.05, 22, MatPaint, MatTrim)
		bb.mount(PartTrunk, pr.edge(-1, 0), nil, 7000, k)
		bb.mount(PartTrunk, pr.edge(-1, 1), nil, 3000, k)
		trunkNodes = pr.all
		bb.trunkDecor(def, pr, x, zl, zt)
	case sh.CabinRear <= bb.xr+1e-6: // SUV hatch / van rear doors
		x := bb.xr - 0.035
		w := tail.hw * 0.9
		zl, zt := (tail.floorZ+tail.topZ)/2+0.02, tail.topZ-0.02
		c := [4]Vec3{V(x, w, zl), V(x, -w, zl), V(x, -w, zt), V(x, w, zt)}
		pr := bb.panel(PartTrunk, c, 2, 1, V(1, 0, 0), 0.05, 24, MatPaint, MatInterior)
		bb.mount(PartTrunk, pr.edge(-1, 1), nil, 6000, k)
		bb.mount(PartTrunk, pr.edge(-1, 0), nil, 3500, k)
		trunkNodes = pr.all
		bb.trunkDecor(def, pr, x, zl, zt)
	default: // trunk lid hinged below the rear window
		x0 := sh.CabinRear - 0.03
		x1 := bb.sts[1].x + 0.03
		w0, w1 := bb.hwAt(x0)*0.9, bb.hwAt(x1)*0.9
		z0, z1 := bb.topAt(x0)+0.05, bb.topAt(x1)+0.05
		c := [4]Vec3{V(x0, w0, z0), V(x1, w1, z1), V(x1, -w1, z1), V(x0, -w0, z0)}
		pr := bb.panel(PartTrunk, c, 2, 2, V(0, 0, -1), 0.04, 12, MatPaint, MatInterior)
		bb.mount(PartTrunk, pr.edge(0, 0), nil, 6000, k)
		bb.mount(PartTrunk, pr.edge(2, 0), nil, 3000, k)
		trunkNodes = pr.all
		bb.trunkDecor(def, pr, x0, z0, z1)
	}

	// --- Grille, lights, mirrors, plates, exhaust.
	// Lights, grille and plates bolt to the radiator support / tail panel
	// behind the bumper (not to the bumper itself): when a crash drives the
	// bumper back, their fasteners are what fails.
	front := bb.stationNodes(bb.sts[last-2].x-0.01, bb.sts[last-1].x+0.01, false)
	rear := bb.stationNodes(bb.sts[1].x-0.01, bb.sts[2].x+0.01, false)
	gz := (nose.floorZ+nose.topZ)/2 + 0.5*(nose.topZ-(nose.floorZ+nose.topZ)/2)
	if !trailer {
		ids, a := bb.unit(PartGrille, V(bb.xf+0.01, 0, gz), V(0, 0.2, 0), V(0, 0, 0.1), V(-0.12, 0, 0), 3)
		bb.mount(PartGrille, ids, front, 2500, k)
		bb.grilleDecor(look, a, V(bb.xf+0.02, 0, gz), nose)
	}
	for side := 0; side < 2; side++ {
		ys := 1.0 - 2*float64(side)
		if trailer { // a trailer has only its rear lights
			ty := tail.hw * look.TaillightY
			tz := (tail.floorZ+tail.topZ)/2 + 0.6*(tail.topZ-(tail.floorZ+tail.topZ)/2)
			tp := V(bb.xr-0.04, ys*ty, tz)
			tids, ta := bb.unit([2]Part{PartTaillightL, PartTaillightR}[side], tp, V(0, -ys*0.1, 0), V(0, 0, 0.08), V(0.1, 0, 0), 1.5)
			bb.mount([2]Part{PartTaillightL, PartTaillightR}[side], tids, append(rear, trunkNodes...), 1800, k)
			bb.taillightDecor(look, ta, tp, ys)
			continue
		}
		hy := nose.hw * look.HeadlightY
		p := V(bb.xf-0.005, ys*hy, gz+look.HeadlightDZ)
		if isPopup(look) { // pop-up pods sit in the top of the nose
			p = bb.popupPod(look, ys)
		}
		ids, a := bb.unit([2]Part{PartHeadlightL, PartHeadlightR}[side], p, V(0, -ys*0.12, 0), V(0, 0, 0.08), V(-0.1, 0, 0), 2.5)
		bb.mount([2]Part{PartHeadlightL, PartHeadlightR}[side], ids, front, 2000, k)
		bb.headlightDecor(look, a, p, ys)

		ty := tail.hw * look.TaillightY
		tz := (tail.floorZ+tail.topZ)/2 + 0.6*(tail.topZ-(tail.floorZ+tail.topZ)/2)
		tp := V(bb.xr-0.04, ys*ty, tz)
		tids, ta := bb.unit([2]Part{PartTaillightL, PartTaillightR}[side], tp, V(0, -ys*0.1, 0), V(0, 0, 0.08), V(0.1, 0, 0), 1.5)
		bb.mount([2]Part{PartTaillightL, PartTaillightR}[side], tids, append(rear, trunkNodes...), 1800, k)
		bb.taillightDecor(look, ta, tp, ys)

		mp := V(sh.CabinFront-0.1, ys*(sh.HalfWidth+0.06), sh.BeltZ+0.04)
		mids, ma := bb.unit([2]Part{PartMirrorL, PartMirrorR}[side], mp, V(-0.06, 0, 0), V(0, 0, 0.06), V(0, -ys*0.06, 0), 1.2)
		bb.mount([2]Part{PartMirrorL, PartMirrorR}[side], mids, nil, 900, k)
		bb.mirrorDecor(look, ma, mp, ys, def.Color)
	}
	if !trailer {
		pz := nose.floorZ + 0.15
		ids, a := bb.unit(PartPlateFront, V(bb.xf+0.03, 0, pz), V(0, 0.12, 0), V(0, 0, 0.06), V(-0.06, 0, 0), 0.6)
		bb.mount(PartPlateFront, ids, front, 900, k)
		bb.plateDecor(a, V(bb.xf+0.035, 0, pz), 1)
	}
	{
		rz := tail.floorZ + 0.18
		rids, ra := bb.unit(PartPlateRear, V(bb.xr-0.03, 0, rz), V(0, 0.12, 0), V(0, 0, 0.06), V(0.06, 0, 0), 0.6)
		bb.mount(PartPlateRear, rids, rear, 900, k)
		bb.plateDecor(ra, V(bb.xr-0.035, 0, rz), -1)
	}
	if !def.Powertrain.Engine.Electric && !trailer { // electric vehicles have no exhaust
		ep := V(bb.xr+0.12, -tail.hw*0.55, sh.FloorZ-0.02)
		ids, a := bb.unit(PartExhaust, ep, V(0.3, 0, 0), V(0, 0.06, 0), V(0, 0, 0.06), 3)
		bb.mount(PartExhaust, ids, nil, 2000, k)
		bb.exhaustDecor(look, a, ep)
	}
	bb.extras(def, front, trunkNodes)
}
