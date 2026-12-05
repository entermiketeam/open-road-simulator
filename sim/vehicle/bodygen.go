package vehicle

import (
	"math"
	"sort"

	. "openroad/sim/mathx"
	"openroad/sim/softbody"
)

// BodyShape parametrises the procedural node/beam body. All X positions are
// in vehicle-local space: origin midway between the axles, X forward, Y
// left, Z up from the ground at design ride height.
type BodyShape struct {
	Wheelbase     float64
	FrontOverhang float64 // front axle to front bumper
	RearOverhang  float64 // rear axle to rear bumper
	HalfWidth     float64
	FloorZ        float64 // underbody / frame rail height
	NoseZ         float64 // top of the nose at the front bumper
	HoodZ         float64 // hood height at the windshield base
	BeltZ         float64 // beltline (window sill) in the cabin
	RoofZ         float64
	DeckZ         float64 // trunk deck / bed rail height at the rear window
	TailZ         float64 // top height at the rear bumper
	CabinFront    float64 // x of windshield base
	RoofFront     float64 // x of windshield top
	RoofRear      float64 // x of rear window top (= rear end for SUV/van)
	CabinRear     float64 // x of rear window base
	RoofInset     float64 // roof narrower than body (tumblehome)
	FourDoor      bool
	DoorSplit     float64 // x between front and rear doors
	OpenBed       bool    // pickup bed: no deck panel
	Spacing       float64 // max distance between stations
	// Heavy vehicles.
	CabFloorZ  float64 // cab floor height when raised above FloorZ (trucks); 0 = FloorZ
	HighBody   bool    // body sits above the wheels: no arch cut-outs, doors may span the arches
	CargoFront float64 // if non-zero: the roofed body behind this x is a closed cargo box (no glass)
	Trailer    bool    // no front cabin or engine bay: the front wall is a painted panel
	// Styling of the generated skin.
	BoxNose bool    // flat box-shaped hood and a square, upright front face
	Round   float64 // 0..1: rounder body (bulging sides, tapered ends, crowned hood and deck)
}

// sideBulge is how far the mid-height side nodes stand out from the body
// width (rounder bodies bulge more; doors sit outside it).
func (sh BodyShape) sideBulge() float64 { return 0.015 + 0.05*sh.Round }

// cabFloor is the height of the cabin floor.
func cabFloor(sh BodyShape) float64 {
	if sh.CabFloorZ > sh.FloorZ {
		return sh.CabFloorZ
	}
	return sh.FloorZ
}

// boxed reports whether the roofed body at x is a closed cargo box.
func (sh BodyShape) boxed(x float64) bool { return sh.CargoFront != 0 && x < sh.CargoFront }

// Structure holds the material specs used by the generator. Vehicles scale
// a common baseline by stiffness and strength factors.
type Structure struct {
	Frame, Crumple, Pillar, Panel, Bumper, BumperMount, EngineMount, Radiator softbody.BeamSpec
	Cross                                                                     softbody.BeamSpec // cabin cross members (side-impact structure)
}

// BaseStructure returns the baseline structure scaled by stiffness (K and
// damping) and strength (yield/break forces).
func BaseStructure(stiffness, strength float64) Structure {
	s := func(k, c, deform, hard, brk, brkStrain float64) softbody.BeamSpec {
		return softbody.BeamSpec{K: k * stiffness, C: c * math.Sqrt(stiffness), Deform: deform * strength,
			Hardening: hard, BreakForce: brk * strength, BreakStrain: brkStrain}
	}
	return Structure{
		Frame:       s(1.4e6, 4000, 45e3, 1.5, 0, 0.6),
		Cross:       s(1.0e6, 3000, 13e3, 2.0, 0, 0.5),
		Crumple:     s(1.0e6, 3500, 8e3, 1.6, 0, 0.5),
		Pillar:      s(1.0e6, 3000, 30e3, 1.5, 0, 0.5),
		Panel:       s(3.0e5, 900, 3e3, 2.0, 0, 0.4),
		Bumper:      s(5.0e5, 1500, 5e3, 1.5, 0, 0.5),
		BumperMount: s(5.0e5, 1500, 0, 0, 16e3, 0.08),
		EngineMount: s(7.0e5, 2500, 22e3, 1.5, 0, 0),
		Radiator:    s(1.5e5, 500, 4e3, 0.5, 0, 0.4),
	}
}

// station is a cross-section of the body.
type station struct {
	x                  float64
	floorZ, topZ, roof float64
	hw, roofHW         float64
	front, rear        bool // hood region / trunk region
	hasRoof, hasTC     bool
	F, M, T, R         [2]int32 // [left, right]
	TC                 int32
}

// BodyBuild is the generator output.
type BodyBuild struct {
	Body       *softbody.Body
	RefNodes   []int32            // structural nodes used for the body frame
	Clusters   map[[2]int][]int32 // (axle, side) -> mount nodes
	Engine     []int32
	Radiator   int32            // radiator centre node
	RadCore    []int32          // radiator core corners
	RadBeams   []int32          // the radiator's own beams (core and mounts)
	Eng        *engineBuild     // the engine's physical components (enginephys.go)
	Hitch      int32            // tow hitch node (trucks), -1 if none
	Coupling   int32            // drawbar coupling eye (trailers), -1 if none
	MountBeams map[Part][]int32 // breakable attachment beams per part
	PartCap    [NumParts]float64

	// Generator context used by the attachment and interior builders.
	sts       []station
	shape     BodyShape
	st        Structure
	xr, xf    float64
	archHalf  float64
	doors     [][2]float64 // x ranges of the doors (front first)
	attached  map[int32]bool
	Anchors   [][3]int32  // node triplets that carry decor items
	Lattices  []Lattice   // deformation cages of deformable decor (engine components)
	groups    []partGroup // bolted assemblies (for fastener shock loads)
	nodeGroup map[int32]int
	anchorRef map[[3]int32]int
	Decor     []Decor
	group     string           // component tag given to decor being added (see remove.go)
	paint     [3]float32       // body colour: decor in this colour is marked as painted
	HoodLatch []int32          // the hood's latch fasteners (front edge)
	HoodNodes []int32          // the hood panel
	DoorNodes map[Part][]int32 // door panels (jams)
	doorInfo  map[Part]doorGeom
	Tip       *tipBuild   // dump truck tipping body
	Liner     *linerBuild // wheel-arch liners
	Cabin     *cabinBuild // cabin skeleton and physical interior
}

// partGroup is one bolted assembly: its nodes and its fastener beams.
type partGroup struct {
	part   Part
	label  string
	nodes  []int32
	mounts []int32
}

// doorRanges returns the x extents of the doors: front door, then the rear
// door for four-door bodies. Doors stay clear of the wheel arches.
func doorRanges(sh BodyShape, xr, archHalf float64) [][2]float64 {
	if sh.Trailer {
		return nil
	}
	fa, ra := sh.Wheelbase/2, -sh.Wheelbase/2
	clampDoor := func(lo, hi float64) [2]float64 {
		if sh.HighBody { // doors open above the wheels
			return [2]float64{lo, hi}
		}
		lo = math.Max(lo, ra+archHalf+0.03)
		hi = math.Min(hi, fa-archHalf-0.03)
		return [2]float64{lo, hi}
	}
	rearLimit := xr + 0.35
	if sh.CabinRear > xr+1e-6 {
		rearLimit = sh.CabinRear + 0.05
	}
	hi := sh.CabinFront - 0.04
	var out [][2]float64
	if sh.FourDoor {
		out = append(out, clampDoor(sh.DoorSplit+0.02, hi))
		rh := sh.DoorSplit - 0.02
		out = append(out, clampDoor(math.Max(rh-1.0, rearLimit), rh))
	} else {
		out = append(out, clampDoor(math.Max(hi-1.25, rearLimit), hi))
	}
	return out
}

// mergeKeys sorts station keys and merges keys closer than minGap,
// keeping the one with the higher priority (axles and ends are mandatory).
func mergeKeys(xs []float64, prio []int, minGap float64) []float64 {
	idx := make([]int, len(xs))
	for i := range idx {
		idx[i] = i
	}
	sort.Slice(idx, func(a, b int) bool { return xs[idx[a]] < xs[idx[b]] })
	var out []float64
	var outP []int
	for _, i := range idx {
		n := len(out)
		if n > 0 && xs[i]-out[n-1] <= minGap {
			if prio[i] > outP[n-1] {
				out[n-1], outP[n-1] = xs[i], prio[i]
			}
			continue
		}
		out = append(out, xs[i])
		outP = append(outP, prio[i])
	}
	return out
}

// BuildBody generates the node/beam structure for a shape.
//
// sprungMass is distributed over the nodes (engineMass goes to two engine
// nodes at engineX). archHalf is half the wheel-arch opening length.
func BuildBody(sh BodyShape, st Structure, sprungMass, engineMass, engineX, archHalf float64) *BodyBuild {
	xr := -sh.Wheelbase/2 - sh.RearOverhang
	xf := sh.Wheelbase/2 + sh.FrontOverhang
	fa, ra := sh.Wheelbase/2, -sh.Wheelbase/2

	// Key stations; filler stations are added elsewhere except inside the
	// windshield and rear window spans (so the glass is a single segment).
	keys := []float64{xr, xf, fa, ra, ra - archHalf, ra + archHalf, fa - archHalf, fa + archHalf,
		sh.CabinRear, sh.RoofRear, sh.RoofFront, sh.CabinFront}
	prios := []int{3, 3, 3, 3, 2, 2, 2, 2, 1, 1, 1, 1}
	if sh.FourDoor {
		keys = append(keys, sh.DoorSplit)
		prios = append(prios, 0)
	}
	var ks []float64
	var kp []int
	for i, k := range keys {
		if k >= xr-1e-9 && k <= xf+1e-9 {
			ks = append(ks, k)
			kp = append(kp, prios[i])
		}
	}
	ks = mergeKeys(ks, kp, 0.12)
	var xs []float64
	noFill := func(a, b float64) bool {
		in := func(lo, hi float64) bool { return a >= lo-1e-6 && b <= hi+1e-6 }
		return in(sh.RoofFront, sh.CabinFront) || in(sh.CabinRear, sh.RoofRear)
	}
	for i := 0; i+1 < len(ks); i++ {
		a, b := ks[i], ks[i+1]
		xs = append(xs, a)
		if noFill(a, b) {
			continue
		}
		n := int(math.Ceil((b - a) / sh.Spacing))
		for k := 1; k < n; k++ {
			xs = append(xs, a+(b-a)*float64(k)/float64(n))
		}
	}
	xs = append(xs, ks[len(ks)-1])

	b := softbody.NewBody(int(NumParts))
	bb := &BodyBuild{Body: b, Clusters: map[[2]int][]int32{}, MountBeams: map[Part][]int32{},
		shape: sh, st: st, xr: xr, xf: xf, archHalf: archHalf, attached: map[int32]bool{},
		anchorRef: map[[3]int32]int{}}
	bb.doors = doorRanges(sh, xr, archHalf)
	inDoor := func(x float64) bool {
		for _, d := range bb.doors {
			if x > d[0]-0.02 && x < d[1]+0.02 {
				return true
			}
		}
		return false
	}
	// Vehicles whose rear is closed by a hatch or tailgate panel.
	rearPanel := sh.OpenBed || sh.CabinRear <= xr+1e-6
	const eps = 1e-6
	sts := make([]station, len(xs))
	for i, x := range xs {
		s := &sts[i]
		s.x = x
		s.front = x >= sh.CabinFront-eps
		s.rear = x <= sh.CabinRear+eps && sh.CabinRear > xr+eps
		s.hasRoof = x >= sh.RoofRear-eps && x <= sh.RoofFront+eps
		s.floorZ = sh.FloorZ
		s.hw = sh.HalfWidth
		end := 0.0
		switch {
		case s.front && sh.BoxNose:
			// Flat hood: straight from the windscreen to the square front face.
			t := (x - sh.CabinFront) / (xf - sh.CabinFront)
			s.topZ = Lerp(sh.HoodZ, sh.NoseZ, t)
		case s.front:
			t := (x - sh.CabinFront) / (xf - sh.CabinFront)
			s.topZ = Lerp(sh.HoodZ, sh.NoseZ, t*t)
			end = t
		case s.rear:
			t := (sh.CabinRear - x) / (sh.CabinRear - xr)
			s.topZ = Lerp(sh.DeckZ, sh.TailZ, t*t)
			end = t
		default:
			s.topZ = sh.BeltZ
		}
		if i == 0 || i == len(xs)-1 {
			s.floorZ += 0.08 // approach/departure angle
			if !(sh.BoxNose && i == len(xs)-1) {
				s.hw *= 0.95
			}
		}
		s.hw *= 1 - (0.04+0.1*sh.Round)*end*end
		s.topZ = math.Max(s.topZ, s.floorZ+0.2)
		s.roof = sh.RoofZ
		s.roofHW = sh.HalfWidth - sh.RoofInset
		s.hasTC = !s.hasRoof && (s.front || (s.rear && !sh.OpenBed))
	}
	last := len(sts) - 1

	// Part lookups.
	sidePart := func(x float64, side int) Part {
		switch {
		case x >= sh.CabinFront-eps:
			return [2]Part{PartFenderFL, PartFenderFR}[side]
		case x <= sh.CabinRear+eps && sh.CabinRear > xr+eps:
			return [2]Part{PartQuarterRL, PartQuarterRR}[side]
		case sh.FourDoor && x < sh.DoorSplit:
			return [2]Part{PartDoorRL, PartDoorRR}[side]
		}
		return [2]Part{PartDoorFL, PartDoorFR}[side]
	}
	bumperPart := func(i int) (Part, bool) {
		if i == 0 {
			return PartRearBumper, true
		}
		if i == last {
			return PartFrontBumper, true
		}
		return 0, false
	}
	topPart := func(s *station) Part {
		if s.front {
			return PartHood
		}
		return PartTrunk
	}
	crumple := func(x float64) bool { return x > fa+0.15 || x < ra-0.15 }

	// --- Nodes.
	ys := [2]float64{1, -1}
	for i := range sts {
		s := &sts[i]
		bp, isB := bumperPart(i)
		wscale := 1.0
		if isB {
			wscale = 0.6
		}
		for sd := 0; sd < 2; sd++ {
			y := ys[sd]
			pf, pm, pt := PartFrame, sidePart(s.x, sd), PartFrame
			if isB {
				pf, pm, pt = bp, bp, bp
			}
			s.F[sd] = b.AddNode(V(s.x, y*s.hw, s.floorZ), 1.6*wscale, 0.06, int(pf))
			bulge := sh.sideBulge()
			if sh.BoxNose && s.front {
				bulge = 0 // flat, slab-sided nose
			}
			s.M[sd] = b.AddNode(V(s.x, y*(s.hw+bulge), (s.floorZ+s.topZ)/2), 0.5*wscale, 0.05, int(pm))
			s.T[sd] = b.AddNode(V(s.x, y*s.hw, s.topZ), 1.0*wscale, 0.05, int(pt))
			if s.hasRoof {
				s.R[sd] = b.AddNode(V(s.x, y*s.roofHW, s.roof), 0.6, 0.05, int(PartRoof))
			}
		}
		s.TC = -1
		if s.hasTC {
			p := topPart(s)
			if isB {
				p = bp
			}
			crown := 0.04 + 0.04*sh.Round
			if sh.BoxNose && s.front {
				crown = 0.008 // flat hood with sharp edges
			}
			s.TC = b.AddNode(V(s.x, 0, s.topZ+crown), 0.5*wscale, 0.05, int(p))
		}
	}

	// --- Beams.
	beam := func(a, c int32, spec softbody.BeamSpec, p Part) int32 { return b.AddBeam(a, c, spec, int(p)) }
	frameSpec := func(x float64) softbody.BeamSpec {
		if crumple(x) {
			return st.Crumple
		}
		return st.Frame
	}
	for i := range sts {
		s := &sts[i]
		bp, isB := bumperPart(i)
		fs, fp := frameSpec(s.x), PartFrame
		ps := st.Panel
		if isB {
			fs, fp, ps = st.Bumper, bp, st.Bumper
		}
		L, R := 0, 1
		// Bulkhead ring. In the cabin (away from the suspension mounts) the
		// cross members are the side-impact structure: weaker than the
		// longitudinal rails so a pole or T-bone intrudes realistically.
		cs := fs
		if !s.front && !s.rear && !isB && math.Abs(s.x-fa) > archHalf+0.05 && math.Abs(s.x-ra) > archHalf+0.05 {
			cs = st.Cross
		}
		beam(s.F[L], s.F[R], cs, fp)
		beam(s.T[L], s.T[R], cs, fp)
		beam(s.F[L], s.T[L], fs, fp)
		beam(s.F[R], s.T[R], fs, fp)
		beam(s.F[L], s.T[R], cs, fp)
		beam(s.F[R], s.T[L], cs, fp)
		for sd := 0; sd < 2; sd++ {
			mp := Part(b.Nodes[s.M[sd]].Part)
			beam(s.M[sd], s.F[sd], ps, mp)
			beam(s.M[sd], s.T[sd], ps, mp)
			beam(s.M[sd], s.F[1-sd], ps, mp) // keeps the panel from folding inwards
		}
		if s.TC >= 0 {
			tp := Part(b.Nodes[s.TC].Part)
			beam(s.TC, s.T[L], ps, tp)
			beam(s.TC, s.T[R], ps, tp)
			beam(s.TC, s.F[L], ps, tp)
			beam(s.TC, s.F[R], ps, tp)
		}
		if s.hasRoof {
			beam(s.R[L], s.R[R], st.Pillar, PartRoof)
			// In a bumper station (roof running to the tail) the links
			// between the bumper and the roof are breakable bumper mounts,
			// otherwise the bumper could never come free.
			pillar := func(a, c int32) {
				if isB {
					id := beam(a, c, st.BumperMount, bp)
					bb.MountBeams[bp] = append(bb.MountBeams[bp], id)
					return
				}
				beam(a, c, st.Pillar, PartRoof)
			}
			pillar(s.T[L], s.R[L])
			pillar(s.T[R], s.R[R])
			pillar(s.T[L], s.R[R])
			pillar(s.T[R], s.R[L])
			pillar(s.F[L], s.R[R])
			pillar(s.F[R], s.R[L])
		}
	}
	for i := 0; i+1 < len(sts); i++ {
		a, c := &sts[i], &sts[i+1]
		xm := (a.x + c.x) / 2
		fs, fp := frameSpec(xm), PartFrame
		ps := st.Panel
		mount := false
		var bp Part
		if i == 0 || i+1 == last {
			// Segment joining a bumper to the body: breakable mounts.
			bp, _ = bumperPart(map[bool]int{true: 0, false: last}[i == 0])
			mount = true
		}
		add := func(n1, n2 int32, spec softbody.BeamSpec, p Part) {
			if mount {
				id := beam(n1, n2, st.BumperMount, bp)
				bb.MountBeams[bp] = append(bb.MountBeams[bp], id)
				return
			}
			beam(n1, n2, spec, p)
		}
		for sd := 0; sd < 2; sd++ {
			o := 1 - sd
			mp := Part(b.Nodes[a.M[sd]].Part)
			if mount {
				mp = bp
			}
			add(a.F[sd], c.F[sd], fs, fp)
			add(a.T[sd], c.T[sd], fs, fp)
			add(a.F[sd], c.T[sd], fs, fp)
			add(a.T[sd], c.F[sd], fs, fp)
			add(a.F[sd], c.F[o], fs, fp) // floor diagonal
			add(a.T[sd], c.T[o], fs, fp) // top diagonal
			add(a.M[sd], c.M[sd], ps, mp)
			add(a.M[sd], c.F[sd], ps, mp)
			add(a.F[sd], c.M[sd], ps, mp)
			add(a.M[sd], c.T[sd], ps, mp)
			add(a.T[sd], c.M[sd], ps, mp)
			// Pillar diagonals that reach into a bumper station are
			// bumper fasteners (add), so the bumper can come free.
			pil := func(n1, n2 int32) {
				if mount && (Part(b.Nodes[n1].Part) == bp || Part(b.Nodes[n2].Part) == bp) {
					add(n1, n2, st.Pillar, PartRoof)
					return
				}
				beam(n1, n2, st.Pillar, PartRoof)
			}
			switch {
			case a.hasRoof && c.hasRoof:
				beam(a.R[sd], c.R[sd], st.Pillar, PartRoof)
				beam(a.R[sd], c.R[o], st.Pillar, PartRoof)
				pil(a.T[sd], c.R[sd])
				pil(a.R[sd], c.T[sd])
			case c.hasRoof: // windshield/A-pillar (or rear window seen from behind)
				pil(a.T[sd], c.R[sd])
				pil(a.T[sd], c.R[o])
				pil(a.F[sd], c.R[sd])
			case a.hasRoof:
				pil(c.T[sd], a.R[sd])
				pil(c.T[sd], a.R[o])
				pil(c.F[sd], a.R[sd])
			}
		}
		if a.TC >= 0 && c.TC >= 0 {
			tp := Part(b.Nodes[a.TC].Part)
			if mount {
				tp = bp
			}
			add(a.TC, c.TC, ps, tp)
			for sd := 0; sd < 2; sd++ {
				add(a.TC, c.T[sd], ps, tp)
				add(a.T[sd], c.TC, ps, tp)
			}
		}
		// Bending stiffness: rails skipping one station.
		if i+2 < len(sts) && i > 0 && i+2 < last {
			d := &sts[i+2]
			for sd := 0; sd < 2; sd++ {
				beam(a.F[sd], d.F[sd], frameSpec(c.x), PartFrame)
				beam(a.T[sd], d.T[sd], frameSpec(c.x), PartFrame)
			}
		}
	}

	// --- Engine and radiator.
	nearest := func(x float64) int {
		best, bi := math.Inf(1), 0
		for i := 1; i < last; i++ {
			if d := math.Abs(sts[i].x - x); d < best {
				best, bi = d, i
			}
		}
		return bi
	}
	ez := sh.FloorZ + 0.3
	for _, dx := range []float64{0.28, -0.28} {
		x := engineX + dx
		e := b.AddNode(V(x, 0, ez), engineMass/2, 0.1, int(PartEngine))
		b.Nodes[e].Collide = false
		k := nearest(x)
		for _, si := range []int{k, k + 1, k - 1} {
			if si <= 0 || si >= last {
				continue
			}
			for sd := 0; sd < 2; sd++ {
				beam(e, sts[si].F[sd], st.EngineMount, PartEngine)
				beam(e, sts[si].T[sd], st.EngineMount, PartEngine)
			}
		}
		bb.Engine = append(bb.Engine, e)
	}
	beam(bb.Engine[0], bb.Engine[1], st.Frame, PartEngine)
	{
		s1, s0 := &sts[last-1], &sts[last]
		rx := (s1.x + s0.x) / 2
		r := b.AddNode(V(rx, 0, (s1.floorZ+s1.topZ)/2), 0.4, 0.05, int(PartRadiator)) // with the core: 1 kg before scaling, as before
		b.Nodes[r].Collide = false
		for sd := 0; sd < 2; sd++ {
			beam(r, s1.F[sd], st.Radiator, PartRadiator)
			beam(r, s1.T[sd], st.Radiator, PartRadiator)
			beam(r, s0.F[sd], st.Radiator, PartRadiator)
			beam(r, s0.T[sd], st.Radiator, PartRadiator)
		}
		bb.Radiator = r
		// The core: four corner nodes around the centre, joined by thin,
		// soft beams (the tubes and fins crush long before the frame does)
		// and mounted to the same stations. A nose crushed back onto the
		// engine folds the core (contact stops in enginephys.go).
		core := st.Radiator
		core.Deform *= 0.4
		y := s1.hw * 0.8 // nearly as wide as the nose
		z0, z1 := s1.floorZ+0.12, math.Max(s1.floorZ+0.22, s1.topZ-0.06)
		for _, c := range [][2]float64{{y, z0}, {y, z1}, {-y, z1}, {-y, z0}} {
			n := b.AddNode(V(rx, c[0], c[1]), 0.15, 0.04, int(PartRadiator))
			b.Nodes[n].Collide = false
			beam(n, r, core, PartRadiator)
			sd := 0
			if c[0] < 0 {
				sd = 1
			}
			for _, m := range []int32{s1.F[sd], s1.T[sd], s0.F[sd], s0.T[sd]} {
				beam(n, m, st.Radiator, PartRadiator)
			}
			bb.RadCore = append(bb.RadCore, n)
		}
		for i, n := range bb.RadCore {
			beam(n, bb.RadCore[(i+1)%4], core, PartRadiator)
		}
		beam(bb.RadCore[0], bb.RadCore[2], core, PartRadiator)
		for i := range b.Beams {
			if Part(b.Beams[i].Part) == PartRadiator {
				bb.RadBeams = append(bb.RadBeams, int32(i))
			}
		}
		// The bumper station is driven back into the core: without these
		// stops the core would just ride back with the folding nose.
		for _, n := range append([]int32{r}, bb.RadCore...) {
			p := b.Nodes[n].Rest
			for _, m := range []int32{s0.F[0], s0.F[1], s0.T[0], s0.T[1]} {
				q := b.Nodes[m].Rest
				if (q.Y > 0) != (p.Y > 0) && math.Abs(p.Y) > 0.01 {
					continue // the core's other side
				}
				if q.X-p.X > 0.03 {
					b.AddBeam(m, n, radStop(q, p, 0.02), int(PartRadiator))
				}
			}
		}
	}

	// --- Skin triangles, wound outward relative to an interior reference.
	quad := func(a, c, d, e int32, p Part, mat uint8, ref Vec3) {
		tri := func(x, y, z int32) {
			pa, pb, pc := b.Nodes[x].Rest, b.Nodes[y].Rest, b.Nodes[z].Rest
			n := pb.Sub(pa).Cross(pc.Sub(pa))
			if n.Dot(pa.Add(pb).Add(pc).Scale(1.0/3).Sub(ref)) < 0 {
				y, z = z, y
			}
			b.AddTri(x, y, z, int(p), mat)
		}
		tri(a, c, d)
		tri(a, d, e)
	}
	// both skins a plate on both sides. Only the face towards ref (a bed
	// floor: the upper face) collides; the other one is drawn but ghosted
	// (contact is one-sided: a coincident face pointing the other way would
	// drag anything resting on the plate into it).
	both := func(a, c, d, e int32, p Part, mat uint8, ref Vec3) {
		quad(a, c, d, e, p, mat, ref)
		b.Tris[len(b.Tris)-1].Ghost = true
		b.Tris[len(b.Tris)-2].Ghost = true
		far := V(ref.X, ref.Y, ref.Z).Scale(1)
		far.Z = 2*b.Nodes[a].Rest.Z - ref.Z + 0.001
		quad(a, c, d, e, p, mat, far)
	}
	arch := func(xm float64) bool {
		return !sh.HighBody && (math.Abs(xm-fa) < archHalf+0.01 || math.Abs(xm-ra) < archHalf+0.01)
	}
	for i := 0; i+1 < len(sts); i++ {
		a, c := &sts[i], &sts[i+1]
		xm := (a.x + c.x) / 2
		mid := V(xm, 0, (a.floorZ+a.topZ)/2)
		inBed := sh.OpenBed && a.rear && c.rear
		for sd := 0; sd < 2; sd++ {
			mp := Part(b.Nodes[a.M[sd]].Part)
			sideMat := MatPaint
			if inDoor(xm) {
				sideMat = MatInterior // the door panel covers this; seen when it is lost
			}
			if !arch(xm) {
				quad(a.F[sd], c.F[sd], c.M[sd], a.M[sd], mp, sideMat, mid)
			}
			quad(a.M[sd], c.M[sd], c.T[sd], a.T[sd], mp, sideMat, mid)
			if inBed {
				// Inner bed walls (seen from inside the bed).
				in := V(xm, Sign(b.Nodes[a.M[sd]].Rest.Y)*2, mid.Z)
				quad(a.F[sd], c.F[sd], c.T[sd], a.T[sd], PartTrunk, MatTrim, in)
			}
			switch {
			case a.hasRoof && c.hasRoof:
				m := MatGlass
				if sh.boxed(xm) {
					m = MatPaint // cargo / equipment body walls
				}
				quad(a.T[sd], c.T[sd], c.R[sd], a.R[sd], PartRoof, m, mid)
			case c.hasRoof:
				b.AddTri(a.T[sd], c.T[sd], c.R[sd], int(PartRoof), MatGlass)
				orientLast(b, mid)
			case a.hasRoof:
				b.AddTri(a.T[sd], c.T[sd], a.R[sd], int(PartRoof), MatGlass)
				orientLast(b, mid)
			}
		}
		// Underbody.
		quad(a.F[0], a.F[1], c.F[1], c.F[0], PartFrame, MatUnderbody, V(xm, 0, a.floorZ+1))
		if inBed { // the bed floor is the same plate: its downward face must not drag a load through it
			b.Tris[len(b.Tris)-1].Ghost = true
			b.Tris[len(b.Tris)-2].Ghost = true
		}
		low := V(xm, 0, a.floorZ-1)
		switch {
		case a.hasRoof && c.hasRoof:
			quad(a.R[0], a.R[1], c.R[1], c.R[0], PartRoof, MatPaint, low)
		case a.hasRoof != c.hasRoof:
			// Windshield or rear window.
			if c.hasRoof {
				quad(a.T[0], a.T[1], c.R[1], c.R[0], PartRoof, MatGlass, low)
			} else {
				quad(a.R[0], a.R[1], c.T[1], c.T[0], PartRoof, MatGlass, low)
			}
			if inBed { // the bed floor runs on up to the cab's back wall
				both(a.F[0], a.F[1], c.F[1], c.F[0], PartTrunk, MatTrim, V(xm, 0, a.floorZ+1))
			}
		case inBed:
			both(a.F[0], a.F[1], c.F[1], c.F[0], PartTrunk, MatTrim, V(xm, 0, a.floorZ+1))
		case a.TC >= 0 && c.TC >= 0:
			// Under the separate hood / trunk lid panels.
			p := Part(b.Nodes[a.TC].Part)
			m := MatInterior
			if a.front {
				m = MatBayDeck
			}
			quad(a.T[0], c.T[0], c.TC, a.TC, p, m, low)
			quad(a.TC, c.TC, c.T[1], a.T[1], p, m, low)
		default:
			// Cowl / parcel shelf between non-roof cabin stations.
			quad(a.T[0], a.T[1], c.T[1], c.T[0], PartFrame, MatTrim, low)
		}
	}
	// Vertical glass where roof and belt share a station (vans, pickup cab).
	for i := range sts {
		s := &sts[i]
		if !s.hasRoof {
			continue
		}
		if i == 0 || !sts[i-1].hasRoof {
			m := MatGlass
			if sh.boxed(s.x) {
				m = MatPaint // closed rear of a cargo box
			}
			quad(s.T[0], s.T[1], s.R[1], s.R[0], PartRoof, m, V(s.x+1, 0, s.roof-0.3))
		}
		if i == last || !sts[i+1].hasRoof {
			quad(s.T[0], s.T[1], s.R[1], s.R[0], PartRoof, MatGlass, V(s.x-1, 0, s.roof-0.3))
		}
	}
	// End caps: lower half bumper trim, upper half body panel (lights and
	// grille are separate parts mounted on top; a hatch/tailgate covers
	// the rear on vehicles that have one).
	for _, ei := range []int{0, last} {
		s := &sts[ei]
		dir := -1.0
		upperMat, p := MatPaint, PartRearBumper
		if rearPanel {
			upperMat = MatInterior
		}
		if ei == last {
			dir, upperMat, p = 1, MatEngineBay, PartFrontBumper
			if sh.Trailer || sh.BoxNose { // a square painted fascia carries the grille and lamps
				upperMat = MatPaint
			}
			if sh.Trailer {
				upperMat = MatPaint
			}
		}
		ref := V(s.x-dir, 0, (s.floorZ+s.topZ)/2)
		quad(s.F[0], s.F[1], s.M[1], s.M[0], p, MatTrim, ref)
		quad(s.M[0], s.M[1], s.T[1], s.T[0], p, upperMat, ref)
		if ei == 0 && sh.OpenBed {
			in := V(s.x+1, 0, (s.floorZ+s.topZ)/2)
			quad(s.F[0], s.F[1], s.T[1], s.T[0], PartTrunk, MatTrim, in)
		}
	}
	if sh.OpenBed {
		// Bed front wall (back of the cab), facing into the bed.
		for i := range sts {
			if sts[i].rear && sts[i].hasRoof {
				s := &sts[i]
				quad(s.F[0], s.F[1], s.T[1], s.T[0], PartTrunk, MatTrim, V(s.x+1, 0, (s.floorZ+s.topZ)/2))
			}
		}
	}

	// --- Reference nodes and wheel mount clusters.
	for i := 1; i < last; i++ {
		bb.RefNodes = append(bb.RefNodes, sts[i].F[0], sts[i].F[1], sts[i].T[0], sts[i].T[1])
	}
	for axle, ax := range []float64{fa, ra} {
		k := 0
		for i := range sts {
			if math.Abs(sts[i].x-ax) < 1e-6 {
				k = i
			}
		}
		for sd := 0; sd < 2; sd++ {
			bb.Clusters[[2]int{axle, sd}] = []int32{sts[k-1].F[sd], sts[k].F[sd], sts[k+1].F[sd], sts[k].T[sd]}
		}
	}

	bb.sts = sts
	bb.zoneChassis()
	return bb
}

// finalize distributes the sprung mass over the structure (attachments
// and the engine keep their own masses) and computes damage capacities.
func (bb *BodyBuild) finalize(sprungMass, engineMass float64) {
	b := bb.Body
	// The bumpers are structural stations held on by their mount beams.
	for _, p := range []Part{PartFrontBumper, PartRearBumper} {
		g := partGroup{part: p, label: p.String(), mounts: bb.MountBeams[p]}
		for i := range b.Nodes {
			if Part(b.Nodes[i].Part) == p {
				g.nodes = append(g.nodes, int32(i))
			}
		}
		bb.groups = append(bb.groups, g)
	}
	structural, fixed := 0.0, 0.0
	for i := range b.Nodes {
		n := &b.Nodes[i]
		if engineComponent(Part(n.Part)) || bb.attached[int32(i)] {
			fixed += n.Mass
		} else {
			structural += n.Mass
		}
	}
	scale := (sprungMass - fixed) / structural
	for i := range b.Nodes {
		if !engineComponent(Part(b.Nodes[i].Part)) && !bb.attached[int32(i)] {
			b.SetMass(int32(i), b.Nodes[i].Mass*scale)
		}
	}
	for i := range b.Beams {
		bm := &b.Beams[i]
		d := bm.Deform
		if d == 0 {
			d = bm.BreakForce
		}
		bb.PartCap[bm.Part] += d * bm.Rest0 * 0.15
	}
	bb.limitStops()
}

// xGap is the gap (m of beam shortening) of a contact stop between rest
// points a and b that must engage once they have closed to clearance
// along X, the direction a nose is driven back in a frontal crash. A stop
// between laterally offset nodes shortens much less than the X distance
// closes, so the gap is the shortening at contact, not the X distance.
func xGap(a, b Vec3, clearance float64) float64 {
	lat := math.Hypot(a.Y-b.Y, a.Z-b.Z)
	return math.Max(0.01, a.Dist(b)-math.Hypot(clearance, lat))
}

// radStop is a contact stop on the radiator core, engaging once the
// points are clearance apart along X. Its stiffness is set for the core's
// final (scaled) mass; limitStops softens it where a node would exceed the
// integration budget.
func radStop(a, b Vec3, clearance float64) softbody.BeamSpec {
	return softbody.BeamSpec{K: 6e5, C: 300, Gap: xGap(a, b, clearance) / a.Dist(b)}
}

// stopBudget is the stiffness bound (s⁻²) a node may reach with its contact
// stops: below the explicit-integration limit (TestNodeStiffnessIsStable).
const stopBudget = 8.5e6

// limitStops softens contact stops (door, hood and cabin cages) on nodes
// whose total stiffness, now that the masses are final, would exceed the
// integration budget. Ordinary beams are never changed; a stop only needs
// to be stiff enough to hold its part back.
func (bb *BodyBuild) limitStops() {
	b := bb.Body
	all := make([]float64, len(b.Nodes))
	stop := make([]float64, len(b.Nodes))
	for _, bm := range b.Beams {
		ma, mb := b.Nodes[bm.A].Mass, b.Nodes[bm.B].Mass
		cross := bm.K / math.Sqrt(ma*mb)
		ta, tb := bm.K/ma+cross, bm.K/mb+cross
		all[bm.A] += ta
		all[bm.B] += tb
		if bm.Gap > 0 {
			stop[bm.A] += ta
			stop[bm.B] += tb
		}
	}
	scale := make([]float64, len(b.Nodes))
	for i := range scale {
		scale[i] = 1
		if over := all[i] - stopBudget; over > 0 && stop[i] > 0 {
			scale[i] = math.Max(0.15, 1-over/stop[i])
		}
	}
	for i := range b.Beams {
		bm := &b.Beams[i]
		if bm.Gap > 0 {
			if f := math.Min(scale[bm.A], scale[bm.B]); f < 1 {
				bm.K *= f
			}
		}
	}
}

// orientLast flips the last added triangle so it faces away from ref.
func orientLast(b *softbody.Body, ref Vec3) {
	t := &b.Tris[len(b.Tris)-1]
	pa, pb, pc := b.Nodes[t.A].Rest, b.Nodes[t.B].Rest, b.Nodes[t.C].Rest
	n := pb.Sub(pa).Cross(pc.Sub(pa))
	if n.Dot(pa.Add(pb).Add(pc).Scale(1.0/3).Sub(ref)) < 0 {
		t.B, t.C = t.C, t.B
		t.Rest = [3]float64{pa.Dist(pc), pc.Dist(pb), pb.Dist(pa)}
	}
}
