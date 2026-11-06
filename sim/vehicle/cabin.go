package vehicle

import (
	"math"

	. "openroad/sim/mathx"
	"openroad/sim/softbody"
)

// Cabin structure and physical interior.
//
// The body generator builds the load-bearing shell (rails, sills, floor
// cross members, pillars, roof) as soft body. This file adds the parts of
// that skeleton a real cabin hangs on, and makes the interior itself soft
// body instead of decoration:
//
//   - the floor tunnel: a spine of nodes along the cabin floor, braced to
//     both sills, which carries the seats' inner rails and the console;
//   - the cross-car beam: the steel tube behind the dashboard from A-pillar
//     to A-pillar, propped on the tunnel, which carries the dashboard and
//     the steering column;
//   - a roll cage, when fitted, is real tubing: beams from the floor to the
//     roof, along the roof and across the cabin;
//   - the dashboard, the steering column (collapsible), every seat and the
//     centre console are their own node/beam assemblies bolted to that
//     skeleton (breakable mount beams). Their beams yield (they stay bent)
//     and tear; how much depends on how hard and from which way the loads
//     arrive. Every interior node is also caged by contact stops to the
//     structure around it, so a seat torn off its rails moves about inside
//     the cabin but cannot fall through the floor or out of the car.
//
// The interior's decor (seat cushions, dash, gauges, wheel...) is anchored
// to these assemblies, and crash test dummies sit on the seats' own nodes,
// so everything follows the physics.

// cabinBuild records the cabin assemblies.
type cabinBuild struct {
	tunnel  map[int]int32 // station index -> tunnel node
	beam    [3]int32      // cross-car beam: left, middle, right
	dash    []int32
	column  [2]int32 // base, wheel hub
	colBeam int32
	seats   []seatAsm
	console []int32
	byKey   map[string][]int32 // removable component -> its nodes
}

// seatAsm is one seat (or bench): four rail nodes and two seat-back tops.
type seatAsm struct {
	x, y, halfW float64
	base        [4]int32 // front-left, front-right, rear-left, rear-right
	back        [2]int32
	part        Part
	rear        bool
}

// anchor of a seat: its rail nodes.
func (s *seatAsm) anchor() [3]int32 { return [3]int32{s.base[0], s.base[1], s.base[2]} }

// interiorSpec is the frame of an interior assembly of node mass m: stiff
// enough for its own weight and a passenger, yielding at yield N.
func interiorSpec(m, yield float64) softbody.BeamSpec {
	return softbody.BeamSpec{K: math.Min(4e5, m*1.5e5), C: m * 25, Deform: yield, Hardening: 1.5, BreakStrain: 0.35}
}

// structural reports whether a node is part of the load-bearing shell.
func (bb *BodyBuild) structural(n int32) bool {
	p := Part(bb.Body.Nodes[n].Part)
	return !bb.attached[n] && p != PartEngine && p != PartRadiator && p != PartFrontBumper && p != PartRearBumper
}

// cabinStructure adds the tunnel, the cross-car beam and a fitted roll
// cage to the shell, then the interior assemblies. dashFront/dashRear/
// dashTop, the eye point, the steering wheel centre and axis come from
// interior(), which draws the decor on what this builds.
func (bb *BodyBuild) cabinStructure(def *Def, eye Vec3, floor, dashFront, dashRear, dashTop float64, wc, wAxis Vec3, cs cabinStyle) *cabinBuild {
	sh := bb.shape
	b := bb.Body
	st := bb.st
	k := def.Strength
	cb := &cabinBuild{tunnel: map[int]int32{}, byKey: map[string][]int32{}}
	bb.Cabin = cb
	beam := func(a, c int32, spec softbody.BeamSpec, p Part) int32 { return b.AddBeam(a, c, spec, int(p)) }
	last := len(bb.sts) - 1

	// --- Floor tunnel (part of the floor pan: the cabin zone, PartFrame).
	// Pressed sheet: lighter than the rails it ties together.
	tun, tunX := st.Frame, st.Cross
	tun.K *= 0.4
	tunX.K *= 0.3
	tz := cabFloor(sh) + 0.02
	prev := -1
	for i := 1; i < last; i++ {
		s := &bb.sts[i]
		if s.front && s.x > dashFront+0.2 || s.x < math.Max(sh.CabinRear, bb.xr+0.3)-0.2 && sh.CabinRear > bb.xr+0.01 {
			continue
		}
		c := b.AddNode(V(s.x, 0, tz), 0.35, 0.05, int(PartFrame)) // light pressed sheet: a small share of the shell mass
		cb.tunnel[i] = c
		beam(c, s.F[0], tunX, PartFrame)
		beam(c, s.F[1], tunX, PartFrame)
		if prev >= 0 {
			p := &bb.sts[prev]
			beam(c, cb.tunnel[prev], tun, PartFrame)
			beam(c, p.F[0], tunX, PartFrame)
			beam(c, p.F[1], tunX, PartFrame)
		}
		prev = i
	}
	tunnelAt := func(x float64) int32 {
		best, bn := math.Inf(1), int32(-1)
		for i, n := range cb.tunnel {
			if d := math.Abs(bb.sts[i].x - x); d < best {
				best, bn = d, n
			}
		}
		return bn
	}

	// --- Cross-car beam behind the dashboard, A-pillar to A-pillar.
	xb := dashFront - 0.08
	zb := dashTop - 0.15
	hw := bb.hwAt(xb) - 0.06
	si := bb.stationAt(xb)
	s := &bb.sts[si]
	cb.beam = [3]int32{
		b.AddNode(V(xb, hw, zb), 0.35, 0.04, int(PartFrame)),
		b.AddNode(V(xb, 0, zb), 0.35, 0.04, int(PartFrame)),
		b.AddNode(V(xb, -hw, zb), 0.35, 0.04, int(PartFrame)),
	}
	tube := st.Pillar
	tube.K *= 0.5
	beam(cb.beam[0], cb.beam[1], tube, PartFrame)
	beam(cb.beam[1], cb.beam[2], tube, PartFrame)
	for sd, n := range []int32{cb.beam[0], cb.beam[2]} { // into the A-pillar base and the sill
		beam(n, s.T[sd], tube, PartFrame)
		beam(n, s.F[sd], tube, PartFrame)
		if si+1 < last {
			beam(n, bb.sts[si+1].T[sd], tube, PartFrame) // forward, into the cowl
		}
		if si-1 > 0 {
			beam(n, bb.sts[si-1].T[sd], tube, PartFrame)
		}
	}
	if t := tunnelAt(xb); t >= 0 { // the beam's centre leg on the tunnel
		beam(cb.beam[1], t, tube, PartFrame)
	}
	if si+1 < last {
		beam(cb.beam[1], bb.sts[si+1].F[0], st.Cross, PartFrame)
		beam(cb.beam[1], bb.sts[si+1].F[1], st.Cross, PartFrame)
	}

	// --- Roll cage: real tubing between the floor and the roof.
	if hasExtra(def.Look, "roll_cage") {
		cage := st.Pillar
		cage.K *= 1.5
		cage.Deform *= 2
		xm := math.Max(sh.RoofRear+0.25, sh.RoofFront-1.1)
		hoop, front := &bb.sts[bb.stationAt(xm)], &bb.sts[bb.stationAt(sh.RoofFront)]
		if hoop.hasRoof && front.hasRoof {
			for sd := 0; sd < 2; sd++ {
				beam(hoop.F[sd], hoop.R[sd], cage, PartRoof)            // main hoop legs
				beam(front.R[sd], hoop.R[sd], cage, PartRoof)           // roof bars
				beam(front.R[sd], s.T[sd], cage, PartRoof)              // A-pillar bars
				beam(hoop.R[sd], hoop.F[1-sd], cage, PartRoof)          // diagonal
				if r := bb.stationAt(xm - 0.6); r != bb.stationAt(xm) { // rear stays
					beam(hoop.R[sd], bb.sts[r].F[sd], cage, PartRoof)
				}
			}
			beam(hoop.R[0], hoop.R[1], cage, PartRoof)
			beam(front.R[0], front.R[1], cage, PartRoof)
		}
	}

	// Candidates for mounts and cage stops: the shell around the cabin.
	var shell []int32
	for i := 1; i < last; i++ {
		s := &bb.sts[i]
		if s.x < xb-2.8 || s.x > xb+0.5 {
			continue
		}
		shell = append(shell, s.F[0], s.F[1], s.M[0], s.M[1], s.T[0], s.T[1])
		if s.hasRoof {
			shell = append(shell, s.R[0], s.R[1])
		}
	}
	for _, t := range cb.tunnel {
		shell = append(shell, t)
	}
	shell = append(shell, cb.beam[:]...)

	// Interior masses (kg) are for a family car's cabin; small vehicles
	// have lighter seats and dashes (at most ~3% of the vehicle's mass).
	front := 3
	if cs.bench {
		front = 2
	}
	nominal := 16.0 + 6 + 17*float64(front-1) + 5
	if sh.FourDoor {
		nominal += 30
	}
	ms := math.Min(1, 0.03*def.Mass/nominal)

	// --- Dashboard: moulding on a steel frame, bolted to the cross-car beam.
	dw := hw - 0.08
	dm := 16.0 / 6 * ms
	cb.dash = []int32{
		bb.addPartNode(V(dashRear, dw, dashTop-0.03), dm, 0.04, PartDash),
		bb.addPartNode(V(dashRear, -dw, dashTop-0.03), dm, 0.04, PartDash),
		bb.addPartNode(V(dashFront, dw*0.9, dashTop-0.06), dm, 0.04, PartDash),
		bb.addPartNode(V(dashFront, -dw*0.9, dashTop-0.06), dm, 0.04, PartDash),
		bb.addPartNode(V(dashRear+0.02, dw*0.6, dashTop-0.36), dm, 0.04, PartDash),
		bb.addPartNode(V(dashRear+0.02, -dw*0.6, dashTop-0.36), dm, 0.04, PartDash),
	}
	bb.braceAll(cb.dash, interiorSpec(dm, 1800*k), PartDash)
	bb.mount(PartDash, cb.dash, append([]int32{cb.beam[0], cb.beam[1], cb.beam[2]}, bb.stationNodes(dashFront-0.4, dashFront+0.3, false)...), 3500, k)

	// --- Steering column: the wheel on a collapsible shaft from the beam.
	base := wc.Sub(wAxis.Scale(0.45))
	cb.column = [2]int32{
		bb.addPartNode(base, 3*ms, 0.04, PartColumn),
		bb.addPartNode(wc, 3*ms, 0.04, PartColumn),
	}
	// Collapsible: the shaft telescopes (yields) at ~4 kN, as the driver
	// or an intruding bulkhead pushes on it.
	col := interiorSpec(3*ms, 4000*k)
	col.BreakStrain = 0.6
	cb.colBeam = b.AddBeam(cb.column[0], cb.column[1], col, int(PartColumn))
	bb.mount(PartColumn, cb.column[:1], []int32{cb.beam[0], cb.beam[1], cb.beam[2], cb.dash[0], cb.dash[1]}, 6000, k)
	// Intermediate shaft down to the steering rack on the front cross
	// member: a crushed front end pushes it, and the column, back towards
	// the driver (it telescopes, yielding, as it does).
	if ax := &bb.sts[bb.stationAt(sh.Wheelbase/2)]; ax.x > base.X+0.2 {
		shaft := interiorSpec(3*ms, 2500*k)
		shaft.K = math.Min(shaft.K, 1.5e5)
		shaft.BreakStrain = 0.8
		rack := b.AddNode(V(ax.x, (b.Nodes[ax.F[0]].Rest.Y+b.Nodes[ax.F[1]].Rest.Y)/2+eye.Y*0.6, b.Nodes[ax.F[0]].Rest.Z+0.1), 0.3, 0.04, int(PartChassisFront))
		b.Nodes[rack].Collide = false
		// The rack sits in rubber-bushed clamps on the cross member: it is
		// carried by the structure, it does not brace it.
		clamp := softbody.BeamSpec{K: 1e5, C: 300}
		for _, n := range []int32{ax.F[0], ax.F[1], ax.T[0], ax.T[1]} {
			beam(rack, n, clamp, PartChassisFront)
		}
		b.AddBeam(rack, cb.column[0], shaft, int(PartColumn))
	}
	bb.mount(PartColumn, cb.column[1:], cb.dash, 1500, k) // the column bracket under the dash

	// --- Seats.
	add := func(x, y, halfW float64, p Part, rear bool) {
		m := 17.0 / 6 * ms
		if halfW > 0.4 {
			m = 30.0 / 6 * ms
		}
		sa := seatAsm{x: x, y: y, halfW: halfW, part: p, rear: rear}
		w := halfW * 0.8
		for i, c := range []Vec3{V(x+0.2, y+w, floor+0.18), V(x+0.2, y-w, floor+0.18), V(x-0.25, y+w, floor+0.18), V(x-0.25, y-w, floor+0.18)} {
			sa.base[i] = bb.addPartNode(c, m, 0.05, p)
		}
		for i, c := range []Vec3{V(x-0.4, y+w, floor+0.86), V(x-0.4, y-w, floor+0.86)} {
			sa.back[i] = bb.addPartNode(c, m, 0.05, p)
		}
		pan := interiorSpec(m, 3000*k)
		bb.braceAll(sa.base[:], pan, p)
		back := interiorSpec(m, 1600*k) // the recliner bends first
		for _, t := range sa.back {
			beam(t, sa.base[2], back, p)
			beam(t, sa.base[3], back, p)
			beam(t, sa.base[0], back, p)
		}
		beam(sa.back[0], sa.back[1], pan, p)
		beam(sa.back[0], sa.base[1], back, p)
		beam(sa.back[1], sa.base[0], back, p)
		// Seat rails bolted to the floor and the tunnel.
		floorNodes := bb.stationNodes(x-0.7, x+0.7, false)
		for _, t := range cb.tunnel {
			floorNodes = append(floorNodes, t)
		}
		var cand []int32
		for _, n := range floorNodes {
			if bb.structural(n) && b.Nodes[n].Rest.Z < floor+0.25 {
				cand = append(cand, n)
			}
		}
		bb.mount(p, sa.base[:], cand, 7000, k)
		cb.seats = append(cb.seats, sa)
	}
	switch {
	case cs.bench:
		add(eye.X-0.05, 0, sh.HalfWidth-0.1, PartSeatL, false)
	case baseStyle(def.Look.Interior) == "commercial":
		add(eye.X-0.05, eye.Y, 0.24, PartSeatL, false)
		add(eye.X-0.05, -eye.Y+0.03, 0.31, PartSeatR, false)
	default:
		add(eye.X-0.05, 0.36, 0.25, PartSeatL, false)
		add(eye.X-0.05, -0.36, 0.25, PartSeatR, false)
	}
	if sh.FourDoor {
		add(sh.DoorSplit-0.45, 0, sh.HalfWidth-0.12, PartSeatRear, true)
	}

	// --- Centre console on the tunnel.
	if cs.shifter == "console" || cs.shifter == "console_transfer" {
		tx := eye.X + 0.15
		cm := 5.0 / 4 * ms
		for _, c := range []Vec3{V(tx+0.38, 0.09, floor+0.26), V(tx+0.38, -0.09, floor+0.26), V(tx-0.38, 0.09, floor+0.26), V(tx-0.38, -0.09, floor+0.26)} {
			cb.console = append(cb.console, bb.addPartNode(c, cm, 0.04, PartConsole))
		}
		bb.braceAll(cb.console, interiorSpec(cm, 900*k), PartConsole)
		var cand []int32
		for _, n := range shell {
			if b.Nodes[n].Rest.Z < floor+0.2 {
				cand = append(cand, n)
			}
		}
		bb.mount(PartConsole, cb.console, cand, 1500, k)
	}

	// A door pushed in far enough meets the seat beside it: contact stops
	// from each seat's outer side to the nearest node of its door. That is how a side impact
	// loads the near seat (and through its rails, the floor).
	for _, dp := range []Part{PartDoorFL, PartDoorFR, PartDoorRL, PartDoorRR} {
		dn, ok := bb.DoorNodes[dp]
		if !ok {
			continue
		}
		left, rear := dp == PartDoorFL || dp == PartDoorRL, dp == PartDoorRL || dp == PartDoorRR
		for _, n := range dn {
			p := b.Nodes[n].Rest
			best, bt, part := math.Inf(1), int32(-1), Part(0)
			for _, sa := range cb.seats {
				if sa.rear != rear || (sa.y > 0) != left && sa.y != 0 {
					continue
				}
				for _, c := range append(sa.base[:], sa.back[:]...) {
					q := b.Nodes[c].Rest.Sub(p)
					if d := q.Len(); d < best && math.Abs(q.Y) > 0.6*d {
						best, bt, part = d, c, sa.part
					}
				}
			}
			if bt >= 0 && best < 0.8 {
				m := b.Nodes[bt].Mass
				// The door trim and armrest fill most of the space: the door
				// meets the seat after ~12 cm of intrusion.
				b.AddBeam(n, bt, softbody.BeamSpec{K: math.Min(3e5, m*1e5), C: m * 30, Gap: math.Min(best-0.04, 0.12) / best}, int(part))
			}
		}
	}

	// Cage every interior node inside the cabin structure.
	var inside []int32
	inside = append(inside, cb.dash...)
	inside = append(inside, cb.column[:]...)
	inside = append(inside, cb.console...)
	for _, sa := range cb.seats {
		inside = append(inside, sa.base[:]...)
		inside = append(inside, sa.back[:]...)
	}
	for _, n := range inside {
		bb.cageStops(n, shell, 0.04)
	}

	// Removable components (Disassembly) and their nodes.
	cb.byKey["dashboard"] = cb.dash
	cb.byKey["steering_wheel"] = cb.column[:]
	cb.byKey["trim"] = cb.console
	for _, sa := range cb.seats {
		cb.byKey["seats"] = append(cb.byKey["seats"], sa.base[:]...)
		cb.byKey["seats"] = append(cb.byKey["seats"], sa.back[:]...)
	}
	return cb
}

// braceAll connects every pair of nodes of a small assembly.
func (bb *BodyBuild) braceAll(nodes []int32, spec softbody.BeamSpec, p Part) {
	for i := range nodes {
		for j := i + 1; j < len(nodes); j++ {
			bb.Body.AddBeam(nodes[i], nodes[j], spec, int(p))
		}
	}
}

// cageStops keeps a node inside the structure: in each of the six
// directions, a contact stop to the nearest structure node that way. The
// node can move freely by gap (m) before it bears on the structure.
func (bb *BodyBuild) cageStops(n int32, cand []int32, gap float64) {
	b := bb.Body
	p := b.Nodes[n].Rest
	m := b.Nodes[n].Mass
	for _, d := range []Vec3{V(1, 0, 0), V(-1, 0, 0), V(0, 1, 0), V(0, -1, 0), V(0, 0, 1), V(0, 0, -1)} {
		best, bt := math.Inf(1), int32(-1)
		for _, c := range cand {
			q := b.Nodes[c].Rest.Sub(p)
			l := q.Len()
			if l < 0.1 || l > 2.5 || q.Dot(d) < 0.7*l {
				continue
			}
			if l < best {
				best, bt = l, c
			}
		}
		if bt >= 0 {
			b.AddBeam(n, bt, softbody.BeamSpec{K: math.Min(1.5e5, m*5e4), C: m * 30, Gap: gap / best, Cage: true}, b.Nodes[n].Part)
		}
	}
}
