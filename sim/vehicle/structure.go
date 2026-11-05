package vehicle

import (
	"math"

	. "openroad/sim/mathx"
	"openroad/sim/softbody"
)

// Structural damage.
//
// The soft body already bends, crushes and tears wherever the loads go.
// This file gives the structure its own damage behaviour on top:
//   - Chassis zones: the rails ahead of the front axle and behind the rear
//     axle are their own damage parts (chassis_front / chassis_rear), apart
//     from the cabin floor and sills (frame, the safety cell).
//   - Contact stops: door skins can dent a few centimetres, then bear on
//     the cabin cross structure; the hood can crumple down onto the engine.
//     Exterior panels deform against the structure instead of passing
//     through the interior.
//   - Consequences: a bent front chassis bends the steering rack (less
//     lock), a crushed door jams, a fender pushed onto its tyre rubs and
//     slows the wheel (and can cut the tyre), a hood whose latch has torn
//     blows open at speed.
//   - Measurements: chassis bend (rails out of line) and cabin intrusion.

// StructureDamage is the measured state of the structure.
type StructureDamage struct {
	Front, Cabin, Rear, Roof float64 // zone damage 0..1
	Bend                     float64 // worst rail misalignment (m) from bending, not crush
	Intrusion                float64 // worst inward displacement of the cabin sides (m)
	Rack                     float64 // steering rack damage 0..1 (less steering lock)
	JammedDoors              []string
	Rub                      []bool // per wheel: a crushed fender or arch touches the tyre
}

// zoneChassis relabels the structural beams ahead of the front axle and
// behind the rear axle as their own chassis zones.
func (bb *BodyBuild) zoneChassis() {
	b, sh := bb.Body, bb.shape
	fa, ra := sh.Wheelbase/2, -sh.Wheelbase/2
	for i := range b.Beams {
		bm := &b.Beams[i]
		if Part(bm.Part) != PartFrame {
			continue
		}
		x := (b.Nodes[bm.A].Rest.X + b.Nodes[bm.B].Rest.X) / 2
		switch {
		case x > fa+0.05:
			bm.Part = int(PartChassisFront)
		case x < ra-0.05:
			bm.Part = int(PartChassisRear)
		}
	}
}

// stopSpec is a contact stop for nodes of mass m: stiff enough to hold a
// panel back, within the explicit-integration stiffness budget.
func stopSpec(m, gapM, length float64) softbody.BeamSpec {
	return softbody.BeamSpec{K: math.Min(1e6, m*0.5e6), C: math.Min(300, m*120), Gap: gapM / length}
}

// doorStops lets a door skin dent inwards by ~7 cm, then bear on the
// opposite side of the cabin (floor and belt), like a door beam meeting
// the seat cross members: the door no longer passes through the cabin.
func (bb *BodyBuild) doorStops(part Part, pr *panelResult) {
	if bb.DoorNodes == nil {
		bb.DoorNodes = map[Part][]int32{}
	}
	bb.DoorNodes[part] = pr.all
	b := bb.Body
	for iu := range pr.grid {
		for _, n := range pr.grid[iu][1] { // inner layer
			p := b.Nodes[n].Rest
			s := &bb.sts[bb.stationAt(p.X)]
			far := 1
			if p.Y < 0 {
				far = 0
			}
			for _, t := range []int32{s.F[far], s.T[far]} {
				l := p.Dist(b.Nodes[t].Rest)
				b.AddBeam(n, t, stopSpec(b.Nodes[n].Mass, 0.07, l), int(part))
			}
		}
	}
}

// hoodStops lets the hood crumple ~8 cm, then bear on the engine block.
func (bb *BodyBuild) hoodStops(pr *panelResult) {
	b := bb.Body
	if len(bb.Engine) == 0 {
		return
	}
	for _, row := range pr.grid {
		for _, n := range row[1] {
			p := b.Nodes[n].Rest
			best, bi := math.Inf(1), int32(-1)
			for _, e := range bb.Engine {
				if d := p.Dist(b.Nodes[e].Rest); d < best {
					best, bi = d, e
				}
			}
			e := b.Nodes[bi].Rest
			// Only hood nodes right above the block: a near-vertical stop
			// that holds the hood off the engine without bracing the hood
			// against a frontal crush.
			if bi >= 0 && math.Hypot(p.X-e.X, p.Y-e.Y) < 0.35 && p.Z-e.Z > 0.15 {
				b.AddBeam(n, bi, stopSpec(b.Nodes[n].Mass, math.Max(0.08, (p.Z-e.Z)-0.35), best), int(PartHood))
			}
		}
	}
}

// stationAt is the index of the station nearest x (ends excluded).
func (bb *BodyBuild) stationAt(x float64) int {
	best, bi := math.Inf(1), 1
	for i := 1; i < len(bb.sts)-1; i++ {
		if d := math.Abs(bb.sts[i].x - x); d < best {
			best, bi = d, i
		}
	}
	return bi
}

// local maps a node's position into the body frame (rest coordinates).
func (v *Vehicle) local(i int32) Vec3 {
	f := v.Frame
	return f.Q.Conj().Rotate(v.Body.Nodes[i].Pos.Sub(f.C)).Add(f.RestC)
}

// measureStructure fills Damage.Structure and its consequences.
func (v *Vehicle) measureStructure() {
	d := &v.Damage
	s := &d.Structure
	bb := v.build
	s.Front, s.Cabin, s.Rear, s.Roof = d.Parts[PartChassisFront], d.Parts[PartFrame], d.Parts[PartChassisRear], d.Parts[PartRoof]
	// Bend: floor rails out of line across (y) and up/down (z), between
	// the axles and a little beyond (crush along x is not bend). Measured
	// against the frame's settled shape, recorded once the vehicle stands
	// undamaged, so elastic sag under its own load is not counted.
	s.Bend, s.Intrusion = 0, 0
	sh := v.Def.Shape
	if v.bendBase == nil && v.time > 0.8 && s.Front+s.Cabin+s.Rear < 0.01 {
		v.bendBase = map[int32]Vec3{}
		for i := 1; i < len(bb.sts)-1; i++ {
			for sd := 0; sd < 2; sd++ {
				v.bendBase[bb.sts[i].F[sd]] = v.local(bb.sts[i].F[sd])
			}
		}
	}
	for i := 1; i < len(bb.sts)-1; i++ {
		st := &bb.sts[i]
		cabin := st.x < sh.CabinFront && st.x > sh.CabinRear && !st.front && !st.rear
		for sd := 0; sd < 2; sd++ {
			n := st.F[sd]
			if v.Body.Nodes[n].Disabled {
				continue
			}
			l, r := v.local(n), v.Body.Nodes[n].Rest
			if b, ok := v.bendBase[n]; ok {
				r = b
			}
			if math.Abs(st.x) < sh.Wheelbase/2+0.3 && v.bendBase != nil {
				s.Bend = math.Max(s.Bend, math.Hypot(l.Y-r.Y, l.Z-r.Z))
			}
			if cabin {
				m := st.M[sd]
				if !v.Body.Nodes[m].Disabled {
					lm, rm := v.local(m), v.Body.Nodes[m].Rest
					s.Intrusion = math.Max(s.Intrusion, math.Abs(rm.Y)-math.Abs(lm.Y))
				}
			}
		}
	}
	// Steering rack: mounted on the front cross member.
	s.Rack = Clamp01((s.Front - 0.35) / 0.5)
	if s.Bend > 0.04 {
		s.Rack = math.Max(s.Rack, Clamp01((s.Bend-0.04)/0.12))
	}
	// Jammed doors: crushed door, or its opening squeezed by intrusion.
	s.JammedDoors = s.JammedDoors[:0]
	for _, p := range []Part{PartDoorFL, PartDoorFR, PartDoorRL, PartDoorRR} {
		if _, ok := bb.DoorNodes[p]; ok && !d.Detached[p] && d.Parts[p] > 0.4 {
			s.JammedDoors = append(s.JammedDoors, p.String())
		}
	}
	// Fender rub: arch structure pushed towards the tyre by more than its
	// rest clearance allows (measured in the body frame, so suspension
	// travel is taken into account through the hub position).
	s.Rub = s.Rub[:0]
	for _, w := range v.Wheels {
		w.Rub = 0
		if !w.Detached {
			hub := v.Frame.Q.Conj().Rotate(w.HubPos.Sub(v.Frame.C)).Add(v.Frame.RestC)
			for k, n := range v.archNodes(w) {
				if v.Body.Nodes[n].Disabled {
					continue
				}
				p := v.local(n)
				if math.Abs(p.Y-hub.Y) > w.Def.Width/2+0.02 {
					continue
				}
				radial := math.Hypot(p.X-hub.X, p.Z-hub.Z)
				clear := math.Min(w.archRest[k], w.Def.Radius+0.015)
				if over := clear - radial - 0.03; over > w.Rub {
					w.Rub = over
				}
			}
		}
		s.Rub = append(s.Rub, w.Rub > 0)
	}
}

// archNodes are the structure nodes around a wheel's arch (cached).
func (v *Vehicle) archNodes(w *Wheel) []int32 {
	if w.arch != nil {
		return w.arch
	}
	sh := v.Def.Shape
	ax := sh.Wheelbase / 2
	if w.Axle == 1 {
		ax = -ax
	}
	w.arch = []int32{}
	w.archRest = nil
	// Clearance over the whole suspension travel: normal travel moves the
	// tyre about in the arch without touching anything.
	hub0 := w.RestHub()
	for i := range v.build.sts {
		st := &v.build.sts[i]
		if math.Abs(st.x-ax) > v.build.archHalf+0.15 {
			continue
		}
		for _, n := range []int32{st.F[w.Side], st.M[w.Side], st.T[w.Side]} {
			r := v.Body.Nodes[n].Rest
			c := math.Inf(1)
			for k := 0; k <= 6; k++ {
				hz := hub0.Z + (float64(k)/6*w.Def.Travel - w.staticS)
				c = math.Min(c, math.Hypot(r.X-hub0.X, r.Z-hz))
			}
			w.arch = append(w.arch, n)
			w.archRest = append(w.archRest, c) // least clearance anywhere in the travel
		}
	}
	return w.arch
}

// panelAero blows a hood whose latch has torn open at speed: air gets
// under its leading edge and lifts it about the hinges.
func (v *Vehicle) panelAero() {
	bb := v.build
	if len(bb.HoodLatch) == 0 || v.Damage.Detached[PartHood] || v.removedPart[PartHood] {
		return
	}
	for _, id := range bb.HoodLatch {
		if !v.Body.Beams[id].Broken {
			return
		}
	}
	fwd := v.Frame.Dir(V(1, 0, 0))
	sp := v.Frame.V.Dot(fwd)
	if sp < 8 {
		return
	}
	lift := v.Frame.Dir(V(0, 0, 1)).Scale(0.5 * 1.225 * sp * sp * 0.5 / float64(len(bb.HoodNodes)))
	for _, n := range bb.HoodNodes {
		v.Body.Nodes[n].Force = v.Body.Nodes[n].Force.Add(lift)
	}
}
