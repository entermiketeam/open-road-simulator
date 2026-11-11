package vehicle

import (
	"math"

	. "openroad/sim/mathx"
	"openroad/sim/softbody"
)

// Open beds as cargo space (pickups, the Sparrow). The bed is the body
// between the rear end and the back of the cab: its floor is the stations'
// floor, its sides and tailgate rise to the deck rail.

// bed returns the bed's extent in rest coordinates.
func (v *Vehicle) bed() (x0, x1, hw, floor, top float64, ok bool) {
	sh := v.Def.Shape
	if !sh.OpenBed {
		return
	}
	bb := v.build
	x0, x1 = bb.xr+0.06, sh.CabinRear-0.15 // clear of the cab's back wall
	hw, floor = math.Inf(1), math.Inf(-1)
	for _, st := range bb.sts {
		if st.x >= x0-0.05 && st.x <= x1+0.05 {
			hw = math.Min(hw, st.hw)
			floor = math.Max(floor, st.floorZ)
		}
	}
	if math.IsInf(hw, 0) || x1-x0 < 0.4 {
		return
	}
	top = sh.DeckZ + 0.3 // a load may be stacked a little above the rails
	removed := map[string]bool{}
	for _, r := range v.Def.Removed {
		removed[r] = true
	}
	for _, e := range v.Def.Look.Extras {
		if (e == "bed_cage" || e == "bed_load") && !removed[e] {
			top = sh.DeckZ - 0.04 // the cage carries a frame across the bed above its rails: stay well below it
		}
	}
	return x0, x1, hw - 0.06, floor + 0.04, top, true
}

// BoxNodeRadius is the contact radius of a cargo box's corner nodes.
const BoxNodeRadius = 0.025

// HasBed reports whether the vehicle has an open cargo bed.
func (v *Vehicle) HasBed() bool { _, _, _, _, _, ok := v.bed(); return ok }

// BedSpots returns world positions for n cargo boxes of half size half,
// packed in rows across the bed, columns along it and layers upwards (as
// many layers as fit below the bed's top). Fewer than n if they don't fit.
func (v *Vehicle) BedSpots(n int, half float64) []Vec3 {
	x0, x1, hw, floor, top, ok := v.bed()
	if !ok || n <= 0 {
		return nil
	}
	pitch := 2*half + 2*BoxNodeRadius + 0.02 // corners clear of the neighbours' faces
	cols := int((x1 - x0) / pitch)
	rows := int(2 * hw / pitch)
	if cols < 1 || rows < 1 {
		return nil
	}
	var out []Vec3
	layers := int((top - floor) / (pitch + 0.01))
	// The cab's back glass slopes back over the front of the bed from the
	// last open station: stacked boxes stay behind it.
	slope := x1
	for _, st := range v.build.sts {
		if !st.hasRoof && st.x < v.Def.Shape.CabinRear-0.01 && st.x > x0 {
			slope = math.Max(math.Min(slope, x1), st.x)
		}
	}
	for layer := 0; layer < layers && len(out) < n; layer++ {
		// Upper layers are laid like bricks, half a box over: each corner
		// rests on the middle of a box below, not on its edges.
		odd := layer % 2
		lc, lr := cols-odd, rows-odd
		for c := 0; c < lc && len(out) < n; c++ {
			for r := 0; r < lr && len(out) < n; r++ {
				x := x1 - half - 0.02 - (float64(c)+0.5*float64(odd))*pitch
				y := (float64(r) - float64(lr-1)/2) * pitch
				z := floor + half + BoxNodeRadius + 0.01 + float64(layer)*(pitch+0.01)
				if v.overArch(x, y, half+BoxNodeRadius+0.03) {
					continue // the wheel arch rises into the bed here
				}
				if layer > 0 && x+half+BoxNodeRadius > slope-0.03 {
					continue // under the cab's sloping back glass
				}
				out = append(out, v.Frame.ToWorld(V(x, y, z)))
			}
		}
	}
	return out
}

// InBed reports whether a world point is within the bed (or just above
// its rails, where a stacked load rides).
func (v *Vehicle) InBed(p Vec3) bool {
	x0, x1, hw, floor, top, ok := v.bed()
	if !ok {
		return false
	}
	f := v.Frame
	l := f.Q.Conj().Rotate(p.Sub(f.C)).Add(f.RestC)
	return l.X > x0-0.12 && l.X < x1+0.25 && math.Abs(l.Y) < hw+0.15 && l.Z > floor-0.15 && l.Z < top+0.7
}

// overArch reports whether a box of half size r at bed point (x, y) would
// overlap a wheel arch rising through the bed floor.
func (v *Vehicle) overArch(x, y, r float64) bool {
	for _, w := range v.Wheels {
		a := w.Def
		ax := v.Def.Shape.Wheelbase / 2
		if w.Axle == 1 {
			ax = -ax
		}
		inner := a.HalfTrack - a.Width/2 - 0.06
		if math.Abs(x-ax) < a.Radius+0.15+r && math.Abs(y)+r > inner {
			return true
		}
	}
	return false
}

// BedDims exposes the bed's extent (rest coordinates) for tests and tools.
func (v *Vehicle) BedDims() (x0, x1, hw, floor, top float64, ok bool) { return v.bed() }

// ContainCargo keeps a load inside the bed while the walls that hold it
// are there. The skin contact between a light box and the thin bed panels
// is shallow (see world.boxContactDepth) and a box sliding back under hard
// acceleration could slip through the tailgate or a side; here a box that
// is inside the bed, below the top of its walls, and has pushed past a
// wall's inner face is moved back as a whole (so its own structure isn't
// strained) and its velocity into the wall, relative to the vehicle, is
// taken away; the vehicle gets the opposite impulse (momentum is kept).
// The tailgate holds only while it is still attached; a box riding above
// the rails or out of the bed already is left alone, and a bed without
// walls (a flatbed) holds nothing.
func (v *Vehicle) ContainCargo(b *softbody.Body, dt float64) {
	x0, x1, hw, floor, top, ok := v.bed()
	if !ok {
		return
	}
	wall := v.Def.Shape.DeckZ - 0.03 // top of the bed's sides
	if wall-floor < 0.15 {
		return
	}
	if v.Frame.Dir(V(0, 0, 1)).Z < 0.5 { // on its side or roof: the bed holds nothing (and must not
		return // grab the boxes lying on the ground beside it)
	}
	tail := false
	for i := range v.Body.Nodes {
		if n := &v.Body.Nodes[i]; Part(n.Part) == PartTrunk && !n.Disabled {
			tail = true
			break
		}
	}
	f := v.Frame
	inv := f.Q.Conj()
	const in = 0.02 // the walls' inner faces, just outside the usable bed
	// The box's centre (local) decides whether it is in the bed at all.
	var c Vec3
	m := 0.0
	for i := range b.Nodes {
		c = c.Add(b.Nodes[i].Pos.Scale(b.Nodes[i].Mass))
		m += b.Nodes[i].Mass
	}
	cw := c.Scale(1 / m)
	lc := inv.Rotate(cw.Sub(f.C)).Add(f.RestC)
	if lc.Z > top+0.3 || lc.Z < floor-0.2 || lc.X < x0-0.3 || lc.X > x1+0.3 || math.Abs(lc.Y) > hw+0.3 {
		return
	}
	var push Vec3
	// Static friction: a box resting in the bed (or on the boxes under
	// it), barely moving against it, is held there: its sliding relative to
	// the bed dies away, as a cardboard box on a rubber mat or under its
	// neighbours does. Only a real jolt (over ~1.2 m/s against the bed)
	// sets it moving.
	vrel := Vec3{}
	for i := range b.Nodes {
		vrel = vrel.Add(b.Nodes[i].Vel.Scale(b.Nodes[i].Mass))
	}
	vrel = vrel.Scale(1 / m).Sub(f.VelocityAt(cw))
	up := f.Dir(V(0, 0, 1))
	vh := vrel.Sub(up.Scale(vrel.Dot(up)))
	if l := vh.Len(); l < 1.2 && l > 1e-6 {
		dv := vh.Scale(-(1 - math.Exp(-8*dt)))
		for i := range b.Nodes {
			b.Nodes[i].Vel = b.Nodes[i].Vel.Add(dv)
		}
		// (No reaction on the vehicle for this: the hold follows the bed's
		// rotation as well, and handing only its linear part back made a
		// turning microtruck spin itself up. The boxes are a few kilograms
		// against hundreds: their weight still reaches it through contact.)
	}
	if lc.Z > wall { // riding above the rails: nothing to hold it in
		v.pushBack(push)
		return
	}
	// How far the box has pushed past each wall.
	var back, left, right float64
	for i := range b.Nodes {
		l := inv.Rotate(b.Nodes[i].Pos.Sub(f.C)).Add(f.RestC)
		if tail {
			back = math.Max(back, x0-in-l.X)
		}
		left = math.Max(left, l.Y-(hw+in))
		right = math.Max(right, -hw-in-l.Y)
	}
	for _, w := range []struct {
		over float64
		n    Vec3 // the wall's inward normal (local)
	}{{back, V(1, 0, 0)}, {left, V(0, -1, 0)}, {right, V(0, 1, 0)}} {
		if w.over <= 0 {
			continue
		}
		nw := f.Q.Rotate(w.n)
		vr := 0.0 // the box's mean velocity into the wall, relative to the vehicle
		for i := range b.Nodes {
			n := &b.Nodes[i]
			n.Pos = n.Pos.Add(nw.Scale(w.over))
			vr += n.Vel.Sub(f.VelocityAt(n.Pos)).Dot(nw) * n.Mass
		}
		if vr /= m; vr < 0 {
			for i := range b.Nodes {
				b.Nodes[i].Vel = b.Nodes[i].Vel.Sub(nw.Scale(vr))
			}
			push = push.Add(nw.Scale(-vr * m))
		}
	}
	v.pushBack(push)
}

// pushBack gives the vehicle the opposite of the impulse its load received.
func (v *Vehicle) pushBack(push Vec3) {
	if push.LenSq() == 0 {
		return
	}
	dv := push.Scale(-1 / v.Body.TotalMass())
	for i := range v.Body.Nodes {
		if n := &v.Body.Nodes[i]; !n.Disabled {
			n.Vel = n.Vel.Add(dv)
		}
	}
}
