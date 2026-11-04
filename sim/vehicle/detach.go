package vehicle

import (
	"math"

	"openroad/sim/env"
	. "openroad/sim/mathx"
	"openroad/sim/softbody"
)

// DetachedPiece is a part that has physically separated from a vehicle.
// It becomes an independent body owned by the world (debris).
type DetachedPiece struct {
	Body  *softbody.Body
	Orig  []int32 // original vehicle node index of each piece node
	Name  string  // dominant part, e.g. "door_fl", "front_bumper", "wheel_rr"
	Wheel *WheelPiece
}

// WheelPiece describes a wheel that came off, for rendering.
type WheelPiece struct {
	Radius, Width float64
	Rim           [3]float32
	Spokes        int
}

// Fastener shock loading. When a bolt-on part is struck, the contact stops
// its nodes within a substep; the force that takes (m·Δv/dt, plus contact
// forces from other bodies) has to be carried by the part's fasteners. If
// it exceeds their combined strength the fasteners shear and the part
// comes free. (Position-based contacts never show up as beam forces, so
// this is how impact loads reach the mounts.)

// partShock accumulates the peak contact load on every bolted assembly.
func (v *Vehicle) partShock(dt float64) {
	if v.shockPeak == nil {
		v.shockPeak = make([]float64, len(v.build.groups))
	}
	for gi := range v.build.groups {
		f := 0.0
		for _, i := range v.build.groups[gi].nodes {
			n := &v.Body.Nodes[i]
			f += n.Impulse/dt + n.ContactF
		}
		if f > v.shockPeak[gi] {
			v.shockPeak[gi] = f
		}
	}
}

// shearFasteners breaks the mounts of assemblies whose peak load exceeded
// the strength of their remaining fasteners.
func (v *Vehicle) shearFasteners() {
	for gi, peak := range v.shockPeak {
		capacity := 0.0
		beams := v.build.groups[gi].mounts
		for _, id := range beams {
			if bm := &v.Body.Beams[id]; !bm.Broken {
				capacity += bm.BreakForce
			}
		}
		if capacity > 0 && peak > capacity {
			brk := func(bm *softbody.Beam) {
				if !bm.Broken {
					bm.Broken = true
					v.Body.PartBroken[bm.Part]++
					v.Body.BrokenCount++
				}
			}
			for _, id := range beams {
				brk(&v.Body.Beams[id])
			}
			// Bolts of other parts anchored in this one tear out with it
			// (a bumper ripped off takes the hatch latch's anchors along).
			in := map[int32]bool{}
			for _, n := range v.build.groups[gi].nodes {
				in[n] = true
			}
			for i := range v.Body.Beams {
				bm := &v.Body.Beams[i]
				if bm.BreakForce > 0 && (in[bm.A] != in[bm.B]) {
					brk(bm)
				}
			}
		}
		v.shockPeak[gi] = 0
	}
}

// TakeDetached returns pieces that separated since the last call.
func (v *Vehicle) TakeDetached() []DetachedPiece {
	d := v.detached
	v.detached = nil
	return d
}

// splitCheck finds pieces no longer connected to the chassis and turns
// them into independent bodies. It only runs when beams have broken.
func (v *Vehicle) splitCheck() {
	b := v.Body
	if b.BrokenCount == v.lastBroken {
		return
	}
	v.lastBroken = b.BrokenCount
	label, n := b.Components()
	if n <= 1 {
		return
	}
	// The chassis is the component holding most of the reference structure.
	count := map[int32]int{}
	for _, r := range v.build.RefNodes {
		if l := label[r]; l >= 0 {
			count[l]++
		}
	}
	main, best := int32(-1), -1
	for l, c := range count {
		if c > best {
			main, best = l, c
		}
	}
	groups := map[int32][]int32{}
	for i, l := range label {
		if l >= 0 && l != main {
			groups[l] = append(groups[l], int32(i))
		}
	}
	for _, idx := range groups {
		piece, orig := b.Extract(idx)
		if !v.visible(orig) {
			continue // e.g. a lone torn-off node: nothing to see or hit
		}
		votes := map[int]float64{}
		for _, nd := range piece.Nodes {
			votes[nd.Part] += nd.Mass
		}
		bestPart, bm := 0, -1.0
		for p, m := range votes {
			if m > bm {
				bestPart, bm = p, m
			}
		}
		name := Part(bestPart).String()
		for _, o := range orig { // prefer the assembly's own label (e.g. "bull_bar")
			if g, ok := v.build.nodeGroup[o]; ok && Part(bestPart) == v.build.groups[g].part {
				name = v.build.groups[g].label
				break
			}
		}
		v.detached = append(v.detached, DetachedPiece{Body: piece, Orig: orig, Name: name})
	}
	v.Frame.DropDisabled(b)
	for i, w := range v.Wheels {
		if !w.Detached && !w.frame.DropDisabled(b) {
			v.detachWheel(i) // the suspension mount itself was torn away
		}
	}
	for _, e := range v.build.Engine {
		if b.Nodes[e].Disabled {
			v.PT.Engine.Health = 0 // engine torn out of its mounts
		}
	}
}

// visible reports whether a piece has any skin triangle or decor item.
func (v *Vehicle) visible(orig []int32) bool {
	in := map[int32]bool{}
	for _, i := range orig {
		in[i] = true
	}
	for _, t := range v.Body.Tris {
		if in[t.A] && in[t.B] && in[t.C] {
			return true
		}
	}
	for _, a := range v.build.Anchors {
		if in[a[0]] && in[a[1]] && in[a[2]] {
			return true
		}
	}
	return false
}

// detachWheel turns a wheel into an independent rolling body.
func (v *Vehicle) detachWheel(i int) {
	w := v.Wheels[i]
	if w.Detached {
		return
	}
	w.Detached = true
	w.Contact = false
	d := w.Def
	axle := w.Rot.Rotate(V(0, 1, 0))
	fwd := w.Rot.Rotate(V(1, 0, 0))
	up := fwd.Cross(axle).Neg().Norm()
	vel := v.Frame.VelocityAt(w.HubPos)
	body := WheelBody(w.HubPos, axle, fwd, up, d.Radius, d.Width, d.WheelMass*0.7, vel, w.Omega)
	names := [2][2]string{{"wheel_fl", "wheel_fr"}, {"wheel_rl", "wheel_rr"}}
	v.detached = append(v.detached, DetachedPiece{Body: body, Name: names[w.Axle][w.Side],
		Wheel: &WheelPiece{Radius: d.Radius, Width: d.Width, Rim: v.Def.Look.RimColor, Spokes: v.Def.Look.Spokes}})
}

// WheelBody builds a free wheel: two hub nodes on the axle and a ring of
// tread nodes, braced so it rolls and bounces like a rigid tyre.
func WheelBody(hub, axle, fwd, up Vec3, r, width, mass float64, vel Vec3, omega float64) *softbody.Body {
	const ring = 12
	b := softbody.NewBody(int(NumParts))
	hubMass, treadMass := mass*0.2, mass*0.6/ring
	h0 := b.AddNode(hub.Add(axle.Scale(width/2)), hubMass, 0.05, 0)
	h1 := b.AddNode(hub.Sub(axle.Scale(width/2)), hubMass, 0.05, 0)
	var t []int32
	for k := 0; k < ring; k++ {
		a := float64(k) / ring * 2 * math.Pi
		p := hub.Add(fwd.Scale(r * math.Cos(a))).Add(up.Scale(r * math.Sin(a)))
		id := b.AddNode(p, treadMass, 0.06, 0)
		b.Nodes[id].Friction = 1.6 // rubber
		t = append(t, id)
	}
	k := math.Min(5e5, treadMass*6e5)
	spec := softbody.BeamSpec{K: k, C: 500}
	b.AddBeam(h0, h1, spec, 0)
	for i := range t {
		b.AddBeam(t[i], t[(i+1)%ring], spec, 0)
		b.AddBeam(t[i], t[(i+3)%ring], spec, 0)
		b.AddBeam(t[i], h0, spec, 0)
		b.AddBeam(t[i], h1, spec, 0)
	}
	w := axle.Scale(omega) // spin about the axle
	for i := range b.Nodes {
		n := &b.Nodes[i]
		n.Vel = vel.Add(w.Cross(n.Pos.Sub(hub)))
		n.Rest = n.Pos
	}
	b.UpdateAABB()
	return b
}

// applyWater adds buoyancy and drag in rivers and ponds, and drowns the
// engine if its intake goes under.
func (v *Vehicle) applyWater(e *env.Environment, g Vec3) {
	if e.Water == nil {
		return
	}
	v.Body.ApplyFluid(e.WaterLevel, e.WaterMax, 0.75, 1.5, g)
	if v.steps%40 == 0 {
		for _, n := range v.build.Engine {
			p := v.Body.Nodes[n].Pos
			if h, ok := e.WaterLevel(p.X, p.Y); ok && p.Z+0.25 < h {
				v.PT.Engine.Health = 0 // hydrolocked
			}
		}
	}
}
