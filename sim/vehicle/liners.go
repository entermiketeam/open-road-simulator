package vehicle

import (
	"math"

	. "openroad/sim/mathx"
	"openroad/sim/softbody"
)

// Wheel-arch liners (inner fender liners).
//
// Each wheel arch carries a liner: a curved plastic shell over the tyre,
// made of its own nodes and beams like every other bolt-on part, held to
// the arch structure by plastic clips (breakable mount beams). Its beams
// yield (the plastic stays dented) and tear when stretched too far, so a
// liner can crack; the connectivity check (Vehicle.splitCheck) then sheds
// a cracked-off piece, or the whole liner once its clips are gone, as an
// independent loose body, exactly like a lost bumper or mirror.
//
// Liners interact with the rest of the car physically:
//   - they ride on the arch structure, so a crushed fender or bent rail
//     pushes them into the wheel;
//   - the tyre is a solid for them (Wheel.linerContact): liner nodes that
//     end up inside the tyre are pushed out and dragged round by the tread,
//     and the tyre feels the reaction (load on the suspension, a braking
//     torque from the friction). A dented or hanging liner rubs, gets torn
//     and can be ripped out by the spinning wheel;
//   - the liner is shaped to clear the tyre over its whole suspension
//     travel, so normal driving never touches it; a corner whose suspension
//     has collapsed lets the wheel ride up past its bump stop into the
//     liner;
//   - liner nodes collide with the ground and obstacles, so a liner hanging
//     down scrapes and is torn away by the road.

// linerBuild records each arch's liner for the wheels.
type linerBuild struct {
	nodes map[[2]int][]int32 // (axle, side) -> liner nodes
}

var linerParts = [2][2]Part{{PartLinerFL, PartLinerFR}, {PartLinerRL, PartLinerRR}}

// liners builds the four (or, over a single centre wheel, one) arch liners.
func (bb *BodyBuild) liners(def *Def) {
	sh := bb.shape
	b := bb.Body
	k := def.Strength
	bb.Liner = &linerBuild{nodes: map[[2]int][]int32{}}
	for axle, ad := range []*AxleDef{&def.Front, &def.Rear} {
		ax := sh.Wheelbase / 2
		if axle == 1 {
			ax = -ax
		}
		R, W := ad.Radius, ad.Width
		single := ad.HalfTrack < W // one centre wheel (built as a pair): one liner over both
		bump := ad.Travel * (1 - ad.StaticFrac)
		hubZ := R - 0.01
		// Horizontal and vertical semi-axes: clear of the tyre at full bump,
		// inside the arch opening and under the bodywork.
		a := math.Min(R+0.07, bb.archHalf+0.02)
		if sh.HighBody {
			a = R + 0.07
		}
		// The crown may tuck up under the hood / deck panel (it sits ~5 cm
		// above the wing's top edge), keeping clear of the tyre at full bump.
		room := bb.topAt(ax) + 0.035 - hubZ
		bz := math.Max(R+0.02, math.Min(R+bump+0.035, room))
		mass := 1.4 + 8*R*W
		for side := 0; side < 2; side++ {
			if single && side == 1 {
				bb.Liner.nodes[[2]int{axle, 1}] = bb.Liner.nodes[[2]int{axle, 0}]
				continue
			}
			out := 1.0 - 2*float64(side) // outward (+y on the left)
			centre := out * ad.HalfTrack
			yIn := centre - out*(W/2+0.05)
			yOut := centre + out*(W/2+0.04)
			if single {
				yIn, yOut = -(ad.HalfTrack + W/2 + 0.05), ad.HalfTrack+W/2+0.05
				out = 1
			}
			if lim := 0.9 * bb.hwAt(ax); math.Abs(yOut) > lim && !sh.HighBody { // under the hood's edge
				yOut = math.Copysign(math.Max(lim, math.Abs(centre)+W/2+0.01), yOut)
			}
			if lim := bb.hwAt(ax) - 0.01; math.Abs(yOut) > lim {
				yOut = math.Copysign(lim, yOut)
			}
			part := linerParts[axle][side]
			const n = 6
			m := mass / (2 * n)
			var in, outer []int32
			for i := 0; i < n; i++ {
				th := deg(15) + float64(i)*deg(150)/float64(n-1)
				x, z := ax+a*math.Cos(th), hubZ+bz*math.Sin(th)
				in = append(in, bb.addPartNode(V(x, yIn, z), m, 0.03, part))
				outer = append(outer, bb.addPartNode(V(x, yOut, z), m, 0.03, part))
			}
			all := append(append([]int32{}, in...), outer...)
			// Moulded plastic: soft, yields and stays dented, cracks when
			// stretched more than ~12%.
			spec := softbody.BeamSpec{K: math.Min(1e5, m*3.5e5), C: m * 40, Deform: 140 * k, Hardening: 2, BreakStrain: 0.12}
			beam := func(p, q int32) { b.AddBeam(p, q, spec, int(part)) }
			for i := 0; i < n; i++ {
				beam(in[i], outer[i])
				if i+1 < n {
					beam(in[i], in[i+1])
					beam(outer[i], outer[i+1])
					beam(in[i], outer[i+1])
					beam(outer[i], in[i+1])
				}
				if i+2 < n { // stiffens the curve against flattening
					beam(in[i], in[i+2])
					beam(outer[i], outer[i+2])
				}
			}
			// Skin: black plastic, facing the tyre.
			hub := V(ax, centre, hubZ)
			for i := 0; i+1 < n; i++ {
				for _, t := range [][3]int32{{in[i], in[i+1], outer[i+1]}, {in[i], outer[i+1], outer[i]}} {
					b.AddTri(t[0], t[1], t[2], int(part), MatTrim)
					orientLast(b, hub.Add(V(0, 0, 3)))
				}
			}
			bb.newGroup(part, all)
			bb.Liner.nodes[[2]int{axle, side}] = all
			// Clips along the outer edge and the crown, into the arch.
			var arch []int32
			for i := range bb.sts {
				st := &bb.sts[i]
				if math.Abs(st.x-ax) > a+0.3 {
					continue
				}
				sides := []int{side}
				if single {
					sides = []int{0, 1}
				}
				for _, sd := range sides {
					arch = append(arch, st.F[sd], st.M[sd], st.T[sd])
				}
			}
			clips := append(append([]int32{}, outer...), in[0], in[n/2-1], in[n/2], in[n-1]) // outer edge, crown, both ends
			bb.mount(part, clips, arch, 260, k)
		}
	}
}

// linerContact makes the tyre a solid for the liner of its arch: liner
// nodes inside the tyre's cylinder are pushed out radially and dragged by
// the tread; the reactions go to the wheel (radial load into the
// suspension, friction as a torque on the wheel). It returns the torque on
// the wheel about its axle.
func (w *Wheel) linerContact(b *softbody.Body) float64 {
	if w.Detached || len(w.liner) == 0 {
		w.linerAx = 0
		return 0
	}
	d := w.Def
	axis := w.Rot.Rotate(V(0, 1, 0))
	up := w.frame.Dir(V(0, 0, 1))
	hub := w.HubPos
	vHub := w.frame.VelocityAt(hub).Add(up.Scale(w.VAx - w.frame.VelocityAt(hub).Dot(up)))
	torque, axial := 0.0, 0.0
	var side Vec3
	for _, i := range w.liner {
		nd := &b.Nodes[i]
		if nd.Disabled {
			continue
		}
		rel := nd.Pos.Sub(hub)
		along := rel.Dot(axis)
		if math.Abs(along) > d.Width/2+nd.Radius {
			continue
		}
		rad := rel.Sub(axis.Scale(along))
		r := rad.Len()
		pen := d.Radius + nd.Radius - r
		if pen <= 0 || r < 1e-6 {
			continue
		}
		pen = math.Min(pen, 0.08) // deep overlaps resolve over several steps
		nrm := rad.Scale(1 / r)
		// Tread surface velocity at the contact point.
		vs := vHub.Add(axis.Cross(nrm.Scale(d.Radius)).Scale(w.Omega))
		vr := nd.Vel.Sub(vs)
		vn := vr.Dot(nrm)
		// The tyre is stiff next to a plastic liner: it displaces the liner
		// rather than sinking into it.
		kc := math.Min(2e5, nd.Mass*1e6)
		fn := kc*pen - nd.Mass*80*vn
		if fn <= 0 {
			continue
		}
		fn = math.Min(fn, nd.Mass*300*9.81) // never fling a light piece out (as body contact, 300 g)
		f := nrm.Scale(fn)
		vt := vr.Sub(nrm.Scale(vn))
		if l := vt.Len(); l > 1e-6 {
			ft := math.Min(0.7*fn, nd.Mass*400*l) // rubber on plastic
			f = f.Sub(vt.Scale(ft / l))
		}
		nd.Force = nd.Force.Add(f)
		// Reaction on the tyre at the contact point.
		react := f.Scale(-1)
		torque += nrm.Scale(d.Radius).Cross(react).Dot(axis)
		axial += react.Dot(up)
		side = side.Add(react.Sub(up.Scale(react.Dot(up))))
	}
	w.linerAx = axial
	if side.LenSq() > 0 {
		w.frame.ApplyForce(b, hub, side)
	}
	return torque
}
