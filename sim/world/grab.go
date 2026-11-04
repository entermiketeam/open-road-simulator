package world

import (
	"math"
	"sort"

	. "openroad/sim/mathx"
	"openroad/sim/softbody"
	"openroad/sim/vehicle"
)

// Interaction (grab) system. A grab never moves anything directly: it
// applies forces every substep, so grabbed objects keep their mass,
// inertia and collisions, swing about the grab point and can be torn
// apart by pulling hard enough.

// Grab kinds.
const (
	GrabVehicle = "vehicle" // whole vehicle, through its body frame
	GrabPart    = "part"    // a bolted part still on a vehicle
	GrabWheel   = "wheel"   // a wheel still on a vehicle
	GrabDebris  = "debris"  // a detached part / wheel
	GrabDummy   = "dummy"   // a crash test dummy, by one limb
)

// Grab is the active interaction.
type Grab struct {
	Kind     string  `json:"kind"`
	ID       int32   `json:"id"`
	Node     int32   `json:"node"`  // grabbed node (vehicle, debris or dummy index)
	Wheel    int     `json:"wheel"` // for GrabWheel
	Label    string  `json:"label"`
	Mass     float64 `json:"mass"`
	Force    float64 `json:"force"` // current applied force (N), for the HUD
	Target   Vec3    `json:"-"`
	Spin     float64 `json:"-"` // -1..1 yaw torque input
	Strength float64 `json:"strength"`

	partNodes []int32
	partRest  Vec3 // grabbed point in vehicle rest coordinates
	// The part's seat is measured against three body nodes next to it
	// (seatTri), so it follows the local body as it bends or sags; seatLoc
	// is the grabbed point in their frame.
	seatTri [3]int32
	seatLoc Vec3
	seatOK  bool
	frame   *softbody.Frame // debris frame (built lazily)
}

// GrabRequest selects what to grab.
type GrabRequest struct {
	Kind  string // vehicle | debris | dummy
	ID    int32
	Node  int32 // nearest node to the cursor (-1 for wheels)
	Wheel int   // wheel index, or -1
	Whole bool  // force whole-vehicle grab even on a bolted part
}

// StartGrab begins an interaction. strength scales pull force (1 = default).
func (w *World) StartGrab(r GrabRequest, target Vec3, strength float64) (*Grab, bool) {
	w.mu.Lock()
	defer w.mu.Unlock()
	g := &Grab{ID: r.ID, Node: r.Node, Wheel: r.Wheel, Target: target, Strength: Clamp(strength, 0.1, 10)}
	// DefaultStrength rips off any bolted part; lower it for gentle handling.
	switch r.Kind {
	case GrabVehicle:
		v := w.find(r.ID)
		if v == nil {
			return nil, false
		}
		switch {
		case r.Wheel >= 0:
			if _, ok := v.WheelHub(r.Wheel); !ok {
				return nil, false
			}
			g.Kind, g.Label, g.Mass = GrabWheel, [4]string{"wheel FL", "wheel FR", "wheel RL", "wheel RR"}[r.Wheel%4], v.Def.Front.WheelMass
		case r.Node < 0 || int(r.Node) >= len(v.Body.Nodes) || v.Body.Nodes[r.Node].Disabled:
			return nil, false
		default:
			if nodes, label, ok := v.PartAt(r.Node); ok && !r.Whole {
				g.Kind, g.Label, g.partNodes = GrabPart, label, nodes
				for _, n := range nodes {
					g.Mass += v.Body.Nodes[n].Mass
				}
				// Measure the pull from the grabbed point's own seat, so grabbing the
				// end of a long bumper doesn't pre-load it. The seat is where the
				// point sits now in the vehicle frame (not its undeformed rest
				// position): a long truck frame sags under its own weight and a
				// bent car is bent, and neither should pre-load the part.
				v.Frame.Update(v.Body)
				g.partRest = v.Frame.Q.Conj().Rotate(v.Body.Nodes[r.Node].Pos.Sub(v.Frame.C)).Add(v.Frame.RestC)
				g.seatTri, g.seatOK = seatNodes(v, nodes, r.Node)
				if g.seatOK {
					o, ex, ey, ez := triFrame(v.Body, g.seatTri)
					d := v.Body.Nodes[r.Node].Pos.Sub(o)
					g.seatLoc = V(d.Dot(ex), d.Dot(ey), d.Dot(ez))
				}
			} else {
				g.Kind, g.Label, g.Mass = GrabVehicle, v.Def.Name, v.Body.TotalMass()
			}
		}
	case GrabDebris:
		d := w.findDebris(r.ID)
		if d == nil || r.Node < 0 || int(r.Node) >= len(d.Body.Nodes) {
			return nil, false
		}
		g.Kind, g.Label, g.Mass = GrabDebris, d.Name, d.Body.TotalMass()
		d.asleep = false
	case GrabDummy:
		d := w.findDummy(r.ID)
		if d == nil || r.Node < 0 || int(r.Node) >= len(d.Body.Nodes) {
			return nil, false
		}
		g.Kind, g.Label, g.Mass = GrabDummy, "crash test dummy", d.Body.TotalMass()
		d.asleep = false
	default:
		return nil, false
	}
	w.grab = g
	return g, true
}

// UpdateGrab moves the target point and sets the spin input.
func (w *World) UpdateGrab(target Vec3, spin, strength float64) {
	w.mu.Lock()
	defer w.mu.Unlock()
	if w.grab != nil {
		w.grab.Target, w.grab.Spin = target, Clamp(spin, -1, 1)
		if strength > 0 {
			w.grab.Strength = Clamp(strength, 0.1, 10)
		}
	}
}

// EndGrab releases the object; physics simply carries on.
func (w *World) EndGrab() {
	w.mu.Lock()
	w.grab = nil
	w.mu.Unlock()
}

// CurrentGrab returns a copy of the active grab (nil if none).
func (w *World) CurrentGrab() *Grab {
	w.mu.Lock()
	defer w.mu.Unlock()
	if w.grab == nil {
		return nil
	}
	c := *w.grab
	return &c
}

func (w *World) findDebris(id int32) *Debris {
	for _, d := range w.debris {
		if d.ID == id {
			return d
		}
	}
	return nil
}

func (w *World) findDummy(id int32) *Dummy {
	for _, d := range w.dummies {
		if d.ID == id {
			return d
		}
	}
	return nil
}

// grabTarget reports whether item it is the grabbed object.
func (g *Grab) matches(it *item) bool {
	switch g.Kind {
	case GrabVehicle, GrabPart, GrabWheel:
		return it.veh != nil && it.veh.ID == g.ID
	case GrabDebris:
		return it.deb != nil && it.deb.ID == g.ID
	case GrabDummy:
		return it.dum != nil && it.dum.ID == g.ID
	}
	return false
}

// Spring tuning: whole-object grabs behave like a critically-ish damped
// spring with natural frequency omega; force is capped relative to weight
// (times strength) so a grab can lift and swing anything but never fling
// it absurdly or destabilise the solver.
const (
	grabOmega   = 5.0
	grabZeta    = 0.6
	grabMaxG    = 4.0   // whole-object force cap: strength × 4 g × mass
	partK       = 6e4   // N/m per unit strength, bolted parts
	partMaxF    = 1.2e5 // N per unit strength, bolted parts
	seatSlack   = 0.015 // m of offset that does not pull on a part
	dummyK      = 4000  // N/m, dragging a dummy by a limb
	dummyMaxF   = 3500  // N
	spinTorqueG = 3.0   // yaw angular acceleration authority (rad/s²)
)

// applyGrab adds the grab forces for one substep.
func (w *World) applyGrab(g *Grab, it *item, dt float64) {
	b := it.body
	grav := w.Gravity
	switch g.Kind {
	case GrabVehicle:
		v := it.veh
		p := b.Nodes[g.Node].Pos
		if b.Nodes[g.Node].Disabled { // the grabbed node left with a part
			p = v.Frame.C
		}
		m := b.TotalMass()
		vel := v.Frame.VelocityAt(p)
		f := wholeForce(m, p, vel, g.Target, grav, g.Strength)
		v.Frame.ApplyForce(b, p, f)
		g.Force = f.Len()
		{ // yaw spin input and mild yaw damping while held
			I := v.Inertia()
			applyYaw(v.Frame, b, I.Z, g.Spin)
		}
	case GrabPart:
		// The pull grows with how far the hand is from where the part sits
		// on the car (its rest position carried by the vehicle frame), so
		// a part that bends towards the hand keeps being pulled. That pull
		// loads the part's fasteners (shear), while the part itself is
		// accelerated by at most ~300 g so it can't be catapulted. The
		// reaction acts on the rest of the vehicle, like prying with
		// pliers, so the whole car isn't simply dragged along.
		v := it.veh
		var c, vc Vec3
		m := 0.0
		for _, n := range g.partNodes {
			nd := &b.Nodes[n]
			if nd.Disabled {
				continue
			}
			c = c.MulAdd(nd.Pos, nd.Mass)
			vc = vc.MulAdd(nd.Vel, nd.Mass)
			m += nd.Mass
		}
		if m == 0 {
			return
		}
		c, vc = c.Scale(1/m), vc.Scale(1/m)
		seat := v.Frame.ToWorld(g.partRest)
		if g.seatOK && !b.Nodes[g.seatTri[0]].Disabled && !b.Nodes[g.seatTri[1]].Disabled && !b.Nodes[g.seatTri[2]].Disabled {
			o, ex, ey, ez := triFrame(b, g.seatTri)
			seat = o.Add(ex.Scale(g.seatLoc.X)).Add(ey.Scale(g.seatLoc.Y)).Add(ez.Scale(g.seatLoc.Z))
		}
		// A hand held still doesn't pull: offsets under seatSlack (the body
		// settling or flexing) are ignored.
		off := g.Target.Sub(seat)
		if l := off.Len(); l > seatSlack {
			off = off.Scale((l - seatSlack) / l)
		} else {
			off = Vec3{}
		}
		pull := off.Scale(partK * g.Strength)
		if l := pull.Len(); l > partMaxF*g.Strength {
			pull = pull.Scale(partMaxF * g.Strength / l)
		}
		rel := vc.Sub(v.Frame.VelocityAt(c))
		f := pull.Sub(rel.Scale(math.Min(2*math.Sqrt(partK*g.Strength*m), 0.5*m/dt)))
		if l, max := f.Len(), m*3000; l > max {
			f = f.Scale(max / l)
		}
		g.Force = pull.Len()
		for _, n := range g.partNodes {
			nd := &b.Nodes[n]
			if nd.Disabled {
				continue
			}
			share := nd.Mass / m
			nd.Force = nd.Force.MulAdd(f, share)
			nd.ContactF += g.Force * share
		}
		v.Frame.ApplyForce(b, v.Frame.C, f.Neg())
	case GrabWheel:
		v := it.veh
		hub, ok := v.WheelHub(g.Wheel)
		if !ok {
			return
		}
		k := partK * g.Strength
		f := g.Target.Sub(hub).Scale(k).Sub(v.Frame.VelocityAt(hub).Scale(2 * math.Sqrt(k*400)))
		if l := f.Len(); l > partMaxF*g.Strength {
			f = f.Scale(partMaxF * g.Strength / l)
		}
		v.PullWheel(g.Wheel, f, dt)
		g.Force = f.Len()
	case GrabDebris:
		// A loose piece is held by the grabbed point: the hand force acts on
		// that node and the rest of the piece hangs and swings from it
		// through its own beams (mass, inertia and flexibility intact).
		nd := &b.Nodes[g.Node]
		m := b.TotalMass()
		f := wholeForce(m, nd.Pos, nd.Vel, g.Target, grav, g.Strength)
		nd.Force = nd.Force.Add(f)
		g.Force = f.Len()
		if g.Spin != 0 {
			if g.frame == nil {
				var idx []int32
				for i := range b.Nodes {
					idx = append(idx, int32(i))
				}
				g.frame = softbody.NewFrame(b, idx)
			}
			g.frame.Update(b)
			applyYaw(g.frame, b, inertiaOf(b), g.Spin)
		}
	case GrabDummy:
		nd := &b.Nodes[g.Node]
		f := g.Target.Sub(nd.Pos).Scale(dummyK).Sub(nd.Vel.Scale(math.Min(600, 0.5*nd.Mass/dt)))
		if l := f.Len(); l > dummyMaxF {
			f = f.Scale(dummyMaxF / l)
		}
		nd.Force = nd.Force.Add(f)
		g.Force = f.Len()
	}
}

// wholeForce is the spring-damper force pulling point p of an object of
// mass m towards the target, plus weight compensation, capped.
func wholeForce(m float64, p, vel, target, grav Vec3, strength float64) Vec3 {
	a := target.Sub(p).Scale(grabOmega * grabOmega).Sub(vel.Scale(2 * grabZeta * grabOmega)).Sub(grav)
	f := a.Scale(m)
	if l, max := f.Len(), m*9.81*grabMaxG*strength; l > max {
		f = f.Scale(max / l)
	}
	return f
}

// applyYaw spins the grabbed object about the vertical (and damps yaw a
// little so it doesn't spin forever while held).
func applyYaw(fr *softbody.Frame, b *softbody.Body, izz, spin float64) {
	wz := fr.W.Z
	tau := izz * (spin*spinTorqueG - 0.8*wz)
	if math.Abs(tau) < 1e-6 {
		return
	}
	u := fr.Dir(V(1, 0, 0))
	u.Z = 0
	if u.Len() < 1e-3 {
		u = V(1, 0, 0)
	}
	u = u.Norm()
	const r = 0.5
	f := V(0, 0, 1).Cross(u).Scale(tau / (2 * r))
	fr.ApplyForce(b, fr.C.Add(u.Scale(r)), f)
	fr.ApplyForce(b, fr.C.Sub(u.Scale(r)), f.Neg())
}

func inertiaOf(b *softbody.Body) float64 {
	c := b.CenterOfMass()
	I := 0.0
	for _, n := range b.Nodes {
		d := n.Pos.Sub(c)
		I += n.Mass * (d.X*d.X + d.Y*d.Y)
	}
	return math.Max(I, 0.01)
}

// retargetGrab follows a grabbed part or wheel when it detaches: the grab
// continues on the new debris piece. Called after collecting debris.
func (w *World) retargetGrab(v *vehicle.Vehicle, d *Debris, wheelName string) {
	g := w.grab
	if g == nil || g.ID != v.ID {
		return
	}
	defer func() {
		if w.grab != nil && w.grab.Kind == GrabDebris && w.grab.ID == d.ID {
			// The hand pulls the piece free: it doesn't shoot away.
			for i := range d.Body.Nodes {
				n := &d.Body.Nodes[i]
				if l := n.Vel.Len(); l > 6 {
					n.Vel = n.Vel.Scale(6 / l)
				}
			}
			d.separated = false
		}
	}()
	switch g.Kind {
	case GrabPart, GrabVehicle:
		for i, o := range d.Orig {
			if o == g.Node {
				w.grab = &Grab{Kind: GrabDebris, ID: d.ID, Node: int32(i), Label: d.Name, Mass: d.Body.TotalMass(),
					Target: g.Target, Strength: g.Strength}
				return
			}
		}
	case GrabWheel:
		if d.Wheel != nil && d.Name == wheelName {
			w.grab = &Grab{Kind: GrabDebris, ID: d.ID, Node: 0, Label: d.Name, Mass: d.Body.TotalMass(),
				Target: g.Target, Strength: g.Strength}
		}
	}
}

// DefaultStrength is the default pull strength multiplier.
const DefaultStrength = 4.0

// seatNodes picks three body nodes (not of the grabbed part) nearest the
// grabbed node that form a proper triangle.
func seatNodes(v *vehicle.Vehicle, part []int32, at int32) ([3]int32, bool) {
	in := map[int32]bool{}
	for _, n := range part {
		in[n] = true
	}
	p := v.Body.Nodes[at].Pos
	type cand struct {
		i int32
		d float64
	}
	var cs []cand
	for i := range v.Body.Nodes {
		n := &v.Body.Nodes[i]
		if in[int32(i)] || n.Disabled || !n.Collide {
			continue
		}
		if _, _, bolted := v.PartAt(int32(i)); bolted {
			continue // other bolted parts (doors, lamps) move on their own
		}
		cs = append(cs, cand{int32(i), n.Pos.Dist(p)})
	}
	sort.Slice(cs, func(a, b int) bool { return cs[a].d < cs[b].d })
	for a := 0; a < len(cs) && a < 8; a++ {
		for b := a + 1; b < len(cs) && b < 8; b++ {
			for c := b + 1; c < len(cs) && c < 10; c++ {
				t := [3]int32{cs[a].i, cs[b].i, cs[c].i}
				pa, pb, pc := v.Body.Nodes[t[0]].Pos, v.Body.Nodes[t[1]].Pos, v.Body.Nodes[t[2]].Pos
				if pb.Sub(pa).Cross(pc.Sub(pa)).Len() > 0.02 {
					return t, true
				}
			}
		}
	}
	return [3]int32{}, false
}

// triFrame is an orthonormal frame on three nodes.
func triFrame(b *softbody.Body, t [3]int32) (Vec3, Vec3, Vec3, Vec3) {
	o := b.Nodes[t[0]].Pos
	ex := b.Nodes[t[1]].Pos.Sub(o).Norm()
	ez := ex.Cross(b.Nodes[t[2]].Pos.Sub(o)).Norm()
	return o, ex, ez.Cross(ex), ez
}
