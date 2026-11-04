package vehicle

import (
	"math"

	"openroad/sim/env"
	. "openroad/sim/mathx"
)

// Towing hardware.
//
// A truck carries a tow hitch: one node behind the frame, braced by frame
// beams to the two stations ahead of the rear bumper (not to the bumper, so
// the hitch stays when the bumper is torn off). A trailer carries a coupling
// eye at the tip of an A-frame drawbar, braced the same way to its front
// stations. The world joins the two nodes with a ball joint while coupled
// (world/hitch.go). Neither node collides: they sit on top of each other.
//
// Uncoupled, a trailer rests on its jockey wheel: a support force under the
// coupling eye that holds it at its ride height, with the trailer's
// parking brake on.

const (
	hitchNodeMass    = 30.0
	couplingNodeMass = 25.0
	standK           = 3e5  // jockey wheel stiffness (N/m)
	standC           = 6e3  // its damping (N·s/m)
	standDrag        = 4e3  // resistance to sliding the jockey wheel (N·s/m)
	standLift        = 0.04 // the eye rests this much above its ride height
)

// HitchNode returns the tow hitch node, or -1 if the vehicle has none.
func (v *Vehicle) HitchNode() int32 { return v.build.Hitch }

// CouplingNode returns a trailer's coupling-eye node, or -1.
func (v *Vehicle) CouplingNode() int32 { return v.build.Coupling }

// BrakeDemand is the driver's brake pedal as the brakes see it (after the
// arcade-reverse pedal swap): what a coupled trailer's brakes follow.
func (v *Vehicle) BrakeDemand() float64 { return v.effectiveInputs().Brake }

// towGear adds the hitch (trucks) or the drawbar and coupling eye
// (trailers).
func (bb *BodyBuild) towGear(def *Def) {
	bb.Hitch, bb.Coupling = -1, -1
	if def.Category == CategoryTruck || def.Category == CategoryTrailer {
		bb.truckChassis(def)
	}
	b := bb.Body
	sh := bb.shape
	last := len(bb.sts) - 1
	brace := func(n int32, stations ...int) {
		for _, si := range stations {
			s := &bb.sts[si]
			for sd := 0; sd < 2; sd++ {
				b.AddBeam(n, s.F[sd], bb.st.Frame, int(PartFrame))
			}
			if si == stations[0] {
				for sd := 0; sd < 2; sd++ {
					b.AddBeam(n, s.T[sd], bb.st.Frame, int(PartFrame))
				}
			}
		}
	}
	switch def.Category {
	case CategoryTruck:
		p := V(bb.xr-0.22, 0, sh.FloorZ-0.14)
		h := bb.addPartNode(p, hitchNodeMass, 0.05, PartFrame)
		b.Nodes[h].Collide, b.Nodes[h].NoVolume = false, true
		brace(h, 1, 2)
		bb.Hitch = h
		bb.hitchDecor(def, bb.anchor(h, bb.sts[1].F[0], bb.sts[1].F[1]), p)
	case CategoryTrailer:
		p := V(bb.xf+DrawbarLength, 0, sh.FloorZ+0.02)
		c := bb.addPartNode(p, couplingNodeMass, 0.05, PartFrame)
		b.Nodes[c].Collide, b.Nodes[c].NoVolume = false, true
		brace(c, last-1, last-2)
		bb.Coupling = c
		bb.drawbarDecor(def, bb.anchor(c, bb.sts[last-1].F[0], bb.sts[last-1].F[1]), p)
	}
}

// trailerStep runs a trailer's own controls: no engine or steering, the
// parking brake and jockey wheel while uncoupled.
func (v *Vehicle) trailerStep(dt float64, e *env.Environment) {
	v.PT.Automatic = false
	v.PT.Gear = 0
	v.Input.Throttle, v.Input.Steer, v.Input.Clutch = 0, 0, 0
	if v.Coupled {
		return
	}
	v.Input.Brake, v.Input.Handbrake = 0, 1
	c := v.build.Coupling
	if c < 0 {
		return
	}
	n := &v.Body.Nodes[c]
	if n.Disabled {
		return
	}
	g := e.Terrain.Height(n.Pos.X, n.Pos.Y)
	pen := n.Rest.Z + standLift - (n.Pos.Z - g)
	if pen <= 0 {
		return
	}
	up := math.Max(0, standK*pen-standC*n.Vel.Z)
	n.Force = n.Force.Add(V(-standDrag*n.Vel.X, -standDrag*n.Vel.Y, up))
}

// ---------------------------------------------------------------- decor --

// hitchDecor: a receiver bracket under the frame with a towing jaw.
func (bb *BodyBuild) hitchDecor(def *Def, a int, p Vec3) {
	k := bb.kit(a)
	steel := V3c(0.08, 0.08, 0.085)
	k.box(p.Add(V(0.3, 0, 0.06)), V(0.32, 0.09, 0.06), QuatIdent, steel, "")         // drawbar beam
	k.box(p.Add(V(0.58, 0, 0.1)), V(0.04, 0.55, 0.1), QuatIdent, steel, "")          // cross member
	k.box(p.Add(V(0.02, 0, 0.0)), V(0.07, 0.07, 0.07), QuatIdent, colBlack, "")      // jaw housing
	k.sphere(p, 0.045, V3c(0.6, 0.6, 0.62), "")                                      // ball
	k.cyl(p.Add(V(0.02, 0, 0.09)), V(0, 0, 1), 0.012, 0.05, V3c(0.8, 0.1, 0.05), "") // locking pin
	for _, y := range []float64{0.22, -0.22} {
		k.box(p.Add(V(0.12, y, 0.02)), V(0.025, 0.02, 0.02), QuatIdent, steel, "") // chain eyes
	}
	k.box(p.Add(V(0.2, 0.3, 0.04)), V(0.03, 0.04, 0.03), QuatIdent, colBlack, "") // trailer socket
}

// drawbarDecor: A-frame drawbar, coupling head, jockey wheel (tag
// "jockey": raised while coupled), safety chains and the light cable.
func (bb *BodyBuild) drawbarDecor(def *Def, a int, p Vec3) {
	k := bb.kit(a)
	l := def.Look
	frame := V3c(0.1, 0.1, 0.11)
	nose := &bb.sts[len(bb.sts)-1]
	for _, y := range []float64{1, -1} {
		pipe(k, p.Add(V(-0.12, 0, 0)), V(bb.xf-0.05, y*nose.hw*0.85, bb.shape.FloorZ+0.03), 0.04, frame)
	}
	pipe(k, p.Add(V(-0.12, 0, 0)), V(bb.xf-0.05, 0, bb.shape.FloorZ+0.03), 0.035, frame)
	k.box(p.Add(V(-0.06, 0, 0.0)), V(0.11, 0.06, 0.05), QuatIdent, l.Accent, "") // coupling head
	k.cyl(p.Add(V(-0.06, 0, 0.06)), V(1, 0, 0), 0.015, 0.08, colBlack, "")       // release handle
	k.cyl(p, V(0, 0, 1), 0.05, 0.04, V3c(0.25, 0.25, 0.27), "")                  // eye
	// Jockey wheel: post, clamp, crank and a small wheel.
	jx := p.X - 0.55
	jz := bb.shape.FloorZ
	post := V(jx, 0.12, (jz+0.28)/2)                                       // from the clamp down to the wheel fork
	k.box(V(jx, 0.12, jz+0.02), V(0.05, 0.05, 0.06), QuatIdent, frame, "") // clamp (stays)
	for _, d := range []*Decor{
		k.cyl(post, V(0, 0, 1), 0.03, (jz-0.12)/2, V3c(0.6, 0.6, 0.62), ""),
		k.cyl(V(jx, 0.12, jz+0.14), V(0, 1, 0), 0.008, 0.08, colBlack, ""),
		k.cyl(V(jx, 0.12, jz-bb.shape.FloorZ+0.1), V(0, 1, 0), 0.1, 0.03, colRubber, ""),
		k.cyl(V(jx, 0.12, jz-bb.shape.FloorZ+0.1), V(0, 1, 0), 0.05, 0.035, V3c(0.6, 0.6, 0.62), ""),
	} {
		d.animate("jockey", post, V(0, 0, 1))
	}
	for _, y := range []float64{0.2, -0.2} { // safety chains hanging in a loop
		pipe(k, p.Add(V(-0.3, y, -0.02)), p.Add(V(-0.05, y*0.4, -0.18)), 0.008, V3c(0.5, 0.5, 0.52))
		pipe(k, p.Add(V(-0.05, y*0.4, -0.18)), p.Add(V(0.02, y*0.3, -0.03)), 0.008, V3c(0.5, 0.5, 0.52))
	}
	pipe(k, p.Add(V(-0.9, -0.25, 0.02)), p.Add(V(-0.05, -0.1, 0.04)), 0.008, colBlack) // light cable
}

// Glide moves the whole vehicle rigidly (keeping any deformation) so its
// frame centre is at c heading along fwd, all nodes moving at speed along
// fwd, wheels turning to match. For distant traffic that is not being
// simulated (world kinematic vehicles); it is not physics.
func (v *Vehicle) Glide(c, fwd Vec3, speed, dt float64) {
	v.Frame.Update(v.Body)
	h := V(fwd.X, fwd.Y, 0)
	if h.Len() < 1e-6 {
		return
	}
	h = h.Norm()
	q := QuatFromYaw(math.Atan2(h.Y, h.X)).Mul(QuatFromAxisAngle(V(0, 1, 0), -math.Atan2(fwd.Z, math.Hypot(fwd.X, fwd.Y))))
	delta := q.Mul(v.Frame.Q.Conj())
	vel := fwd.Norm().Scale(speed)
	for i := range v.Body.Nodes {
		n := &v.Body.Nodes[i]
		if n.Disabled {
			continue
		}
		n.Pos = c.Add(delta.Rotate(n.Pos.Sub(v.Frame.C)))
		n.Vel = vel
	}
	v.Frame.Update(v.Body)
	for i, w := range v.Wheels {
		w.frame.Update(v.Body)
		w.HubPos = w.frame.ToWorld(w.RestHub())
		w.Rot = w.frame.Q
		w.S, w.SVel, w.VAx = w.staticS, 0, 0
		w.Omega = speed / w.Def.Radius
		v.ptWheels[i].Omega = w.Omega
		w.Angle = math.Mod(w.Angle+w.Omega*dt, 2*math.Pi)
	}
	v.Odometer += speed * dt
}
