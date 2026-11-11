// Package aircraft is the game's aircraft: the flyable Skylark trainer and
// the Heron commuter airliner seen in the air traffic.
//
// An aircraft is a soft body (airframe.go): fuselage frames, wings with
// spars and struts, tailplane, fin, engines and landing-gear legs, each
// part its own nodes and beams fixed to the rest by its own mounts. Flight
// forces come from simple but physical aerodynamics (lift from the angle of
// attack with a stall, induced and parasitic drag, sideslip, control and
// damping moments, propeller thrust that fades with speed); they are
// summed about the airframe and handed to its nodes as the acceleration
// field of a rigid body, so an intact aircraft flies like one, and they are
// scaled by the state of the part that makes them: a bent or torn wing
// loses lift (and the aircraft rolls towards it), a damaged tail loses
// pitch stability and elevator authority, a damaged fin the rudder, a hit
// engine its thrust. Parts torn off get no flight forces and fall away.
// The landing gear runs on sprung tyres with grip, brakes and nose-wheel
// steering at the wheel hubs. Collisions with the ground, buildings, trees
// and props deform the structure through the node contacts, as for the
// cars: the damage follows the force of the impact.
//
// Body axes are those of the vehicles: X forward, Y left, Z up.
package aircraft

import (
	"math"

	"openroad/sim/env"
	. "openroad/sim/mathx"
	"openroad/sim/softbody"
)

// Aerodynamic coefficients (shared by both types; they are dimensionless).
const (
	rho = 1.225

	cl0, clAlpha, alphaStall = 0.3, 5.0, 0.27 // lift; stall angle (rad)
	cd0, cdK                 = 0.042, 0.06    // drag
	cyBeta                   = -0.7           // side force per rad of sideslip
	cm0, cmAlpha, cmQ, cmE   = 0.02, -1.5, -14.0, 0.5
	clAil, clP, clBeta       = 0.06, -0.5, 0.1
	cnBeta, cnR, cnRud       = 0.09, -0.16, 0.06

	subDt = 1.0 / 2000 // the soft body's step, like the cars'
)

// The trainer's figures (the Skylark type), for callers that size things
// by it.
const (
	Mass      = 980.0
	WingArea  = 17.0
	Span      = 10.6
	Chord     = 1.6
	MaxThrust = 3400.0
	PropVmax  = 85.0
)

var gravity = V(0, 0, -9.81)

// Controls are the pilot's inputs.
type Controls struct {
	Throttle float64 // 0..1 (the lever: keeps its setting)
	Elevator float64 // -1..1: + pulls the nose up
	Aileron  float64 // -1..1: + rolls right
	Rudder   float64 // -1..1: + yaws right (and steers the nose wheel right)
	Brake    float64 // 0..1 (main wheels)
}

// Plane is one aircraft.
type Plane struct {
	Type     Type
	Pos, Vel Vec3 // the airframe's origin and its velocity
	Rot      Quat
	W        Vec3 // angular velocity, body frame
	In       Controls
	OnGround bool
	Crashed  bool   // wrecked: no longer flyable
	Why      string // what wrecked it
	Prop     float64
	Stall    bool
	Edge     float64 // seconds since the plane was last turned back at the map's edge

	Body      *softbody.Body
	Health    [NumParts]float64 // 1 intact .. 0 destroyed or torn off
	Attached  []bool            // per node: still joined to the cabin
	EngineOut bool
	Impact    float64 // the hardest impact so far (m/s)
	Fire      bool    // a wreck burning (renderers)
	Settled   bool    // a wreck that has come to rest (no longer simulated)
	NoEdge    bool    // not turned back at the map's edge (air traffic flies off it)

	clear bool // nothing (ground, buildings, trees) within reach: contacts can be skipped

	af     *airframe
	frame  *softbody.Frame
	acc    float64
	steps  int
	still  float64
	iInv   Mat3 // inverse inertia of the attached structure about its centre (body axes)
	mass   float64
	beams0 [NumParts]int
}

// New puts a Skylark on the ground at pos (on the surface) facing yaw.
func New(e *env.Environment, pos Vec3, yaw float64) *Plane { return NewOf(Skylark, e, pos, yaw) }

// NewOf puts an aircraft of type t on the ground at pos facing yaw.
func NewOf(t Type, e *env.Environment, pos Vec3, yaw float64) *Plane {
	af := build(t)
	p := &Plane{Type: t, Body: af.body, af: af, Edge: 99}
	p.frame = softbody.NewFrame(af.body, af.core)
	for i := range p.Health {
		p.Health[i] = 1
	}
	p.beams0 = af.partBeams
	g := e.Ground(pos.Add(V(0, 0, 3))).Point.Z
	p.SetState(V(pos.X, pos.Y, g+1.25*t.Scale-0.03), QuatFromYaw(yaw), Vec3{})
	return p
}

// SetState places the aircraft rigidly: origin at pos, rotated by rot,
// every node moving at vel.
func (p *Plane) SetState(pos Vec3, rot Quat, vel Vec3) {
	b := p.Body
	b.Transform(pos, rot)
	for i := range b.Nodes {
		b.Nodes[i].Vel = vel
	}
	p.frame.Q = rot
	p.frame.Update(b)
	p.connectivity()
	p.sync()
}

// Forward and Up are the body axes in the world.
func (p *Plane) Forward() Vec3 { return p.Rot.Rotate(V(1, 0, 0)) }
func (p *Plane) Up() Vec3      { return p.Rot.Rotate(V(0, 0, 1)) }

// Airspeed is the speed through the air (m/s).
func (p *Plane) Airspeed() float64 { return p.Vel.Len() }

// Altitude is the height of the wheels above the ground below (m).
func (p *Plane) Altitude(e *env.Environment) float64 {
	return p.Pos.Z - 1.25*p.Type.Scale - e.Ground(p.Pos.Add(V(0, 0, 2))).Point.Z
}

// Damage is the overall damage, 0..1.
func (p *Plane) Damage() float64 {
	d, n := 0.0, 0.0
	for i, h := range p.Health {
		if p.beams0[i] > 0 {
			d += 1 - h
			n++
		}
	}
	return d / n
}

// Step advances the plane by dt seconds.
func (p *Plane) Step(dt float64, e *env.Environment) {
	if dt <= 0 || p.Settled {
		return
	}
	p.acc += dt
	for p.acc >= subDt {
		p.acc -= subDt
		p.substep(subDt, e)
	}
	p.Prop = math.Mod(p.Prop+dt*(8+p.thrustLevel()*170), 2*math.Pi)
}

func (p *Plane) thrustLevel() float64 {
	if p.Crashed || p.EngineOut {
		return 0
	}
	return Clamp(p.In.Throttle, 0, 1)
}

// sync reads the pose from the cabin frame.
func (p *Plane) sync() {
	f := p.frame
	p.Rot = f.Q
	p.Pos = f.ToWorld(Vec3{})
	p.Vel = f.V
	p.W = f.Q.Conj().Rotate(f.W)
}

func (p *Plane) substep(dt float64, e *env.Environment) {
	b := p.Body
	t := p.Type
	b.ClearForces(gravity)
	b.AccumulateBeams()
	if p.steps%20 == 0 {
		p.clear = p.inClearAir(e)
		p.connectivity()
		p.assess()
	}
	p.steps++
	if !p.Crashed {
		F, M := p.aero()
		p.apply(F, M)
	} else { // a wreck: plain air drag on every node
		k := 0.5 * rho * 1.1 * t.WingArea * 1.5 / float64(len(b.Nodes))
		for i := range b.Nodes {
			n := &b.Nodes[i]
			n.Force = n.Force.Sub(n.Vel.Scale(k * n.Vel.Len()))
		}
	}
	if p.clear {
		p.OnGround = false
	} else {
		p.gear(e)
	}
	if e.Water != nil {
		b.UpdateAABB()
		b.ApplyFluid(e.WaterLevel, e.WaterMax, 0.7, 1.2, gravity)
	}
	b.Integrate(dt)
	imp := 0.0
	if !p.clear { // high in open air nothing can touch it: no contact search
		imp, _ = b.CollideStatic(e)
	}
	p.Impact = math.Max(p.Impact, imp)
	p.frame.Update(b)
	p.sync()
	if !p.OnGround && !p.Crashed && !p.NoEdge {
		p.edge(e)
	}
	p.checkWreck(e)
	if p.Crashed { // settle: stop simulating a wreck at rest
		if p.Vel.Len() < 0.08 && p.frame.W.Len() < 0.05 {
			p.still += dt
			if p.still > 3 {
				p.Settled = true
			}
		} else {
			p.still = 0
		}
	}
}

// aero returns the flight forces and moments in body axes about the origin.
func (p *Plane) aero() (Vec3, Vec3) {
	t := p.Type
	h := &p.Health
	inv := p.Rot.Conj()
	va := inv.Rotate(p.Vel)
	V2 := va.LenSq()
	speed := math.Sqrt(V2)
	F, M := Vec3{}, Vec3{}
	// Thrust from the engine(s) still running.
	thrust := p.thrustLevel() * t.MaxThrust * math.Max(0, 1-speed/t.PropVmax)
	if t.Twin {
		l, r := engineK(h[PartEngineL]), engineK(h[PartEngineR])
		F.X += thrust * (l + r) / 2
		M.Z += thrust / 2 * (r - l) * 4.4 * t.Scale / 2 // an engine out yaws towards it
	} else {
		F.X += thrust * engineK(h[PartEngine])
	}
	p.Stall = false
	if speed > 1 {
		q := 0.5 * rho * V2
		S, b, c := t.WingArea, t.Span, t.Chord
		wl, wr := h[PartWingL], h[PartWingR]
		wing := (wl + wr) / 2
		tail, fin := h[PartTail], h[PartFin]
		alpha := math.Atan2(-va.Z, va.X)
		beta := math.Asin(Clamp(va.Y/speed, -1, 1))
		cl := cl0 + clAlpha*alpha
		if a := math.Abs(alpha); a > alphaStall {
			p.Stall = speed > 8
			cl = math.Copysign(math.Max(0.4, cl0+clAlpha*alphaStall-3*(a-alphaStall)), alpha)
		}
		cd := cd0*(1+2*(1-wing)) + cdK*cl*cl // bent and torn panels add drag
		vh := va.Scale(1 / speed)
		liftDir := vh.Cross(V(0, 1, 0)).Norm()
		F = F.Add(liftDir.Scale(q * S * cl * wing)).Sub(vh.Scale(q * S * cd))
		F.Y += q * S * cyBeta * beta * (0.5 + 0.5*fin)
		pitchRate, rollRate, yawRate := -p.W.Y, p.W.X, -p.W.Z
		vs := math.Max(speed, 5)
		mPitchUp := q * S * c * (cm0 + tail*(cmAlpha*alpha+cmQ*pitchRate*c/(2*vs)+cmE*p.In.Elevator))
		// Unequal wings: the weaker one lifts less and the plane rolls towards it.
		asym := q * S * cl * (wl - wr) / 2 * 0.3 * b / 2
		mRollRight := q*S*b*(clAil*p.In.Aileron*wing+clP*rollRate*b/(2*vs)+clBeta*beta) + asym
		mYawRight := q * S * b * (fin*(cnRud*p.In.Rudder-cnBeta*beta) + cnR*yawRate*b/(2*vs))
		if tail < 0.3 { // no tailplane to stop it: the nose pitches about
			mPitchUp += q * S * c * 0.3 * (0.3 - tail) * math.Sin(alpha*3)
		}
		M = M.Add(V(mRollRight, -mPitchUp, -mYawRight))
	}
	return F, M
}

func engineK(h float64) float64 { return Clamp((h-0.35)/0.45, 0, 1) }

// apply hands a force and moment (body axes, about the origin) to the
// attached structure as the acceleration field of a rigid body.
func (p *Plane) apply(F, M Vec3) {
	b := p.Body
	if p.mass <= 0 {
		return
	}
	Fw, Mw := p.Rot.Rotate(F), p.Rot.Rotate(M)
	var c Vec3 // the attached structure's centre of mass now
	for i := range b.Nodes {
		if p.Attached[i] {
			c = c.Add(b.Nodes[i].Pos.Scale(b.Nodes[i].Mass))
		}
	}
	c = c.Scale(1 / p.mass)
	Mc := Mw.Add(p.Pos.Sub(c).Cross(Fw))
	r := p.Rot.Mat3()
	alpha := r.Mul(p.iInv).Mul(r.Transpose()).MulVec(Mc)
	a := Fw.Scale(1 / p.mass)
	for i := range b.Nodes {
		if !p.Attached[i] {
			continue
		}
		n := &b.Nodes[i]
		n.Force = n.Force.Add(a.Add(alpha.Cross(n.Pos.Sub(c))).Scale(n.Mass))
	}
}

// gear runs the tyres: a spring and damper on each wheel hub still on its
// leg, rolling along the fuselage axis (the nose wheel steers), with grip
// across and brakes on the mains.
// inClearAir reports whether the airframe is well clear of the ground and
// of anything standing on it (checked every few milliseconds; a plane moves
// about a metre in that time, so the margins are generous).
func (p *Plane) inClearAir(e *env.Environment) bool {
	reach := p.Type.Span*0.6 + 8
	if p.Altitude(e) < math.Max(reach, 50) || p.Vel.Len() > 200 { // low down (towers, trees), always check
		return false
	}
	return len(e.SideContacts(p.Pos, reach, nil)) == 0
}

func (p *Plane) gear(e *env.Environment) {
	b := p.Body
	t := p.Type
	p.OnGround = false
	speed := p.Airspeed()
	up, fwd0 := p.Up(), p.Forward()
	nose := -Clamp(p.In.Rudder, -1, 1) * 0.4 * Clamp(1-speed/35, 0.15, 1)
	k := 9e4 * t.Mass / Mass
	for i, wi := range p.af.wheels {
		if !p.Attached[wi] {
			continue
		}
		n := &b.Nodes[wi]
		wp := n.Pos.Sub(up.Scale(t.WheelR))
		gh := e.Ground(wp.Add(V(0, 0, 1.5)))
		pen := gh.Point.Z - wp.Z
		if pen <= 0 {
			continue
		}
		p.OnGround = true
		nrm := gh.Normal
		vn := n.Vel.Dot(nrm)
		load := math.Max(0, k*pen-k*0.08*vn)
		fwd := fwd0
		if i == 0 {
			fwd = QuatFromAxisAngle(up, nose).Rotate(fwd)
		}
		fwd = fwd.Sub(nrm.Scale(fwd.Dot(nrm))).Norm()
		side := nrm.Cross(fwd)
		vl, vs := n.Vel.Dot(fwd), n.Vel.Dot(side)
		mu := 0.02
		if i > 0 {
			mu += 0.65 * Clamp(p.In.Brake, 0, 1)
		}
		ft := fwd.Scale(-load * mu * Clamp(vl/0.4, -1, 1)).Add(side.Scale(-load * 0.85 * Clamp(vs/0.3, -1, 1)))
		n.Force = n.Force.Add(nrm.Scale(load)).Add(ft)
	}
}

// connectivity finds the nodes still joined to the cabin through unbroken
// beams, and the attached structure's mass and inertia.
func (p *Plane) connectivity() {
	b := p.Body
	n := len(b.Nodes)
	if len(p.Attached) != n {
		p.Attached = make([]bool, n)
	}
	adj := make([][]int32, n)
	for i := range b.Beams {
		bm := &b.Beams[i]
		if !bm.Broken {
			adj[bm.A] = append(adj[bm.A], bm.B)
			adj[bm.B] = append(adj[bm.B], bm.A)
		}
	}
	for i := range p.Attached {
		p.Attached[i] = false
	}
	stack := []int32{p.af.core[0]}
	p.Attached[p.af.core[0]] = true
	for len(stack) > 0 {
		k := stack[len(stack)-1]
		stack = stack[:len(stack)-1]
		for _, j := range adj[k] {
			if !p.Attached[j] {
				p.Attached[j] = true
				stack = append(stack, j)
			}
		}
	}
	for _, w := range p.af.wheels { // a wheel off its leg rolls about on its own
		b.Nodes[w].Collide = !p.Attached[w]
	}
	var cm Vec3
	m := 0.0
	for i := range b.Nodes {
		if p.Attached[i] {
			cm = cm.Add(b.Nodes[i].Rest.Scale(b.Nodes[i].Mass))
			m += b.Nodes[i].Mass
		}
	}
	cm = cm.Scale(1 / m)
	var I Mat3
	for i := range b.Nodes {
		if p.Attached[i] {
			I = I.Add(PointInertia(b.Nodes[i].Rest.Sub(cm), b.Nodes[i].Mass))
		}
	}
	if inv, ok := I.Inverse(); ok {
		p.iInv = inv
	}
	p.mass = m
}

// workScale is the plastic work (J) that badly bends each part.
var workScale = [NumParts]float64{PartFuselage: 25e3, PartCabin: 25e3, PartEngine: 15e3, PartWingL: 15e3, PartWingR: 15e3,
	PartTail: 6e3, PartFin: 6e3, PartGearNose: 3e3, PartGearL: 3e3, PartGearR: 3e3, PartEngineL: 15e3, PartEngineR: 15e3}

// assess rates each part: the share of its nodes still attached, its
// broken beams and the energy its structure has absorbed bending.
func (p *Plane) assess() {
	b := p.Body
	var nodes, att [NumParts]int
	for i := range b.Nodes {
		pt := b.Nodes[i].Part
		nodes[pt]++
		if p.Attached[i] {
			att[pt]++
		}
	}
	s2 := p.Type.Scale * p.Type.Scale
	for pt := range p.Health {
		if nodes[pt] == 0 {
			continue
		}
		h := float64(att[pt]) / float64(nodes[pt])
		if nb := p.beams0[pt]; nb > 0 {
			h *= 1 - math.Min(1, float64(b.PartBroken[pt])/(0.35*float64(nb)))
		}
		h *= 1 - math.Min(0.6, b.PartWork[pt]/(workScale[pt]*s2))
		p.Health[pt] = math.Min(p.Health[pt], h)
	}
	if p.EngineOut || p.Crashed {
		return
	}
	// Prop strike: the propeller touching anything stops the engine.
	for _, i := range p.af.engines {
		if b.Nodes[i].Impulse > b.Nodes[i].Mass*1.0 {
			p.EngineOut = true
			p.Why = "Propeller strike"
		}
	}
	h := p.Health
	if !p.Type.Twin && h[PartEngine] < 0.35 || p.Type.Twin && h[PartEngineL] < 0.35 && h[PartEngineR] < 0.35 {
		p.EngineOut = true
	}
}

// checkWreck decides when the aircraft can no longer fly.
func (p *Plane) checkWreck(e *env.Environment) {
	if p.Crashed {
		return
	}
	h := p.Health
	switch {
	case h[PartCabin] < 0.45:
		p.crash("The cabin is crushed")
	case h[PartWingL] < 0.3 || h[PartWingR] < 0.3:
		p.crash("A wing is torn off")
	case h[PartTail] < 0.15 && h[PartFin] < 0.15:
		p.crash("The tail is gone")
	case h[PartFuselage] < 0.35:
		p.crash("The fuselage broke up")
	}
	if p.Crashed {
		return
	}
	if lv, wet := e.WaterLevel(p.Pos.X, p.Pos.Y); wet && p.Pos.Z < lv+0.2 {
		p.crash("Ditched in the water")
		return
	}
	if (p.OnGround || p.Altitude(e) < 2) && p.Up().Z < 0.3 && p.Vel.Len() < 3 {
		p.crash("Overturned")
	}
}

func (p *Plane) crash(why string) {
	p.Crashed = true
	if p.Why == "" || p.Why == "Propeller strike" {
		p.Why = why
	}
	p.EngineOut = true
	p.In = Controls{}
	p.Fire = p.Impact > 18 || p.Type.Twin
}

// edge turns the plane back at the map's edge: the heading is mirrored
// off the boundary (the whole airframe and its velocity rotate about the
// vertical through its origin), as if the pilot had made a quick turn
// back towards the map.
func (p *Plane) edge(e *env.Environment) {
	p.Edge += subDt
	minX, minY, maxX, maxY := e.Terrain.Bounds()
	const in = 40.0
	f := p.Forward()
	h := math.Atan2(f.Y, f.X)
	nh := h
	switch {
	case p.Pos.X > maxX-in && f.X > 0, p.Pos.X < minX+in && f.X < 0:
		nh = math.Pi - h
	case p.Pos.Y > maxY-in && f.Y > 0, p.Pos.Y < minY+in && f.Y < 0:
		nh = -h
	default:
		return
	}
	q := QuatFromAxisAngle(V(0, 0, 1), nh-h)
	o := p.Pos
	b := p.Body
	for i := range b.Nodes {
		n := &b.Nodes[i]
		n.Pos = o.Add(q.Rotate(n.Pos.Sub(o)))
		n.Vel = q.Rotate(n.Vel)
	}
	p.frame.Q = q.Mul(p.frame.Q).Normalize()
	p.frame.Update(b)
	p.sync()
	p.Edge = 0
}

// climbOut reports whether a plane starting its roll at p along dir has
// room to climb away: 900 m of map ahead and nothing tall (a building, a
// tree, a gantry) 6-30 m up between 350 and 900 m out.
func climbOut(e *env.Environment, p, dir Vec3) bool {
	minX, minY, maxX, maxY := e.Terrain.Bounds()
	end := p.Add(dir.Scale(900))
	if end.X < minX+50 || end.X > maxX-50 || end.Y < minY+50 || end.Y > maxY-50 {
		return false
	}
	for d := 350.0; d <= 900; d += 10 {
		c := p.Add(dir.Scale(d))
		g := e.Ground(V(c.X, c.Y, 500)).Point.Z
		climb := (d - 350) * 0.06 // a gentle climb from the end of the roll
		for _, z := range []float64{6 + climb, 12 + climb} {
			if len(e.SideContacts(V(c.X, c.Y, g+z), 6, nil)) > 0 {
				return false
			}
		}
	}
	return true
}

// RunwayFor finds where a plane can take off on a map: a spawn named
// "airstrip", else the longest clear stretch (no posts, walls, gantries or
// trees in reach of the wings) of a straight, level paved road, if it is at
// least 450 m long and there is room to climb away beyond it. It reports
// false when there is none.
func RunwayFor(e *env.Environment) (Vec3, float64, bool) {
	for _, s := range e.Spawns {
		if s.Name == "airstrip" {
			return s.Pos, s.Yaw, true
		}
	}
	best, bestLen, bestYaw := Vec3{}, 0.0, 0.0
	for _, r := range e.Roads {
		if r.Surface != env.Asphalt && r.Surface != env.Concrete {
			continue
		}
		for i := 0; i+1 < len(r.Pts); {
			d0 := r.Pts[i+1].Sub(r.Pts[i])
			h0 := math.Atan2(d0.Y, d0.X)
			l, j := 0.0, i
			for ; j+1 < len(r.Pts); j++ {
				d := r.Pts[j+1].Sub(r.Pts[j])
				if math.Abs(math.Remainder(math.Atan2(d.Y, d.X)-h0, 2*math.Pi)) > 0.03 || math.Abs(r.Pts[j+1].Z-r.Pts[i].Z) > 0.03*(l+1) {
					break
				}
				l += math.Hypot(d.X, d.Y)
			}
			if l >= 450 {
				dir, side := V(math.Cos(h0), math.Sin(h0), 0), V(-math.Sin(h0), math.Cos(h0), 0)
				run0, run := 0.0, 0.0
				for s := 0.0; s <= l; s += 1 {
					c := r.Pts[i].Add(dir.Scale(s))
					c.Z = e.Ground(c.Add(V(0, 0, 3))).Point.Z
					clear := true // the fuselage and fin, and the wings with room to spare
					for _, z := range []float64{1.2, 2.2, 3.4} {
						for y := -7.0; y <= 7; y += 1 {
							if clear && len(e.SideContacts(c.Add(side.Scale(y)).Add(V(0, 0, z)), 0.6, nil)) > 0 {
								clear = false
							}
						}
					}
					if !clear {
						run0, run = s+1, 0
						continue
					}
					if run += 1; run > bestLen && climbOut(e, r.Pts[i].Add(dir.Scale(run0+10)), dir) {
						best, bestLen, bestYaw = r.Pts[i].Add(dir.Scale(run0+10)), run-10, h0
					}
				}
			}
			i = max(j, i+1)
		}
	}
	return best, bestYaw, bestLen >= 450
}
