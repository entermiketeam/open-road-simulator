package vehicle

import (
	"math"

	"openroad/sim/env"
	. "openroad/sim/mathx"
	"openroad/sim/softbody"
	"openroad/sim/tire"
)

// SuspensionType selects the suspension geometry model.
type SuspensionType int

const (
	// Independent: each wheel moves on its own; camber changes with travel
	// according to CamberGain (double wishbone / MacPherson style).
	Independent SuspensionType = iota
	// SolidAxle: both wheels share a rigid axle, so the axle tilts — and
	// both wheels camber together — when one side compresses more.
	SolidAxle
)

func (s SuspensionType) String() string { return [...]string{"independent", "solid_axle"}[s] }

// AxleDef describes one axle's wheels, suspension and tires.
type AxleDef struct {
	// Single: the axle is one centre wheel (a three-wheeler's front). It is
	// still built as a pair, so suspension, driveline, damage and grab treat
	// it like any other axle, but both halves stand on the centreline at
	// the same point, each carrying half the load on half the tyre width:
	// together they are one wheel, and renderers draw them as one.
	// HalfTrack then only places the wheel's mounts in the body.
	Single       bool
	HalfTrack    float64
	Radius       float64
	Width        float64
	WheelMass    float64 // unsprung mass per wheel (kg)
	Type         SuspensionType
	Travel       float64 // total suspension travel (m)
	StaticFrac   float64 // design static compression as a fraction of travel
	SpringK      float64 // N/m at the wheel
	BumpC        float64 // N·s/m compression damping (low speed)
	ReboundC     float64 // N·s/m rebound damping (low speed)
	BumpStopK    float64 // N/m bump stop stiffness
	ARB          float64 // anti-roll bar, N/m of travel difference
	CamberGain   float64 // rad per metre of compression (independent only)
	StaticCamber float64 // rad, negative = top inward
	StaticToe    float64 // rad, positive = toe-in
	Steered      bool
	Tire         tire.Params
}

// Wheel is a wheel with its suspension, attached to a node cluster of the
// soft body. The suspension travel is a real degree of freedom with its own
// unsprung mass; tire forces act at the contact patch and are transmitted
// through the mount cluster into the chassis.
type Wheel struct {
	Def        *AxleDef
	Axle, Side int // axle 0 = front; side 0 = left
	frame      *softbody.Frame
	mountLocal Vec3
	preload    float64
	staticS    float64
	sideSign   float64

	// Dynamic state.
	S, SVel float64 // compression from full droop, and its rate
	VAx     float64 // absolute wheel velocity along the suspension axis
	Omega   float64 // spin rate (rad/s)
	// GroundOmega is the spin the wheel would have rolling over the ground
	// without slip (its contact speed over its radius); Omega when it is
	// off the ground.
	GroundOmega float64
	Angle   float64 // spin angle for rendering
	Steer   float64 // steering angle (rad)
	Tire    tire.State

	// Damage.
	ToeDamage, CamberDamage float64   // rad, from impacts (bent arms)
	SpringDamage            float64   // 0..1 loss of spring rate
	DamperDamage            float64   // 0..1 loss of damping
	Rub                     float64   // crushed bodywork touching the tyre (m of overlap)
	rubTime                 float64   // seconds of hard rubbing at speed (cuts the tyre)
	arch                    []int32   // structure nodes around the arch (fender rub)
	archRest                []float64 // their rest distance from the hub
	liner                   []int32   // the arch liner's nodes (liners.go)
	linerAx                 float64   // liner contact force on the wheel along the strut (N)
	Flat                    bool      // punctured tire
	Broken                  bool      // suspension collapsed
	Detached                bool      // wheel came off (now a separate body)
	detachReq               bool
	pullT                   float64 // time a grab has been pulling above strength

	// Per-step outputs.
	Contact      bool
	Load         float64
	Surface      env.SurfaceType
	Result       tire.Result
	HubPos       Vec3
	Rot          Quat // wheel orientation without spin
	ContactPoint Vec3
	SideImpact   float64
	staticLoad   float64
	geoToe       float64
	geoCamber    float64
}

// Rest compression and helper accessors.
func (w *Wheel) Travel() float64 { return w.Def.Travel }

// RestHub is the wheel centre at static ride height, in the body's rest
// coordinates (for previews).
func (w *Wheel) RestHub() Vec3 { return w.mountLocal.Sub(V(0, 0, w.Def.Travel-w.staticS)) }

// camberNow returns the dynamic camber (rad) excluding the solid-axle tilt.
func (w *Wheel) camberNow() float64 {
	c := w.Def.StaticCamber + w.CamberDamage
	if w.Def.Type == Independent {
		c += w.Def.CamberGain * (w.S - w.staticS)
	}
	if w.Broken {
		c += 0.25
	}
	return c
}

// wheelEnv is what a wheel needs from the outside world.
type wheelEnv struct {
	env     *env.Environment
	body    *softbody.Body
	gravity Vec3
	dt      float64
}

const (
	wallK = 3e5
	wallC = 3e3
)

// step computes suspension and tire forces, applies them to the chassis,
// integrates the suspension DOF and returns the tire reaction torque on the
// wheel and the rolling-resistance torque magnitude.
func (w *Wheel) step(we *wheelEnv, partner *Wheel) (extTorque, resist float64) {
	d := w.Def
	f := w.frame
	body := we.body
	dt := we.dt
	if w.Detached {
		w.Contact, w.Load, w.SideImpact = false, 0, 0
		w.Result = tire.Result{}
		w.HubPos = f.ToWorld(w.mountLocal)
		return 0, 0
	}

	P := f.ToWorld(w.mountLocal)
	up := f.Dir(V(0, 0, 1))
	vP := f.VelocityAt(P)

	// Orientation: chassis cluster frame, then steering/toe, then camber.
	roll := -w.camberNow() * w.sideSign
	if d.Type == SolidAxle && partner != nil {
		roll += math.Atan2(w.leftMinusRight(partner), 2*d.HalfTrack)
	}
	yaw := w.Steer - (d.StaticToe+w.ToeDamage)*w.sideSign
	w.Rot = f.Q.Mul(QuatFromYaw(yaw)).Mul(QuatFromAxisAngle(V(1, 0, 0), roll))
	fwd := w.Rot.Rotate(V(1, 0, 0))
	lat := w.Rot.Rotate(V(0, 1, 0))

	hub := P.Sub(up.Scale(d.Travel - w.S))
	vHub := vP.Sub(up.Scale(vP.Dot(up))).Add(up.Scale(w.VAx))
	w.HubPos = hub

	// --- Tire contact.
	var fTire Vec3
	var contactPt Vec3
	w.Contact = false
	w.Load = 0
	w.GroundOmega = w.Omega // off the ground: it spins freely
	g := we.env.Ground(hub)
	n := g.Normal
	dist := hub.Sub(g.Point).Dot(n)
	nl := n.Dot(lat)
	rEff := d.Radius*math.Sqrt(math.Max(0, 1-nl*nl)) + 0.5*d.Width*math.Abs(nl)
	pen := rEff - dist
	kt, ct := d.Tire.VerticalK, d.Tire.VerticalC
	if w.Flat {
		kt *= 0.15
	}
	if pen > 0 {
		vn := vHub.Dot(n)
		// A hub driven deep into the ground (after a violent crash or a
		// recovery) must not be launched by an enormous spring force: the
		// tire saturates; deeper overlap is resolved by the body nodes.
		fz := kt*math.Min(pen, 0.6*d.Radius) - ct*vn
		if w.Flat { // rim contact
			if rimPen := pen - 0.28*d.Radius; rimPen > 0 {
				fz += 8e5*rimPen - 4e3*vn
			}
		}
		if fz > 0 {
			w.Contact = true
			w.Load = fz
			w.Surface = g.Surface
			contactPt = hub.Sub(n.Scale(dist))
			fwdG := fwd.RejectFrom(n).Norm()
			latG := n.Cross(fwdG)
			vx, vy := vHub.Dot(fwdG), vHub.Dot(latG)
			surf := env.Surfaces[g.Surface].Tire
			tp := d.Tire
			if w.Flat {
				tp.Mu *= 0.55
				tp.RollingRes *= 6
			}
			// Camber reduces the usable contact patch a little.
			tp.Mu *= 1 - 0.6*math.Min(math.Abs(nl), 0.5)
			rollR := d.Radius - pen*0.3
			w.GroundOmega = vx / rollR
			w.Result = tp.Forces(&w.Tire, surf, fz, vx, vy, w.Omega*rollR, dt)
			// A wheel lying on its sidewall (the vehicle on its side) has no
			// tread on the ground: no drive, braking or cornering force, only
			// the sidewall's support. Without this a still-spinning wheel kept
			// shoving a vehicle lying on its side round and round, faster and
			// faster, battering the body.
			if side := Clamp((math.Abs(nl)-0.5)/0.3, 0, 1); side > 0 {
				w.Result.Fx *= 1 - side
				w.Result.Fy *= 1 - side
			}
			fTire = fwdG.Scale(w.Result.Fx).Add(latG.Scale(w.Result.Fy)).Add(n.Scale(fz))
			extTorque = -w.Result.Fx * rollR
			resist = tp.RollingResistance(fz, surf) * rollR
			if w.Rub > 0 { // crushed fender on the tyre: friction on the tread
				resist += math.Min(w.Rub, 0.05) * 6e4 * d.Radius
				if math.Abs(vx) > 5 && w.Rub > 0.03 {
					w.rubTime += dt
					if w.rubTime > 4 {
						w.Flat = true // the sheet metal has cut through the tyre
					}
				}
			}

			// Impact damage: extreme vertical loads puncture tires and bend
			// springs (hard landings, curb strikes).
			if fz > 12*w.staticLoad && math.Abs(vx) > 6 {
				w.Flat = true
			}
		}
	}
	if !w.Contact {
		w.Tire = tire.State{}
		w.Result = tire.Result{}
	}
	w.ContactPoint = contactPt

	// --- Side impacts (walls, trees, curbs hitting the wheel itself).
	var fSide Vec3
	w.SideImpact = 0
	var cs [4]softbody.Contact
	for _, c := range we.env.SideContacts(hub, d.Radius*0.9, cs[:0]) {
		fn := wallK*c.Depth - wallC*vHub.Dot(c.Normal)
		if fn <= 0 {
			continue
		}
		fSide = fSide.Add(c.Normal.Scale(fn))
		w.SideImpact += fn
	}
	if w.SideImpact > 0 {
		w.damageFromImpact(fSide, fwd, dt)
	}

	// --- Suspension forces.
	k := d.SpringK * (1 - 0.85*w.SpringDamage)
	if w.Broken {
		k *= 0.1
	}
	fs := k*w.S + w.preload*(1-0.85*w.SpringDamage)
	if partner != nil && d.ARB > 0 {
		fs += d.ARB * (w.S - partner.S)
	}
	c := d.BumpC
	if w.SVel < 0 {
		c = d.ReboundC
	}
	c *= 1 - 0.8*w.DamperDamage
	// Digressive damper: half the slope above 0.25 m/s.
	sv := w.SVel
	if a := math.Abs(sv); a > 0.25 {
		sv = Sign(sv) * (0.25 + 0.5*(a-0.25))
	}
	fs += c * sv
	// Bump stop: progressive polyurethane stop over the last 3 cm, with
	// some hysteresis damping so a big compression doesn't kick back.
	stopC := 0.3 * 2 * math.Sqrt(d.BumpStopK*d.WheelMass)
	// A collapsed corner (broken strut or spring seat) lets the wheel ride
	// up past its bump stop into the arch, into the liner and bodywork.
	travel := d.Travel
	if w.Broken {
		travel += 0.07
	}
	if stop := w.S - (travel - 0.03); stop > 0 {
		fs += d.BumpStopK * stop * (1 + stop/0.03)
		if w.SVel > 0 {
			fs += stopC * w.SVel * math.Min(1, stop/0.01)
		}
		if d.BumpStopK*stop > 18*w.staticLoad {
			w.SpringDamage = math.Min(1, w.SpringDamage+2e-4)
		}
	}
	// Top-out (rebound) stop over the first 1.5 cm of travel: the damper's
	// hydraulic stop slows a wheel that drops (crest, jump, big rebound)
	// before the hard limit below catches it.
	if top := 0.015 - w.S; top > 0 && w.SVel < 0 && d.SpringK > 0 {
		fs += stopC * w.SVel * math.Min(1, top/0.015) // hydraulic: damps, holds nothing statically
	}

	// Unsprung mass along the axis.
	m := d.WheelMass
	aAx := (fTire.Dot(up) + fSide.Dot(up) + w.linerAx - fs + m*we.gravity.Dot(up)) / m
	w.VAx += aAx * dt
	w.SVel = w.VAx - vP.Dot(up)
	w.S += w.SVel * dt

	// Hard travel limits transfer the remaining momentum to the chassis.
	limit := 0.0
	if w.S > travel {
		w.S = travel
		limit = m * w.SVel / dt
	} else if w.S < 0 {
		w.S = 0
		limit = m * w.SVel / dt
	}
	if limit != 0 {
		w.VAx = vP.Dot(up)
		w.SVel = 0
	}

	// --- Forces on the chassis.
	f.ApplyForce(body, P, up.Scale(fs+limit))
	perp := func(v Vec3) Vec3 { return v.Sub(up.Scale(v.Dot(up))) }
	if w.Contact {
		f.ApplyForce(body, contactPt, perp(fTire))
	}
	if w.SideImpact > 0 {
		f.ApplyForce(body, hub, perp(fSide))
	}
	f.ApplyForce(body, hub, perp(we.gravity.Scale(m)))
	return extTorque, resist
}

// leftMinusRight returns S(left) - S(right) for a solid axle pair.
func (w *Wheel) leftMinusRight(partner *Wheel) float64 {
	if w.Side == 0 {
		return w.S - partner.S
	}
	return partner.S - w.S
}

// damageFromImpact bends suspension arms when a wheel is struck hard from
// the side or front (curbs, walls, other cars).
func (w *Wheel) damageFromImpact(force, fwd Vec3, dt float64) {
	threshold := 9 * w.staticLoad
	mag := force.Len()
	if mag <= threshold {
		return
	}
	impulse := (mag - threshold) * dt
	const bendPerImpulse = 2.5e-5 // rad per N·s
	dir := force.Scale(1 / mag)
	// Longitudinal hits change toe, lateral hits change camber.
	w.ToeDamage += dir.Dot(fwd) * impulse * bendPerImpulse * w.sideSign
	w.CamberDamage += math.Abs(dir.Dot(fwd.Cross(V(0, 0, 1)))) * impulse * bendPerImpulse
	if bend := math.Abs(w.ToeDamage) + math.Abs(w.CamberDamage); bend > 0.2 {
		w.Broken = true
		if bend > 0.4 {
			w.detachReq = true // the hub is ripped off its arms
		}
	}
	w.DamperDamage = math.Min(1, w.DamperDamage+impulse*2e-5)
}

// MeasureAlignment compares the wheel mount frame with the body frame to
// get the toe/camber change caused by chassis deformation.
func (w *Wheel) measureAlignment(body *softbody.Frame) {
	rel := body.Q.Conj().Mul(w.frame.Q)
	fwd := rel.Rotate(V(1, 0, 0))
	lat := rel.Rotate(V(0, 1, 0))
	w.geoToe = -math.Atan2(fwd.Y, fwd.X) * w.sideSign
	w.geoCamber = -math.Asin(Clamp(lat.Z, -1, 1)) * w.sideSign
}

// Alignment returns the total toe and camber error versus design (rad).
func (w *Wheel) Alignment() (toe, camber float64) {
	return w.geoToe + w.ToeDamage, w.geoCamber + w.CamberDamage
}
