package vehicle

import (
	"math"

	. "openroad/sim/mathx"
)

// ESCActive reports whether stability control is braking a wheel.
func (v *Vehicle) ESCActive() bool { return v.escAct }

// stability is the electronic stability control: it compares the yaw rate
// with what the steering asks for (the bicycle model, capped by the grip
// available) and brakes one wheel to pull the car back into line, the
// outer front against oversteer (a spin), the inner rear against
// understeer (a plough), easing the throttle while it works. It stays out
// of the way at low speed, in reverse and while the handbrake is pulled
// (handbrake turns and drifts are deliberate).
func (v *Vehicle) stability(delta, speed float64) {
	for i := range v.escT {
		v.escT[i] = 0
	}
	v.escAct = false
	vx := v.Frame.V.Dot(v.Frame.Dir(V(1, 0, 0)))
	// Roll-over mitigation for vehicles that tip easily: leaning hard in a
	// corner, brake the front and cut the power before a wheel lifts far.
	if v.Assists.ESC && v.Def.AssistLatG > 0 && vx > 5 && v.Input.Handbrake < 0.1 {
		if up := v.Frame.Dir(V(0, 0, 1)).Z; up < 0.97 && up > 0.3 {
			k := Clamp((0.97-up)/0.07, 0, 1)
			t := k * v.Def.Mass * 9.81 * 0.4 * v.Wheels[0].Def.Radius
			v.escT[0], v.escT[1] = t*0.5, t*0.5
			v.escAct = true
			v.tcsCut = math.Max(v.tcsCut, 0.5+0.5*k)
			return
		}
	}
	if !v.Assists.ESC || vx < 8 || v.Input.Handbrake > 0.1 || v.Def.Category == CategoryTrailer || len(v.Wheels) < 4 {
		return
	}
	wb := v.Def.Shape.Wheelbase
	ref := vx * math.Tan(delta) / (wb * (1 + vx*vx/900)) // understeer gradient: mild
	if lim := 0.85 * 9.81 / vx; math.Abs(ref) > lim {
		ref = Sign(ref) * lim
	}
	r := v.Frame.W.Dot(v.Frame.Dir(V(0, 0, 1)))
	err := r - ref
	const dead = 0.12 // rad/s
	if math.Abs(err) < dead {
		return
	}
	mass := v.Def.Mass
	torque := math.Min(1, (math.Abs(err)-dead)/0.4) * mass * 9.81 * 0.35 * v.Wheels[0].Def.Radius
	// Wheels: 0 FL, 1 FR, 2 RL, 3 RR. err > 0: turning left faster than
	// asked (oversteer to the left, or understeer to the right).
	oversteer := Sign(err) == Sign(r) && math.Abs(r) > math.Abs(ref)
	if v.Def.Front.Single && oversteer { // a three-wheeler: no outer front to brake. Brake the
		v.escT[0], v.escT[1] = torque*0.6, torque*0.6 // front wheel (both halves) and cut the power
		v.escAct = true
		v.tcsCut = math.Max(v.tcsCut, 0.8)
		return
	}
	var wi int
	switch {
	case oversteer && r > 0: // spinning left: brake the outer (right) front
		wi = 1
	case oversteer: // spinning right
		wi = 0
	case ref > 0: // asked for left, not turning enough: brake inner rear (left)
		wi = 2
	default:
		wi = 3
	}
	v.escT[wi] = torque
	v.escAct = true
	v.tcsCut = math.Max(v.tcsCut, 0.3)
}
