// Package tire implements the tire force model: a normalised "magic
// formula" curve with combined slip (friction ellipse), load sensitivity,
// surface-dependent grip/shape, and a bristle (brush) model that takes over
// at very low speeds so parked cars hold on slopes without creeping or
// jittering.
package tire

import (
	"math"

	. "openroad/sim/mathx"
)

// Params describe a tire.
type Params struct {
	Mu              float64 // peak friction coefficient on reference asphalt
	PeakSlipRatio   float64 // longitudinal slip ratio at peak force
	PeakSlipAngle   float64 // slip angle (rad) at peak lateral force
	ShapeX, ShapeY  float64 // magic-formula C (1 = no falloff, ~1.6 = strong falloff)
	LoadSensitivity float64 // fraction of μ lost per 100% load above nominal
	NominalLoad     float64 // N
	RollingRes      float64 // rolling resistance coefficient on asphalt
	LooseBias       float64 // 0 = road tire, 1 = full off-road tire (better on loose surfaces)
	VerticalK       float64 // tire vertical stiffness N/m
	VerticalC       float64 // tire vertical damping N·s/m
}

// Surface modifies tire behaviour for the ground under the contact patch.
type Surface struct {
	Grip       float64 // μ multiplier
	SlipScale  float64 // multiplies peak slip (loose surfaces peak later)
	Shape      float64 // multiplies C (loose surfaces fall off less)
	RollingRes float64 // multiplies rolling resistance
	Loose      float64 // 0..1, how loose the surface is (for LooseBias)
}

// Asphalt is the reference surface.
var Asphalt = Surface{Grip: 1, SlipScale: 1, Shape: 1, RollingRes: 1}

// State is the per-wheel tire state (bristle deflection for low speed).
type State struct {
	Bristle Vec3 // x = longitudinal, y = lateral deflection (m)
}

// Result of a force evaluation, in the contact frame.
type Result struct {
	Fx, Fy     float64 // longitudinal and lateral force (N)
	SlipRatio  float64
	SlipAngle  float64
	Saturation float64 // 0..1+, how close to the grip limit (for audio/UI)
	Mu         float64 // effective friction coefficient
}

const (
	bristleK      = 1.6e5 // N/m per Newton-normalised... scaled by load below
	lowSpeedStart = 1.0   // m/s: pure bristle model below this
	lowSpeedEnd   = 4.0   // m/s: pure slip model above this
	minSlipSpeed  = 1.0   // m/s floor for slip denominators
)

// curve is the normalised magic formula with its peak at s=1, value 1.
func curve(s, c float64) float64 {
	c = Clamp(c, 1.0, 1.9)
	b := math.Tan(math.Pi / (2 * c))
	return math.Sin(c * math.Atan(b*s))
}

// EffectiveMu returns the friction coefficient for a load and surface.
func (p *Params) EffectiveMu(fz float64, s Surface) float64 {
	grip := s.Grip + s.Loose*p.LooseBias*0.25 - (1-s.Loose)*p.LooseBias*0.08
	mu := p.Mu * grip * (1 - p.LoadSensitivity*(fz/p.NominalLoad-1))
	return math.Max(mu, 0.25*p.Mu*grip)
}

// Forces computes tire forces.
//
//	vx, vy: contact-patch ground velocity in the tire frame (m/s)
//	omegaR: wheel angular velocity × rolling radius (m/s)
//	fz:     normal load (N)
func (p *Params) Forces(st *State, s Surface, fz, vx, vy, omegaR, dt float64) Result {
	if fz <= 0 {
		st.Bristle = Vec3{}
		return Result{}
	}
	mu := p.EffectiveMu(fz, s)
	fmax := mu * fz

	// Slip model.
	den := math.Max(math.Abs(vx), minSlipSpeed)
	kappa := (omegaR - vx) / den
	alpha := math.Atan2(vy, den)
	sx := kappa / (p.PeakSlipRatio * s.SlipScale)
	sy := math.Tan(alpha) / (math.Tan(p.PeakSlipAngle) * s.SlipScale)
	sn := math.Hypot(sx, sy)
	var fx, fy float64
	if sn > 1e-9 {
		ax, ay := math.Abs(sx), math.Abs(sy)
		c := (p.ShapeX*ax + p.ShapeY*ay) / (ax + ay) * s.Shape
		f := fmax * curve(sn, c)
		fx = f * sx / sn
		fy = -f * sy / sn
	}

	// Low-speed bristle model: the contact patch sticks to the ground and
	// deflects elastically until it exceeds the friction limit.
	speed := math.Hypot(vx, vy)
	wLow := 1 - Smoothstep(lowSpeedStart, lowSpeedEnd, math.Max(speed, math.Abs(omegaR)))
	if wLow > 0 {
		slipV := V(vx-omegaR, vy, 0) // patch velocity relative to ground
		k := bristleK * fz / p.NominalLoad
		c := 2 * math.Sqrt(k*fz/9.81*0.25) // ~critical for a quarter-car
		st.Bristle = st.Bristle.MulAdd(slipV, dt)
		fb := st.Bristle.Scale(-k).Sub(slipV.Scale(c))
		if l := fb.Len(); l > fmax {
			fb = fb.Scale(fmax / l)
			// Let the bristle slide so it sits at the friction limit.
			st.Bristle = fb.Add(slipV.Scale(c)).Scale(-1 / k)
		}
		fx = Lerp(fx, fb.X, wLow)
		fy = Lerp(fy, fb.Y, wLow)
	} else {
		st.Bristle = Vec3{}
	}

	// Final friction-circle clamp.
	if l := math.Hypot(fx, fy); l > fmax && l > 0 {
		fx, fy = fx*fmax/l, fy*fmax/l
	}
	return Result{Fx: fx, Fy: fy, SlipRatio: kappa, SlipAngle: alpha,
		Saturation: sn, Mu: mu}
}

// RollingResistance returns the rolling resistance force magnitude.
func (p *Params) RollingResistance(fz float64, s Surface) float64 {
	return p.RollingRes * s.RollingRes * fz
}
