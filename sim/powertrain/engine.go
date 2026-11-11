// Package powertrain simulates engine, clutch, gearbox and differentials.
//
// The driveline is solved as a small set of velocity constraints with
// clamped impulses (sequential impulses), one per coupling: clutch
// (engine ↔ gearbox), each locking differential, and each brake. This is
// unconditionally stable even with the tiny reflected wheel inertias of a
// locked first gear at 2000 Hz, and slip naturally appears whenever a
// coupling's torque capacity is exceeded.
package powertrain

import (
	"math"

	. "openroad/sim/mathx"
)

// RPMToRad converts rpm to rad/s.
const RPMToRad = math.Pi / 30

// CurvePoint is a sample of the full-load torque curve.
type CurvePoint struct{ RPM, Torque float64 }

// EngineSpec describes an internal combustion engine.
type EngineSpec struct {
	Name          string
	IdleRPM       float64
	RedlineRPM    float64
	LimiterRPM    float64
	Inertia       float64      // kg·m² (crank + flywheel)
	Torque        []CurvePoint // net full-throttle torque, N·m
	FrictionBase  float64      // N·m engine friction at 0 rpm
	FrictionPerK  float64      // additional N·m per 1000 rpm
	ThrottleSpeed float64      // throttle response, 1/s
	// Electric marks an electric motor: no idle speed, full torque from
	// standstill, no clutch slip, mild regenerative drag instead of engine
	// braking. Used with a single-speed gearbox.
	Electric bool
}

// TorqueAt interpolates the full-load curve.
func (e *EngineSpec) TorqueAt(rpm float64) float64 {
	c := e.Torque
	if e.Electric {
		rpm = math.Abs(rpm)
	}
	if rpm <= c[0].RPM {
		if e.Electric {
			return c[0].Torque // full torque from standstill
		}
		return c[0].Torque * Clamp(rpm/c[0].RPM, 0, 1)
	}
	for i := 1; i < len(c); i++ {
		if rpm <= c[i].RPM {
			t := (rpm - c[i-1].RPM) / (c[i].RPM - c[i-1].RPM)
			return Lerp(c[i-1].Torque, c[i].Torque, t)
		}
	}
	return c[len(c)-1].Torque
}

// FrictionAt is the engine-braking torque at rpm.
func (e *EngineSpec) FrictionAt(rpm float64) float64 {
	return e.FrictionBase + e.FrictionPerK*math.Max(rpm, 0)/1000
}

// PeakPower returns the peak power (W) and its rpm, for UI/catalog.
func (e *EngineSpec) PeakPower() (float64, float64) {
	best, at := 0.0, 0.0
	for rpm := e.IdleRPM; rpm <= e.LimiterRPM; rpm += 50 {
		p := e.TorqueAt(rpm) * rpm * RPMToRad
		if p > best {
			best, at = p, rpm
		}
	}
	return best, at
}

// Engine is the runtime engine state.
type Engine struct {
	Spec     *EngineSpec
	Omega    float64 // rad/s
	Throttle float64 // effective throttle after idle control/limiter
	Torque   float64 // last net output torque
	Health   float64 // 1 = perfect, 0 = dead (set by damage system)
	Boost    float64 // extra torque while nitro burns: 0.6 = 60 % more (set by the vehicle each step)
	Misfire  float64 // 0..1 probability-ish roughness from damage
	limiter  float64 // limiter cut timer
	phase    float64 // misfire phase accumulator
}

// RPM returns the engine speed in rpm.
func (e *Engine) RPM() float64 { return e.Omega / RPMToRad }

// step integrates engine speed for one substep given the requested throttle.
func (e *Engine) step(dt, request float64) {
	s := e.Spec
	rpm := e.RPM()

	// Idle controller: opens the throttle as rpm falls towards idle.
	idle := Clamp((s.IdleRPM-rpm)/250+0.08, 0, 0.35)
	if rpm > s.IdleRPM+300 || s.Electric {
		idle = 0
	}
	target := math.Max(request, idle)

	// Rev limiter: hard fuel cut with a short hold time.
	if rpm > s.LimiterRPM {
		e.limiter = 0.05
	}
	if e.limiter > 0 {
		e.limiter -= dt
		target = 0
	}
	// Damage: periodic misfire torque dips.
	if e.Misfire > 0 {
		e.phase += dt * math.Max(rpm, 600) / 60 * 2
		if math.Sin(e.phase*1.7)+math.Sin(e.phase*0.31) > 2-e.Misfire*2.5 {
			target *= 0.2
		}
	}
	e.Throttle = MoveTowards(e.Throttle, target, s.ThrottleSpeed*dt)

	full := s.TorqueAt(rpm) * math.Max(e.Health, 0) * (1 + math.Max(e.Boost, 0))
	fric := s.FrictionAt(rpm)
	if s.Electric {
		fric = s.FrictionAt(math.Abs(rpm)) * math.Tanh(rpm/50) // drag opposes rotation either way
	}
	t := e.Throttle*(full+fric) - fric
	if e.Health <= 0 {
		t = -fric * 3 // seized
	}
	e.Torque = t
	e.Omega += t / s.Inertia * dt
	if e.Omega < 0 && !s.Electric {
		e.Omega = 0
	}
}
