package vehicle

import (
	"math"
	"strings"

	pt "openroad/sim/powertrain"
)

// Fuel. Every combustion vehicle has a tank. The engine burns fuel in
// proportion to the power it develops (throttle × available torque × engine
// speed) at a brake-specific consumption typical of its type, plus a little
// at idle; so idling costs almost nothing, cruising a few litres per
// 100 km and flat out a lot more. When the tank is nearly empty the
// engine sputters; when it is empty the engine stops as if the ignition
// were off, and starts again once there is fuel.

// Brake-specific fuel consumption (kg/kWh, part-load average) and density.
const (
	bsfcPetrol    = 0.33
	bsfcDiesel    = 0.24
	densityPetrol = 0.74
	densityDiesel = 0.84
	// LowFuel is the fraction of the tank that lights the warning.
	LowFuel = 0.12
)

// Tank returns the fuel tank size (litres; 0: no tank).
func (d *Def) Tank() float64 {
	if d.Powertrain.Engine.Electric || d.Category == CategoryTrailer {
		return 0
	}
	if d.FuelTank > 0 {
		return d.FuelTank
	}
	switch {
	case d.Mass < 800:
		return 30
	case d.Mass < 1300:
		return 48
	case d.Mass < 1700:
		return 62
	case d.Mass < 3000:
		return 85
	case d.Mass < 10000:
		return 220
	}
	return 320
}

// Diesel reports whether the vehicle runs on diesel.
func (d *Def) Diesel() bool {
	return strings.Contains(strings.ToLower(d.Powertrain.Engine.Name), "diesel")
}

// outOfFuel: the engine cannot run.
func (v *Vehicle) outOfFuel() bool { return v.Def.Tank() > 0 && v.Fuel <= 0 }

// engineOff: switched off, stopped by gameplay or out of fuel.
func (v *Vehicle) engineOff() bool {
	return v.Ignition.Off || v.KeyOff || v.outOfFuel() || v.noEngine // noEngine: engine or battery removed
}

// burnFuel takes the fuel used in dt from the tank.
func (v *Vehicle) burnFuel(dt float64) {
	if v.Def.Tank() == 0 || v.FuelScale <= 0 {
		v.FuelRate = 0
		return
	}
	e := &v.PT.Engine
	spec := &v.Def.Powertrain.Engine
	if v.fuelPeakKW == 0 {
		p, _ := spec.PeakPower()
		v.fuelPeakKW = math.Max(p/1000, 1)
	}
	rpm := e.RPM()
	if rpm < 200 {
		v.FuelRate = 0
		return
	}
	pw := math.Max(e.Throttle, 0) * spec.TorqueAt(rpm) * math.Max(e.Health, 0) * e.Omega / 1000 // kW developed
	bsfc, dens := bsfcPetrol, densityPetrol
	if v.Def.Diesel() {
		bsfc, dens = bsfcDiesel, densityDiesel
	}
	idle := v.fuelPeakKW * 0.006 / 3600                   // L/s at idle
	rate := idle + pw*bsfc/3600/dens                      // L/s
	v.FuelRate += (rate - v.FuelRate) * math.Min(1, dt*2) // smoothed for display
	v.Fuel = math.Max(0, v.Fuel-rate*v.FuelScale*dt)
}

// Refuel adds up to litres to the tank and returns how much went in.
func (v *Vehicle) Refuel(litres float64) float64 {
	add := math.Min(litres, v.Def.Tank()-v.Fuel)
	if add <= 0 {
		return 0
	}
	v.Fuel += add
	return add
}

// fuelMisfire: a nearly empty tank makes the engine stumble.
func (v *Vehicle) fuelMisfire() float64 {
	if v.Def.Tank() == 0 || v.Fuel > 1.2 {
		return 0
	}
	return 0.6 * (1 - v.Fuel/1.2)
}

var _ = pt.RPMToRad
