package vehicle

import "math"

// Nitro: a bottle of nitrous oxide the driver switches on and off. While it
// is on, and the engine is running under throttle, the engine makes NitroBoost
// more torque; the extra drive reaches the wheels through the clutch,
// gearbox and differentials like the rest of the engine's torque. A full
// bottle lasts NitroSeconds of boosting and refills slowly while off.

// Nitro tuning.
const (
	NitroBoost   = 0.6  // extra torque (fraction)
	NitroSeconds = 6.0  // a full bottle
	NitroRefill  = 45.0 // s to refill an empty bottle while off
)

type nitroState struct {
	init     bool
	on       bool    // the driver's switch
	charge   float64 // 1 full .. 0 empty
	boosting bool    // adding torque this step
}

// ToggleNitro switches the nitro on or off; it reports the new state (it
// cannot be switched on with an empty bottle).
func (v *Vehicle) ToggleNitro() bool {
	n := &v.nitro
	if !n.init {
		n.init, n.charge = true, 1
	}
	n.on = !n.on && n.charge > 0.02
	return n.on
}

// Nitro reports the switch, how full the bottle is (0..1) and whether it
// is boosting right now.
func (v *Vehicle) Nitro() (on bool, charge float64, boosting bool) {
	n := &v.nitro
	if !n.init {
		return false, 1, false
	}
	return n.on, n.charge, n.boosting
}

// nitroStep sets the engine's boost for one step and runs the bottle.
func (v *Vehicle) nitroStep(dt float64, engineOff bool) {
	n := &v.nitro
	if !n.init {
		n.init, n.charge = true, 1
	}
	n.boosting = n.on && !engineOff && !v.Def.Powertrain.Engine.Electric && v.Input.Throttle > 0.3 && n.charge > 0
	if n.boosting {
		v.PT.Engine.Boost = NitroBoost
		n.charge = math.Max(0, n.charge-dt/NitroSeconds)
		if n.charge == 0 {
			n.on = false // empty: the switch drops out
		}
	} else if !n.on {
		n.charge = math.Min(1, n.charge+dt/NitroRefill)
	}
}
