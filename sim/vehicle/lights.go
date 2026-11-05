package vehicle

// LightSwitch is a vehicle's headlight switch.
type LightSwitch struct {
	Head bool `json:"head"` // dipped headlights
	High bool `json:"high"` // high beams
}

// CanLight reports whether the lamps can be lit at all: they need the
// battery (removed in the disassembly tab: everything electrical is dead).
func (v *Vehicle) CanLight() bool { return !v.noBattery }

// SetLights operates the light switch: "head" / "high" toggle, "on" / "off"
// set the headlights (off also drops the high beams). It returns false if
// the lamps can't be lit.
func (v *Vehicle) SetLights(op string) bool {
	if !v.CanLight() {
		v.Lights = LightSwitch{}
		return false
	}
	switch op {
	case "head":
		v.Lights.Head = !v.Lights.Head
		if !v.Lights.Head {
			v.Lights.High = false
		}
	case "high":
		v.Lights.High = !v.Lights.High
		if v.Lights.High {
			v.Lights.Head = true
		}
	case "on":
		v.Lights.Head = true
	case "off":
		v.Lights = LightSwitch{}
	}
	return true
}
