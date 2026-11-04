package vehicle

import (
	"encoding/json"

	pt "openroad/sim/powertrain"
)

// SetDiffLock locks (or restores) the driven differentials. The vehicle
// gets its own copy of the powertrain spec so the definition is untouched.
func (v *Vehicle) SetDiffLock(lock bool) {
	s := v.Def.Powertrain // copy
	if lock {
		s.FrontDiff.Type, s.RearDiff.Type, s.CenterDiff.Type = pt.Locked, pt.Locked, pt.Locked
	}
	v.PT.Spec = &s
	v.diffLock = lock
}

// DiffLocked reports whether the diff lock is engaged.
func (v *Vehicle) DiffLocked() bool { return v.diffLock }

// Info describes a vehicle definition for menus and HUDs.
type Info struct {
	ID          string     `json:"id"`
	Name        string     `json:"name"`
	Category    string     `json:"category"`
	Description string     `json:"description"`
	MassKg      float64    `json:"mass_kg"`
	Engine      string     `json:"engine"`
	PowerKW     float64    `json:"power_kw"`
	PowerRPM    float64    `json:"power_rpm"`
	TorqueNm    float64    `json:"torque_nm"`
	Drivetrain  string     `json:"drivetrain"`
	Gears       int        `json:"gears"`
	Automatic   bool       `json:"automatic"`
	Suspension  [2]string  `json:"suspension"` // front, rear
	RedlineRPM  float64    `json:"redline_rpm"`
	Color       [3]float32 `json:"color"`
}

// DefInfo summarises a definition.
func DefInfo(d *Def) Info {
	p, rpm := d.Powertrain.Engine.PeakPower()
	maxT := 0.0
	for _, c := range d.Powertrain.Engine.Torque {
		if c.Torque > maxT {
			maxT = c.Torque
		}
	}
	return Info{
		ID: d.ID, Name: d.Name, Category: category(d), Description: d.Description, MassKg: d.Mass,
		Engine: d.Powertrain.Engine.Name, PowerKW: p / 1000, PowerRPM: rpm, TorqueNm: maxT,
		Drivetrain: d.Powertrain.Layout.String(), Gears: len(d.Powertrain.Gears),
		Automatic: d.Powertrain.Automatic, RedlineRPM: d.Powertrain.Engine.RedlineRPM,
		Suspension: [2]string{d.Front.Type.String(), d.Rear.Type.String()}, Color: d.Color,
	}
}

// CameraPoints returns the driver's eye and the hood camera position in
// body-local coordinates relative to the centre of mass (which is what
// telemetry pos/rot describe).
func (v *Vehicle) CameraPoints() (eye, hood [3]float64) {
	sh := v.Def.Shape
	com := v.restCOM
	ep := eyePoint(sh)
	e := [3]float64{ep.X, ep.Y, ep.Z}
	h := [3]float64{sh.CabinFront + 0.35, 0, sh.HoodZ + 0.22}
	for i, c := range [3]float64{com.X, com.Y, com.Z} {
		e[i] -= c
		h[i] -= c
	}
	return e, h
}

// InfoJSON returns the definition info plus live settings as JSON.
func (v *Vehicle) InfoJSON() []byte {
	eye, hood := v.CameraPoints()
	out := struct {
		Info
		Assists   Assists    `json:"assists"`
		DiffLock  bool       `json:"diff_lock"`
		AutoTrans bool       `json:"automatic_now"`
		Eye       [3]float64 `json:"cockpit_eye"`
		HoodCam   [3]float64 `json:"hood_camera"`
		Length    float64    `json:"length"`
	}{DefInfo(v.Def), v.Assists, v.diffLock, v.PT.Automatic, eye, hood,
		v.Def.Shape.Wheelbase + v.Def.Shape.FrontOverhang + v.Def.Shape.RearOverhang}
	b, _ := json.Marshal(out)
	return b
}

// Build exposes the generated structure (anchors and decor for renderers).
func (v *Vehicle) Build() *BodyBuild { return v.build }

func category(d *Def) string {
	if d.Category == "" {
		return CategoryCar
	}
	return d.Category
}
