package vehicle

import (
	pt "openroad/sim/powertrain"
)

// The Sparrow is a tiny cab-over three-wheel microtruck: one steered wheel
// at the front, a narrow rear axle, a buzzy two-cylinder under the seat and
// barely 650 kg. It is quick to turn, easy to throw around and happy to
// lift a rear wheel (or tip over) when pushed through a corner.
//
// The single front wheel is simulated as a pair of narrow wheels a few
// centimetres apart. Together they act like one wide tyre: their contact
// patches sit almost on the centreline, so the vehicle stands on a tripod
// and rolls over like a real three-wheeler. Keeping the pair lets the
// suspension, driveline, damage and grab systems treat it like any other
// vehicle.
func init() {
	t := roadTire(0.95, 0.24)
	t.NominalLoad = 1800
	t.VerticalK = 1.6e5
	t.VerticalC = 500
	t.PeakSlipAngle = deg(8.5)
	front := t
	front.NominalLoad = 900 // each half of the front wheel
	register(&Def{
		ID: "sparrow", Name: "Sparrow Microtruck",
		Description: "Three-wheel cab-over microtruck: 0.66 L twin, 650 kg, one front wheel. Agile, twitchy and tippy.",
		Mass:        650, EngineMass: 150, EngineX: -0.85,
		Shape: BodyShape{Wheelbase: 1.95, FrontOverhang: 0.42, RearOverhang: 0.62, HalfWidth: 0.70,
			FloorZ: 0.36, NoseZ: 0.76, HoodZ: 0.94, BeltZ: 0.98, RoofZ: 1.66, DeckZ: 0.92, TailZ: 0.90,
			CabinFront: 1.22, RoofFront: 0.98, RoofRear: 0.10, CabinRear: 0.10, RoofInset: 0.07,
			OpenBed: true, Spacing: 0.4},
		Stiffness: 0.9, Strength: 0.75,
		Front: AxleDef{HalfTrack: 0.06, Radius: 0.24, Width: 0.09, WheelMass: 9, Type: Independent,
			Travel: 0.12, StaticFrac: 0.45, SpringK: 9e3, BumpC: 600, ReboundC: 900, BumpStopK: 1.5e5,
			StaticToe: 0, Steered: true, Tire: front},
		Rear: AxleDef{HalfTrack: 0.66, Radius: 0.24, Width: 0.145, WheelMass: 13, Type: SolidAxle,
			Travel: 0.13, StaticFrac: 0.4, SpringK: 26e3, BumpC: 2400, ReboundC: 3600, BumpStopK: 2e5, ARB: 6e3,
			Tire: t},
		Powertrain: pt.Spec{
			Engine: pt.EngineSpec{Name: "0.66 L twin", IdleRPM: 950, RedlineRPM: 7200, LimiterRPM: 7500,
				Inertia: 0.06, FrictionBase: 4, FrictionPerK: 1.6, ThrottleSpeed: 12,
				Torque: []pt.CurvePoint{{RPM: 1000, Torque: 38}, {RPM: 2500, Torque: 52}, {RPM: 4000, Torque: 58},
					{RPM: 5500, Torque: 55}, {RPM: 6800, Torque: 47}, {RPM: 7500, Torque: 40}}},
			Gears: []float64{3.6, 2.2, 1.45, 1.0}, Reverse: 3.4, FinalDrive: 4.9, ShiftTime: 0.3,
			Automatic: true, Layout: pt.RWD, RearDiff: pt.DiffSpec{Type: pt.Open},
			ClutchTorque: 160, BrakeFront: 450, BrakeRear: 420, Handbrake: 700,
		},
		MaxSteer: deg(42), SteerSpeed: deg(150), AssistLatG: 0.42, Ackermann: 0, DragArea: 0.5 * 1.9, LiftArea: -0.05,
		Color: [3]float32{0.42, 0.72, 0.62},
		Look: Look{Grille: "beak", Headlight: "round", Taillight: "corner", Mirror: "chrome", Interior: "micro",
			Extras: []string{"bed_cage"}, HeadlightY: 0.74, HeadlightDZ: 0.06, TaillightY: 0.86,
			Chrome: V3c(0.8, 0.8, 0.76), Trim: V3c(0.93, 0.9, 0.8), Cabin: V3c(0.85, 0.82, 0.72),
			Seat: V3c(0.55, 0.2, 0.12), Accent: V3c(0.93, 0.9, 0.8), RimColor: V3c(0.93, 0.9, 0.8), Spokes: 0},
		Upgrade: sparrowTuned,
	})
}

// sparrowTuned is the permanent handling upgrade earned in the secret
// Sparrow Challenge: a wide-track rear axle on wider tyres (it tips over
// later), stickier tyres, firmer springs, a stiffer rear anti-roll bar,
// sharper steering, bigger brakes and a little more power.
func sparrowTuned(d *Def) {
	d.Name = "Sparrow Microtruck ★"
	d.Description = "Challenge-tuned Sparrow: wide-track rear axle, sticky tyres, firm springs, sharper steering."
	for _, a := range []*AxleDef{&d.Front, &d.Rear} {
		a.Tire.Mu *= 1.1
		a.SpringK *= 1.3
		a.BumpC *= 1.25
		a.ReboundC *= 1.25
	}
	d.Rear.ARB *= 2
	d.SteerSpeed = deg(190)
	d.AssistLatG = 0.5
	d.Rear.HalfTrack = 0.76 // wide-track rear axle kit
	d.Rear.Width = 0.175
	d.Powertrain.BrakeFront *= 1.3
	d.Powertrain.BrakeRear *= 1.3
	d.Powertrain.Engine.Torque = append([]pt.CurvePoint(nil), d.Powertrain.Engine.Torque...)
	for i := range d.Powertrain.Engine.Torque {
		d.Powertrain.Engine.Torque[i].Torque *= 1.1
	}
}

// Upgraded returns a copy of the definition with its upgrade applied, or
// the definition itself if it has none.
func (d *Def) Upgraded() *Def {
	if d.Upgrade == nil {
		return d
	}
	c := *d
	c.Look.Extras = append([]string(nil), d.Look.Extras...)
	d.Upgrade(&c)
	c.Upgrade = nil
	return &c
}
