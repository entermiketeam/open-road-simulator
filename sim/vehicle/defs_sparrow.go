package vehicle

import (
	. "openroad/sim/mathx"
	pt "openroad/sim/powertrain"
)

// The Sparrow is a tiny cab-over three-wheel microtruck: one steered wheel
// at the front, a narrow rear axle, a buzzy two-cylinder under the seat and
// barely 650 kg. It is quick to turn, easy to throw around and happy to
// lift a rear wheel (or tip over) when pushed through a corner.
//
// The single front wheel is one wheel on the centreline (AxleDef.Single):
// it is built as two halves at the same point, each with half the tyre,
// so the vehicle stands on a tripod and rolls over like a real
// three-wheeler, while the suspension, driveline, damage and grab systems
// treat it like any other axle. Renderers draw one full wheel.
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
		Mass:        650, EngineMass: 150, EngineX: -0.94, // set back to keep the original balance with the longer box nose
		// Box front: a short flat hood over the front wheel and a square,
		// upright fascia (grille between square lamps over a full bumper).
		Shape: BodyShape{Wheelbase: 1.95, FrontOverhang: 0.56, RearOverhang: 0.62, HalfWidth: 0.70,
			FloorZ: 0.36, NoseZ: 0.92, HoodZ: 0.95, BeltZ: 0.98, RoofZ: 1.66, DeckZ: 0.92, TailZ: 0.90,
			CabinFront: 1.2, RoofFront: 1.0, RoofRear: 0.10, CabinRear: 0.10, RoofInset: 0.07,
			OpenBed: true, BoxNose: true, Spacing: 0.4},
		Stiffness: 0.9, Strength: 0.75,
		Front: AxleDef{Single: true, HalfTrack: 0.06, Radius: 0.24, Width: 0.0725, WheelMass: 9, Type: Independent,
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
			// A mild limited-slip rear axle: with an open one, the inner rear
			// wheel lifted in a corner spun up (and its partner backwards) and
			// slammed back onto the road, jerking the microtruck about.
			Automatic: true, Layout: pt.RWD, RearDiff: pt.DiffSpec{Type: pt.LSD, Preload: 25, LockRatio: 0.35},
			ClutchTorque: 160, BrakeFront: 450, BrakeRear: 420, Handbrake: 700,
		},
		MaxSteer: deg(42), SteerSpeed: deg(150), AssistLatG: 0.36, Ackermann: 0, DragArea: 0.5 * 1.9, LiftArea: -0.05,
		Color: [3]float32{0.42, 0.72, 0.62},
		Look: Look{Grille: "box_micro", Headlight: "square_inset", Taillight: "corner", Mirror: "chrome", Interior: "micro",
			Extras: []string{"bed_cage"}, HeadlightY: 0.72, HeadlightDZ: 0, TaillightY: 0.86,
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
	d.AssistLatG = 0.44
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

// sparrowGrille is the Sparrow's box-front fascia: a recessed rectangular
// grille with horizontal slats and a chrome surround between the lamps, and
// a full-width bumper with rubber strip, wrap-around corners, indicators
// and a tow eye. The grille rides on the grille unit; the bumper bar is
// anchored to the bumper station, so each comes off with its own part.
func (bb *BodyBuild) sparrowGrille(l Look, a int, c Vec3, nose *station) bool {
	if l.Grille != "box_micro" {
		return false
	}
	k := bb.kit(a)
	w, ht := nose.hw*0.47, 0.085
	k.box(c.Add(V(-0.015, 0, 0)), V(0.025, w, ht), QuatIdent, colBlack, "") // recess
	for i := 0; i < 5; i++ {
		z := -ht + (float64(i)+0.5)*2*ht/5
		k.box(c.Add(V(0.006, 0, z)), V(0.01, w-0.01, 0.007), QuatIdent, scaleCol(l.Trim, 0.5), "")
	}
	for _, s := range []float64{-1, 1} {
		k.box(c.Add(V(0.012, 0, s*(ht+0.008))), V(0.014, w+0.016, 0.009), QuatIdent, l.Chrome, "")
		k.box(c.Add(V(0.012, s*(w+0.008), 0)), V(0.014, 0.009, ht+0.017), QuatIdent, l.Chrome, "")
	}
	k.box(c.Add(V(0.03, 0, 0)), V(0.008, 0.06, 0.028), QuatIdent, l.Accent, "") // square badge
	k.box(c.Add(V(0.035, 0, 0)), V(0.004, 0.045, 0.016), QuatIdent, l.Seat, "")

	// Bumper bar across the lower fascia.
	kb := bb.kit(bb.anchor(nose.F[0], nose.F[1], nose.M[0]))
	zb := nose.floorZ + 0.1
	hw := nose.hw + 0.02
	x := bb.xf + 0.045
	kb.box(V(x, 0, zb), V(0.045, hw, 0.075), QuatIdent, V3c(0.1, 0.1, 0.105), "")
	kb.box(V(x+0.047, 0, zb+0.01), V(0.004, hw-0.03, 0.018), QuatIdent, colRubber, "") // rubber strip
	kb.box(V(x+0.03, 0, zb-0.075), V(0.03, hw-0.06, 0.012), QuatIdent, colBlack, "")   // lower lip
	for _, s := range []float64{-1, 1} {
		kb.box(V(x-0.1, s*(hw-0.02), zb), V(0.1, 0.025, 0.075), QuatIdent, V3c(0.1, 0.1, 0.105), "") // wrap-around corners
		kb.box(V(x+0.046, s*(hw-0.14), zb+0.045), V(0.006, 0.07, 0.018), QuatIdent, colAmber, "emit").animate(map[float64]string{1: "signal_l", -1: "signal_r"}[s], V(x, 0, zb), V(1, 0, 0))
	}
	kb.cyl(V(x+0.05, -hw*0.55, zb-0.04), V(1, 0, 0), 0.018, 0.02, l.Chrome, "") // tow eye
	return true
}
