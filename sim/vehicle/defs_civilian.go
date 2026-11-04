package vehicle

import (
	. "openroad/sim/mathx"
	pt "openroad/sim/powertrain"
)

// Everyday civilian vehicles (mostly seen in traffic, all drivable): a small
// city hatchback, a family estate car and a low-floor city bus.
func init() {
	// Pico 1.3 hatchback: light, front-wheel drive, short overhangs.
	ht := roadTire(0.9, 0.28)
	ht.NominalLoad = 3000
	register(&Def{
		ID: "hatchback", Name: "Pico 1.3 Hatchback",
		Description: "Small city hatchback: 1.3 L turbodiesel, FWD, 980 kg. Nimble, slow, everywhere in traffic.",
		Mass:        980, EngineMass: 120, EngineX: 1.25,
		Shape: BodyShape{Wheelbase: 2.42, FrontOverhang: 0.74, RearOverhang: 0.56, HalfWidth: 0.82,
			FloorZ: 0.2, NoseZ: 0.62, HoodZ: 0.86, BeltZ: 0.95, RoofZ: 1.48, DeckZ: 0.98, TailZ: 0.95,
			CabinFront: 0.72, RoofFront: 0.12, RoofRear: -1.62, CabinRear: -1.77, RoofInset: 0.1,
			FourDoor: true, DoorSplit: -0.28, Spacing: 0.42},
		Stiffness: 0.95, Strength: 0.85,
		Front: AxleDef{HalfTrack: 0.72, Radius: 0.28, Width: 0.175, WheelMass: 15, Type: Independent,
			Travel: 0.16, StaticFrac: 0.45, SpringK: 24e3, BumpC: 1900, ReboundC: 2800, BumpStopK: 2.5e5,
			ARB: 8e3, CamberGain: -0.6, StaticCamber: deg(-0.6), StaticToe: deg(0.1), Steered: true, Tire: ht},
		Rear: AxleDef{HalfTrack: 0.71, Radius: 0.28, Width: 0.175, WheelMass: 15, Type: SolidAxle,
			Travel: 0.17, StaticFrac: 0.45, SpringK: 22e3, BumpC: 1800, ReboundC: 2600, BumpStopK: 2.5e5,
			ARB: 4e3, Tire: ht},
		Powertrain: pt.Spec{
			Engine: pt.EngineSpec{Name: "1.3 L turbodiesel", IdleRPM: 800, RedlineRPM: 4800, LimiterRPM: 5000,
				Inertia: 0.12, FrictionBase: 8, FrictionPerK: 4, ThrottleSpeed: 7,
				Torque: []pt.CurvePoint{{RPM: 1000, Torque: 110}, {RPM: 1750, Torque: 190}, {RPM: 2500, Torque: 190},
					{RPM: 3500, Torque: 165}, {RPM: 4500, Torque: 120}, {RPM: 5000, Torque: 95}}},
			Gears: []float64{3.7, 2.0, 1.3, 0.95, 0.76}, Reverse: 3.5, FinalDrive: 3.9, ShiftTime: 0.4,
			Automatic: true, Layout: pt.FWD, FrontDiff: pt.DiffSpec{Type: pt.Open},
			ClutchTorque: 320, BrakeFront: 1300, BrakeRear: 600, Handbrake: 1200,
		},
		MaxSteer: deg(38), SteerSpeed: deg(120), Ackermann: 0.9, DragArea: 0.33 * 2.1, LiftArea: -0.05,
		Color: [3]float32{0.75, 0.62, 0.1},
		Look: Look{Grille: "pico_smile", Headlight: "sealed_rect", Taillight: "corner", Mirror: "square", Interior: "city",
			HeadlightY: 0.66, HeadlightDZ: 0.03, TaillightY: 0.8,
			Chrome: V3c(0.55, 0.55, 0.57), Trim: V3c(0.06, 0.06, 0.065), Cabin: V3c(0.16, 0.16, 0.18),
			Seat: V3c(0.25, 0.26, 0.32), Accent: V3c(0.85, 0.85, 0.85), RimColor: V3c(0.4, 0.4, 0.42), Spokes: 0},
	})

	// Meridian Estate: the sedan's long-roof family version.
	et := roadTire(0.92, 0.31)
	et.PeakSlipAngle = deg(9)
	register(&Def{
		ID: "wagon", Name: "Meridian 2.8 Estate",
		Description: "Family estate car: the Meridian's straight-six with a long roof and a big tailgate. Soft and heavy.",
		Mass:        1470, EngineMass: 190, EngineX: 1.05,
		Shape: BodyShape{Wheelbase: 2.72, FrontOverhang: 0.95, RearOverhang: 1.12, HalfWidth: 0.86,
			FloorZ: 0.27, NoseZ: 0.70, HoodZ: 0.93, BeltZ: 0.96, RoofZ: 1.44, DeckZ: 0.98, TailZ: 0.96,
			CabinFront: 0.55, RoofFront: -0.08, RoofRear: -2.32, CabinRear: -2.48, RoofInset: 0.11,
			FourDoor: true, DoorSplit: -0.55, Spacing: 0.45},
		Stiffness: 1, Strength: 1,
		Front: AxleDef{HalfTrack: 0.74, Radius: 0.31, Width: 0.195, WheelMass: 38, Type: Independent,
			Travel: 0.20, StaticFrac: 0.45, SpringK: 31e3, BumpC: 2400, ReboundC: 3600, BumpStopK: 3e5,
			ARB: 9e3, CamberGain: -0.6, StaticCamber: deg(-0.5), StaticToe: deg(0.1), Steered: true, Tire: et},
		Rear: AxleDef{HalfTrack: 0.74, Radius: 0.31, Width: 0.195, WheelMass: 52, Type: SolidAxle,
			Travel: 0.22, StaticFrac: 0.42, SpringK: 36e3, BumpC: 2400, ReboundC: 3600, BumpStopK: 3e5,
			ARB: 4e3, Tire: et},
		Powertrain: pt.Spec{
			Engine: pt.EngineSpec{Name: "2.8 L straight-six", IdleRPM: 750, RedlineRPM: 5500, LimiterRPM: 5800,
				Inertia: 0.22, FrictionBase: 14, FrictionPerK: 6, ThrottleSpeed: 6,
				Torque: []pt.CurvePoint{{RPM: 1000, Torque: 175}, {RPM: 2000, Torque: 205}, {RPM: 3000, Torque: 222},
					{RPM: 4000, Torque: 214}, {RPM: 5000, Torque: 192}, {RPM: 5800, Torque: 160}}},
			Gears: []float64{2.48, 1.48, 1.0, 0.73}, Reverse: 2.1, FinalDrive: 3.73, ShiftTime: 0.45,
			Automatic: true, Layout: pt.RWD, RearDiff: pt.DiffSpec{Type: pt.Open},
			ClutchTorque: 420, BrakeFront: 1700, BrakeRear: 1000, Handbrake: 1800,
		},
		MaxSteer: deg(36), SteerSpeed: deg(110), Ackermann: 0.8, DragArea: 0.4 * 2.1, LiftArea: -0.1,
		Color: [3]float32{0.2, 0.32, 0.25},
		Look: Look{Grille: "estate_bars", Headlight: "quad_rect", Taillight: "vertical", Mirror: "chrome", Interior: "estate",
			Extras: []string{"roof_rails"}, HeadlightY: 0.66, HeadlightDZ: 0.0, TaillightY: 0.85,
			Chrome: V3c(0.75, 0.75, 0.72), Trim: V3c(0.05, 0.05, 0.05), Cabin: V3c(0.3, 0.24, 0.16),
			Seat: V3c(0.42, 0.33, 0.22), Accent: V3c(0.5, 0.35, 0.18), RimColor: V3c(0.7, 0.7, 0.68), Spokes: 0},
	})

	// Metrolink 12 m city bus: rear diesel, low floor, air suspension.
	bt := roadTire(0.85, 0.5)
	bt.NominalLoad = 26000
	bt.VerticalK = 9e5
	bt.VerticalC = 3000
	register(&Def{
		ID: "bus", Name: "Metrolink City Bus", Order: 1,
		Description: "12 m low-floor city bus: 7.2 L rear diesel, automatic, 11 t. Wide turns, slow and steady.",
		Mass:        11000, EngineMass: 900, EngineX: -3.7,
		Shape: BodyShape{Wheelbase: 5.9, FrontOverhang: 2.65, RearOverhang: 3.35, HalfWidth: 1.25,
			FloorZ: 0.42, NoseZ: 1.25, HoodZ: 1.3, BeltZ: 1.3, RoofZ: 3.0, DeckZ: 1.3, TailZ: 1.3,
			CabinFront: 5.5, RoofFront: 5.32, RoofRear: -6.25, CabinRear: -6.25, RoofInset: 0.05, Spacing: 0.6},
		Stiffness: 1.9, Strength: 1.6, AssistLatG: 0.32,
		Front: AxleDef{HalfTrack: 1.05, Radius: 0.5, Width: 0.3, WheelMass: 120, Type: SolidAxle,
			Travel: 0.14, StaticFrac: 0.45, SpringK: 260e3, BumpC: 12e3, ReboundC: 18e3, BumpStopK: 2e6,
			ARB: 70e3, StaticToe: deg(0.1), Steered: true, Tire: bt},
		Rear: AxleDef{HalfTrack: 0.95, Radius: 0.5, Width: 0.5, WheelMass: 220, Type: SolidAxle,
			Travel: 0.14, StaticFrac: 0.42, SpringK: 380e3, BumpC: 15e3, ReboundC: 22e3, BumpStopK: 2.5e6,
			ARB: 60e3, Tire: bt},
		Powertrain: pt.Spec{
			Engine: pt.EngineSpec{Name: "7.2 L straight-six turbodiesel", IdleRPM: 600, RedlineRPM: 2300, LimiterRPM: 2500,
				Inertia: 1.1, FrictionBase: 45, FrictionPerK: 30, ThrottleSpeed: 4,
				Torque: []pt.CurvePoint{{RPM: 700, Torque: 600}, {RPM: 1100, Torque: 1100}, {RPM: 1500, Torque: 1100},
					{RPM: 1900, Torque: 980}, {RPM: 2200, Torque: 800}, {RPM: 2500, Torque: 600}}},
			Gears: []float64{3.4, 1.9, 1.4, 1.0, 0.75}, Reverse: 4, FinalDrive: 5.4, ShiftTime: 0.6,
			Automatic: true, Layout: pt.RWD, RearDiff: pt.DiffSpec{Type: pt.Open},
			ClutchTorque: 2500, BrakeFront: 9000, BrakeRear: 12000, Handbrake: 15000,
		},
		MaxSteer: deg(44), SteerSpeed: deg(70), Ackermann: 0.9, DragArea: 0.7 * 7.5, LiftArea: 0,
		Color: [3]float32{0.1, 0.45, 0.75},
		Look: Look{Grille: "bus_panel", Headlight: "quad_rect", Taillight: "tall", Mirror: "van", Interior: "bus",
			Extras: []string{"bus_sign", "bus_seats"}, HeadlightY: 0.75, HeadlightDZ: -0.2, TaillightY: 0.82,
			Chrome: V3c(0.7, 0.7, 0.72), Trim: V3c(0.05, 0.05, 0.05), Cabin: V3c(0.25, 0.25, 0.27),
			Seat: V3c(0.15, 0.2, 0.45), Accent: V3c(0.95, 0.75, 0.1), RimColor: V3c(0.75, 0.75, 0.75), Spokes: 10},
	})
}

// civGrille draws the civilian vehicles' noses.
func (bb *BodyBuild) civGrille(l Look, a int, c Vec3, nose *station) bool {
	k := bb.kit(a)
	h := nose.topZ - nose.floorZ
	switch l.Grille {
	case "pico_smile": // small oval intake under a body-colour nose, round badge
		k.box(c.Add(V(0, 0, -h*0.2)), V(0.02, nose.hw*0.45, h*0.08), QuatIdent, colBlack, "")
		k.cyl(c.Add(V(0.02, 0, h*0.05)), V(1, 0, 0), 0.04, 0.008, l.Chrome, "")
	case "estate_bars": // upright chrome frame with vertical bars
		w, ht := nose.hw*0.4, h*0.16
		k.box(c, V(0.02, w, ht), QuatIdent, colBlack, "")
		for i := -6; i <= 6; i++ {
			k.box(c.Add(V(0.012, float64(i)*w/6.5, 0)), V(0.008, 0.008, ht), QuatIdent, l.Chrome, "")
		}
		k.box(c.Add(V(0.015, 0, ht+0.01)), V(0.015, w+0.02, 0.012), QuatIdent, l.Chrome, "")
	case "bus_panel": // flat front: black panel, route number, wipers
		k.box(c.Add(V(0, 0, -h*0.1)), V(0.02, nose.hw*0.7, h*0.12), QuatIdent, colBlack, "")
		k.box(c.Add(V(0.015, 0, -h*0.1)), V(0.008, 0.25, h*0.06), QuatIdent, l.Accent, "")
	default:
		return false
	}
	return true
}

// civExtra builds civilian vehicle extras; false if unknown.
func (bb *BodyBuild) civExtra(def *Def, e string) bool {
	sh := bb.shape
	l := def.Look
	switch e {
	case "roof_rails":
		kr := bb.kit(bb.stationAnchor((sh.RoofFront+sh.RoofRear)/2, true))
		for _, ys := range []float64{1, -1} {
			kr.box(V((sh.RoofFront+sh.RoofRear)/2, ys*(sh.HalfWidth-sh.RoofInset-0.06), sh.RoofZ+0.04), V((sh.RoofFront-sh.RoofRear)/2*0.85, 0.015, 0.02), QuatIdent, l.Chrome, "")
		}
	case "bus_sign": // LED destination sign over the windscreen
		kr := bb.kit(bb.stationAnchor(sh.RoofFront, true))
		kr.box(V(sh.RoofFront+0.12, 0, sh.RoofZ-0.22), V(0.02, sh.HalfWidth-0.25, 0.12), QuatIdent, colBlack, "")
		kr.box(V(sh.RoofFront+0.14, 0, sh.RoofZ-0.22), V(0.004, sh.HalfWidth-0.4, 0.07), QuatIdent, V3c(1.5, 0.75, 0.05), "emit")
	case "bus_seats": // rows of passenger seats and grab poles
		floor := cabFloor(sh) + 0.06
		for x := sh.RoofFront - 2.3; x > bb.xr+0.6; x -= 0.85 {
			kt := bb.kit(bb.stationAnchor(x, false))
			for _, ys := range []float64{1, -1} {
				y := ys * (sh.HalfWidth - 0.45)
				kt.box(V(x, y, floor+0.42), V(0.22, 0.38, 0.05), QuatIdent, l.Seat, "")
				kt.box(V(x-0.22, y, floor+0.75), V(0.04, 0.38, 0.3), QuatIdent, l.Seat, "")
			}
			kt.cyl(V(x+0.3, sh.HalfWidth-0.9, (floor+sh.RoofZ)/2), V(0, 0, 1), 0.02, (sh.RoofZ-floor)/2, V3c(0.9, 0.75, 0.1), "")
		}
	default:
		return false
	}
	return true
}
