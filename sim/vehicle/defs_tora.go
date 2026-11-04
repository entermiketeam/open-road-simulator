package vehicle

import (
	. "openroad/sim/mathx"
	pt "openroad/sim/powertrain"
)

// Kestrel Tora: a fictional 1990s Japanese compact family on one platform
// (shared engines, front structure, wheels, lamps and interior parts) in
// four bodies, each generated with its own geometry and structure: a
// three-door hatchback, a five-door wagon with a long roof, a two-door
// pickup with a separate open bed, tailgate and leaf-sprung rear axle, and
// a short lifted four-wheel-drive off-roader. Angular panels, a slim slot
// grille between wedge lamps, block tail lamps.

func toraEngine(name string, peak float64) pt.EngineSpec {
	return pt.EngineSpec{Name: name, IdleRPM: 850, RedlineRPM: 7000, LimiterRPM: 7300,
		Inertia: 0.11, FrictionBase: 8, FrictionPerK: 4, ThrottleSpeed: 10,
		Torque: []pt.CurvePoint{{RPM: 1000, Torque: peak * 0.68}, {RPM: 2500, Torque: peak * 0.86}, {RPM: 4000, Torque: peak * 0.97},
			{RPM: 5200, Torque: peak}, {RPM: 6500, Torque: peak * 0.9}, {RPM: 7300, Torque: peak * 0.76}}}
}

func toraLook(grille, interior string, extras ...string) Look {
	return Look{Grille: grille, Headlight: "tora_wedge", Taillight: "tora_block", Mirror: "square", Interior: interior,
		Extras: extras, HeadlightY: 0.66, HeadlightDZ: 0.02, TaillightY: 0.78,
		Chrome: V3c(0.55, 0.55, 0.57), Trim: V3c(0.07, 0.07, 0.075), Cabin: V3c(0.2, 0.2, 0.22),
		Seat: V3c(0.3, 0.3, 0.34), Accent: V3c(0.85, 0.12, 0.1), RimColor: V3c(0.72, 0.72, 0.74), Spokes: 4}
}

func init() {
	road := roadTire(0.95, 0.29)
	road.NominalLoad = 3200
	axleF := AxleDef{HalfTrack: 0.72, Radius: 0.29, Width: 0.185, WheelMass: 16, Type: Independent,
		Travel: 0.16, StaticFrac: 0.45, SpringK: 26e3, BumpC: 2000, ReboundC: 3000, BumpStopK: 2.5e5,
		ARB: 9e3, CamberGain: -0.7, StaticCamber: deg(-0.8), StaticToe: deg(0.1), Steered: true, Tire: road}
	axleR := AxleDef{HalfTrack: 0.71, Radius: 0.29, Width: 0.185, WheelMass: 16, Type: Independent,
		Travel: 0.16, StaticFrac: 0.45, SpringK: 24e3, BumpC: 1900, ReboundC: 2800, BumpStopK: 2.5e5,
		ARB: 5e3, CamberGain: -0.6, StaticToe: deg(0.15), Tire: road}
	fwd := func(e pt.EngineSpec, final float64) pt.Spec {
		return pt.Spec{Engine: e, Gears: []float64{3.3, 1.9, 1.3, 1.0, 0.8}, Reverse: 3.2, FinalDrive: final, ShiftTime: 0.32,
			Automatic: true, Layout: pt.FWD, FrontDiff: pt.DiffSpec{Type: pt.Open},
			ClutchTorque: 300, BrakeFront: 1400, BrakeRear: 700, Handbrake: 1300}
	}

	// Tora hatchback: three doors, short tail, glass hatch.
	register(&Def{
		ID: "tora_hatch", Name: "Kestrel Tora Hatchback",
		Description: "1990s Japanese compact hatchback: 1.6 L DOHC, FWD, 960 kg, three doors. Light and eager.",
		Mass:        960, EngineMass: 120, EngineX: 1.3,
		Shape: BodyShape{Wheelbase: 2.4, FrontOverhang: 0.72, RearOverhang: 0.52, HalfWidth: 0.83,
			FloorZ: 0.19, NoseZ: 0.6, HoodZ: 0.84, BeltZ: 0.92, RoofZ: 1.4, DeckZ: 0.95, TailZ: 0.93,
			CabinFront: 0.68, RoofFront: 0.06, RoofRear: -1.52, CabinRear: -1.72, RoofInset: 0.11, Spacing: 0.42},
		Stiffness: 1, Strength: 0.9,
		Front: axleF, Rear: axleR,
		Powertrain: fwd(toraEngine("1.6 L DOHC 16V", 150), 4.1),
		MaxSteer:   deg(37), SteerSpeed: deg(130), Ackermann: 0.85, DragArea: 0.32 * 1.95, LiftArea: -0.03,
		Color: [3]float32{0.75, 0.1, 0.08}, Look: toraLook("tora_slot", "tora_h"),
	})

	// Tora wagon: longer wheelbase, five doors, roof to the tail, cargo area.
	register(&Def{
		ID: "tora_wagon", Name: "Kestrel Tora Wagon",
		Description: "Five-door Tora estate: longer wheelbase, long roof and a big cargo area. 1.8 L DOHC, FWD.",
		Mass:        1090, EngineMass: 130, EngineX: 1.38,
		Shape: BodyShape{Wheelbase: 2.56, FrontOverhang: 0.72, RearOverhang: 0.82, HalfWidth: 0.83,
			FloorZ: 0.19, NoseZ: 0.6, HoodZ: 0.84, BeltZ: 0.92, RoofZ: 1.44, DeckZ: 0.95, TailZ: 0.94,
			CabinFront: 0.76, RoofFront: 0.14, RoofRear: -1.96, CabinRear: -2.1, RoofInset: 0.1,
			FourDoor: true, DoorSplit: -0.42, Spacing: 0.42},
		Stiffness: 1, Strength: 0.95,
		Front: axleF, Rear: AxleDef{HalfTrack: 0.71, Radius: 0.29, Width: 0.185, WheelMass: 18, Type: SolidAxle,
			Travel: 0.18, StaticFrac: 0.42, SpringK: 30e3, BumpC: 2200, ReboundC: 3200, BumpStopK: 3e5, ARB: 4e3, Tire: road},
		Powertrain: fwd(toraEngine("1.8 L DOHC 16V", 168), 4.0),
		MaxSteer:   deg(36), SteerSpeed: deg(120), Ackermann: 0.85, DragArea: 0.34 * 2.05, LiftArea: -0.03,
		Color: [3]float32{0.2, 0.36, 0.55}, Look: toraLook("tora_bar", "tora_w", "roof_rails"),
	})

	// Tora pickup: two-door cab, separate open bed with tailgate, RWD,
	// leaf-sprung solid rear axle, raised and stiffer for payload.
	ut := roadTire(0.92, 0.31)
	ut.NominalLoad = 3800
	ut.LooseBias = 0.3
	register(&Def{
		ID: "tora_pickup", Name: "Kestrel Tora Pickup",
		Description: "Two-door Tora pickup: separate 1.9 m bed and tailgate, leaf-sprung rear axle, RWD, 600 kg payload.",
		Mass:        1180, EngineMass: 140, EngineX: 1.5,
		Shape: BodyShape{Wheelbase: 2.85, FrontOverhang: 0.74, RearOverhang: 1.05, HalfWidth: 0.84,
			FloorZ: 0.34, NoseZ: 0.74, HoodZ: 0.96, BeltZ: 1.02, RoofZ: 1.56, DeckZ: 1.0, TailZ: 0.98,
			CabinFront: 1.0, RoofFront: 0.42, RoofRear: -0.3, CabinRear: -0.3, RoofInset: 0.08,
			OpenBed: true, Spacing: 0.45},
		Stiffness: 1.1, Strength: 1.1,
		Front: AxleDef{HalfTrack: 0.74, Radius: 0.31, Width: 0.195, WheelMass: 20, Type: Independent,
			Travel: 0.18, StaticFrac: 0.45, SpringK: 30e3, BumpC: 2300, ReboundC: 3400, BumpStopK: 3e5,
			ARB: 9e3, CamberGain: -0.5, StaticToe: deg(0.1), Steered: true, Tire: ut},
		Rear: AxleDef{HalfTrack: 0.73, Radius: 0.31, Width: 0.195, WheelMass: 32, Type: SolidAxle,
			Travel: 0.21, StaticFrac: 0.3, SpringK: 48e3, BumpC: 2600, ReboundC: 3800, BumpStopK: 4e5, Tire: ut},
		Powertrain: pt.Spec{Engine: toraEngine("2.0 L DOHC 16V", 185),
			Gears: []float64{3.9, 2.2, 1.45, 1.0, 0.82}, Reverse: 3.8, FinalDrive: 4.3, ShiftTime: 0.35,
			Automatic: true, Layout: pt.RWD, RearDiff: pt.DiffSpec{Type: pt.Open},
			ClutchTorque: 340, BrakeFront: 1700, BrakeRear: 1100, Handbrake: 1600},
		MaxSteer: deg(37), SteerSpeed: deg(110), Ackermann: 0.9, DragArea: 0.42 * 2.3, LiftArea: -0.05,
		Color: [3]float32{0.88, 0.86, 0.8}, Look: toraLook("tora_grid", "tora_p"),
	})

	// Tora off-road: short three-door 4x4, solid axles, lifted, all-terrains.
	at := roadTire(0.88, 0.36)
	at.LooseBias = 1
	at.PeakSlipRatio = 0.13
	at.NominalLoad = 3800
	at.VerticalK = 2.2e5
	register(&Def{
		ID: "tora_offroad", Name: "Kestrel Tora Off-road",
		Description: "Short-wheelbase Tora 4x4: lifted on solid axles, all-terrain tyres, low-range gearing, bull bar and spare wheel.",
		Mass:        1290, EngineMass: 140, EngineX: 1.3,
		Shape: BodyShape{Wheelbase: 2.3, FrontOverhang: 0.68, RearOverhang: 0.66, HalfWidth: 0.85,
			FloorZ: 0.44, NoseZ: 0.92, HoodZ: 1.08, BeltZ: 1.12, RoofZ: 1.76, DeckZ: 1.12, TailZ: 1.1,
			CabinFront: 0.72, RoofFront: 0.22, RoofRear: -1.74, CabinRear: -1.81, RoofInset: 0.07, Spacing: 0.42},
		Stiffness: 1.15, Strength: 1.15,
		Front: AxleDef{HalfTrack: 0.74, Radius: 0.36, Width: 0.225, WheelMass: 26, Type: SolidAxle,
			Travel: 0.26, StaticFrac: 0.45, SpringK: 30e3, BumpC: 2400, ReboundC: 3400, BumpStopK: 3e5,
			ARB: 3e3, StaticToe: deg(0.1), Steered: true, Tire: at},
		Rear: AxleDef{HalfTrack: 0.74, Radius: 0.36, Width: 0.225, WheelMass: 28, Type: SolidAxle,
			Travel: 0.27, StaticFrac: 0.45, SpringK: 32e3, BumpC: 2400, ReboundC: 3400, BumpStopK: 3e5,
			ARB: 1.5e3, Tire: at},
		Powertrain: pt.Spec{Engine: toraEngine("2.0 L DOHC 16V", 185),
			Gears: []float64{4.3, 2.4, 1.5, 1.0, 0.82}, Reverse: 4.2, FinalDrive: 4.9, ShiftTime: 0.35,
			Automatic: true, Layout: pt.AWD, FrontSplit: 0.45,
			FrontDiff:    pt.DiffSpec{Type: pt.Open},
			RearDiff:     pt.DiffSpec{Type: pt.LSD, Preload: 60, LockRatio: 0.35},
			CenterDiff:   pt.DiffSpec{Type: pt.LSD, Preload: 150, LockRatio: 0.5},
			ClutchTorque: 340, BrakeFront: 1700, BrakeRear: 1100, Handbrake: 1600},
		MaxSteer: deg(36), SteerSpeed: deg(110), Ackermann: 0.9, DragArea: 0.45 * 2.4, LiftArea: -0.05,
		AssistLatG: 0.6,
		Color:      [3]float32{0.3, 0.38, 0.2}, Look: toraLook("tora_guard", "tora_o", "bull_bar", "spare_wheel"),
	})
}

// toraGrille: the family face, a slim black slot between the lamps with a
// red badge, different on each body.
func (bb *BodyBuild) toraGrille(l Look, a int, c Vec3, nose *station) bool {
	k := bb.kit(a)
	h := nose.topZ - nose.floorZ
	w := nose.hw * 0.48
	switch l.Grille {
	case "tora_slot": // hatchback: a single slot
		k.box(c, V(0.02, w, h*0.05), QuatIdent, colBlack, "")
	case "tora_bar": // wagon: slot with a chrome bar
		k.box(c, V(0.02, w, h*0.07), QuatIdent, colBlack, "")
		k.box(c.Add(V(0.012, 0, 0)), V(0.01, w, 0.008), QuatIdent, l.Chrome, "")
	case "tora_grid": // pickup: taller slotted grille
		k.box(c, V(0.02, w, h*0.12), QuatIdent, colBlack, "")
		for i := -2; i <= 2; i++ {
			k.box(c.Add(V(0.012, 0, float64(i)*h*0.045)), V(0.008, w, 0.006), QuatIdent, V3c(0.3, 0.3, 0.32), "")
		}
	case "tora_guard": // off-roader: grille with vertical bars and a light bar
		k.box(c, V(0.02, w, h*0.12), QuatIdent, colBlack, "")
		for i := -4; i <= 4; i++ {
			k.box(c.Add(V(0.012, float64(i)*w/4.5, 0)), V(0.008, 0.01, h*0.11), QuatIdent, V3c(0.2, 0.2, 0.22), "")
		}
	default:
		return false
	}
	k.box(c.Add(V(0.024, 0, 0)), V(0.008, 0.04, 0.025), QuatIdent, l.Accent, "") // the T badge
	return true
}

// toraLamps: angular wedge headlamps and block tail lamps.
func (bb *BodyBuild) toraHeadlight(l Look, k kit, p Vec3, ys float64) bool {
	if l.Headlight != "tora_wedge" {
		return false
	}
	q := QuatFromAxisAngle(V(1, 0, 0), ys*0.12)
	k.box(p, V(0.025, 0.15, 0.05), q, colBlack, "")
	k.box(p.Add(V(0.016, ys*0.02, 0.005)), V(0.012, 0.11, 0.035), q, colLens, "emit")
	k.box(p.Add(V(0.014, -ys*0.135, -0.01)), V(0.012, 0.025, 0.03), q, colAmber, "emit")
	return true
}

func (bb *BodyBuild) toraTaillight(l Look, k kit, p Vec3, ys float64) bool {
	if l.Taillight != "tora_block" {
		return false
	}
	k.box(p, V(0.02, 0.09, 0.09), QuatIdent, colBlack, "")
	k.box(p.Add(V(-0.012, 0, 0.03)), V(0.012, 0.08, 0.05), QuatIdent, colRed, "emit")
	k.box(p.Add(V(-0.012, 0, -0.055)), V(0.012, 0.08, 0.025), QuatIdent, colAmber, "emit")
	return true
}
