package vehicle

import (
	pt "openroad/sim/powertrain"
)

// Trucks and the trailer.
//
// The three trucks are built by the same body generator as the cars, with a
// few shape options for heavy vehicles: the body sits above the wheels
// (HighBody), the cab floor is raised over the frame (CabFloorZ) and the
// part of the roofed body behind the cab is a closed cargo or equipment
// body instead of glass (CargoFront). Each carries a tow hitch behind its
// frame; only vehicles with a hitch can tow the trailer (see world/hitch.go).
//
// The trailer is a vehicle definition too (Category trailer): a dropside
// tandem-axle body on a drawbar, with no engine, no cabin and no steering.
// It is spawned on its own and is never driven.

// Categories.
const (
	CategoryCar     = "car"
	CategoryTruck   = "truck"
	CategoryTrailer = "trailer"
)

// DrawbarLength is how far a trailer's coupling eye reaches ahead of its
// body (m).
const DrawbarLength = 1.4

func init() {
	tt := roadTire(0.85, 0.5)
	tt.NominalLoad = 22000
	tt.VerticalK = 9e5
	tt.VerticalC = 3000
	tt.PeakSlipAngle = deg(7)
	tt.LooseBias = 0.3
	diesel := func(name string, idle, peakNm float64) pt.EngineSpec {
		return pt.EngineSpec{Name: name, IdleRPM: idle, RedlineRPM: 2300, LimiterRPM: 2500,
			Inertia: 1.1, FrictionBase: 45, FrictionPerK: 30, ThrottleSpeed: 4,
			Torque: []pt.CurvePoint{{RPM: 700, Torque: peakNm * 0.55}, {RPM: 1100, Torque: peakNm}, {RPM: 1500, Torque: peakNm},
				{RPM: 1900, Torque: peakNm * 0.88}, {RPM: 2200, Torque: peakNm * 0.72}, {RPM: 2500, Torque: peakNm * 0.55}}}
	}
	gears := []float64{4.7, 2.6, 1.8, 1.3, 1.0, 0.75}

	// 7. Cab-over box truck: flat front, the cab above the engine and the
	//    front axle, a tall box body behind it.
	register(&Def{
		ID: "truck_cabover", Name: "Brennan C75 Box Truck", Category: CategoryTruck,
		Description: "7.5 t cab-over box truck: 6.7 L diesel under the cab, flat front, 5 m cargo box, tow hitch.",
		Mass:        7500, EngineMass: 700, EngineX: 1.9,
		Shape: BodyShape{Wheelbase: 4.2, FrontOverhang: 1.3, RearOverhang: 2.0, HalfWidth: 1.2,
			FloorZ: 1.0, CabFloorZ: 1.28, NoseZ: 2.0, HoodZ: 2.05, BeltZ: 2.08, RoofZ: 3.05, DeckZ: 2.08, TailZ: 2.08,
			CabinFront: 3.28, RoofFront: 3.05, RoofRear: -4.1, CabinRear: -4.1, RoofInset: 0.05,
			HighBody: true, CargoFront: 1.15, Spacing: 0.55},
		Stiffness: 1.5, Strength: 1.7, FrontShare: 0.45,
		Front: AxleDef{HalfTrack: 0.98, Radius: 0.5, Width: 0.3, WheelMass: 110, Type: SolidAxle,
			Travel: 0.16, StaticFrac: 0.45, SpringK: 240e3, BumpC: 11e3, ReboundC: 16e3, BumpStopK: 2e6,
			ARB: 60e3, StaticToe: deg(0.1), Steered: true, Tire: tt},
		Rear: AxleDef{HalfTrack: 0.9, Radius: 0.5, Width: 0.5, WheelMass: 200, Type: SolidAxle,
			Travel: 0.18, StaticFrac: 0.4, SpringK: 300e3, BumpC: 13e3, ReboundC: 19e3, BumpStopK: 2.5e6,
			ARB: 50e3, Tire: tt},
		Powertrain: pt.Spec{
			Engine: diesel("6.7 L straight-six turbodiesel", 650, 1000),
			Gears:  gears, Reverse: 4.5, FinalDrive: 4.1, ShiftTime: 0.5,
			Automatic: true, Layout: pt.RWD, RearDiff: pt.DiffSpec{Type: pt.Open},
			ClutchTorque: 2500, BrakeFront: 7000, BrakeRear: 9000, Handbrake: 12000,
		},
		MaxSteer: deg(40), SteerSpeed: deg(80), AssistLatG: 0.36, Ackermann: 0.9, DragArea: 0.75 * 7.5, LiftArea: 0,
		Color: [3]float32{0.88, 0.88, 0.86},
		Look: Look{Grille: "cabover", Headlight: "quad_rect", Taillight: "tall", Mirror: "truck", Interior: "cabover",
			Extras: []string{"truck_steps", "fuel_tank", "box_body", "sun_visor", "mudflaps"}, HeadlightY: 0.72, HeadlightDZ: -0.35, TaillightY: 0.8,
			Chrome: V3c(0.7, 0.7, 0.72), Trim: V3c(0.05, 0.05, 0.05), Cabin: V3c(0.18, 0.18, 0.19),
			Seat: V3c(0.12, 0.13, 0.16), Accent: V3c(0.05, 0.25, 0.6), RimColor: V3c(0.75, 0.75, 0.75), Spokes: 10},
	})

	// 8. Conventional (long-hood) truck: the engine ahead of the cab under
	//    a long hood, a dropside flatbed behind.
	register(&Def{
		ID: "truck_conventional", Name: "Ironside 9000 Flatbed", Category: CategoryTruck,
		Description: "9.5 t long-hood conventional truck: 9.0 L six-cylinder diesel, dropside flatbed, tow hitch.",
		Mass:        9500, EngineMass: 950, EngineX: 2.45,
		Shape: BodyShape{Wheelbase: 4.6, FrontOverhang: 1.3, RearOverhang: 1.9, HalfWidth: 1.22,
			FloorZ: 0.98, CabFloorZ: 1.32, NoseZ: 1.8, HoodZ: 1.95, BeltZ: 2.12, RoofZ: 2.9, DeckZ: 1.5, TailZ: 1.5,
			CabinFront: 1.4, RoofFront: 1.05, RoofRear: -0.8, CabinRear: -0.8, RoofInset: 0.06,
			OpenBed: true, HighBody: true, Spacing: 0.55},
		Stiffness: 1.6, Strength: 1.8, FrontShare: 0.5,
		Front: AxleDef{HalfTrack: 1.0, Radius: 0.52, Width: 0.31, WheelMass: 120, Type: SolidAxle,
			Travel: 0.17, StaticFrac: 0.45, SpringK: 300e3, BumpC: 13e3, ReboundC: 19e3, BumpStopK: 2.5e6,
			ARB: 70e3, StaticToe: deg(0.1), Steered: true, Tire: tt},
		Rear: AxleDef{HalfTrack: 0.92, Radius: 0.52, Width: 0.52, WheelMass: 220, Type: SolidAxle,
			Travel: 0.18, StaticFrac: 0.4, SpringK: 320e3, BumpC: 14e3, ReboundC: 20e3, BumpStopK: 2.5e6,
			ARB: 50e3, Tire: tt},
		Powertrain: pt.Spec{
			Engine: diesel("9.0 L straight-six turbodiesel", 600, 1650),
			Gears:  gears, Reverse: 4.5, FinalDrive: 4.3, ShiftTime: 0.55,
			Automatic: true, Layout: pt.RWD, RearDiff: pt.DiffSpec{Type: pt.Open},
			ClutchTorque: 3800, BrakeFront: 9000, BrakeRear: 11000, Handbrake: 14000,
		},
		MaxSteer: deg(38), SteerSpeed: deg(75), AssistLatG: 0.42, Ackermann: 0.9, DragArea: 0.8 * 7, LiftArea: 0,
		Color: [3]float32{0.62, 0.08, 0.06},
		Look: Look{Grille: "truck_bars", Headlight: "round", Taillight: "vertical", Mirror: "truck", Interior: "hauler",
			Extras: []string{"truck_steps", "fuel_tank", "exhaust_stack", "headache_rack", "air_horns", "mudflaps"}, HeadlightY: 0.82, HeadlightDZ: 0.05, TaillightY: 0.85,
			Chrome: V3c(0.85, 0.85, 0.83), Trim: V3c(0.05, 0.05, 0.05), Cabin: V3c(0.22, 0.18, 0.15),
			Seat: V3c(0.35, 0.22, 0.14), Accent: V3c(0.85, 0.85, 0.83), RimColor: V3c(0.85, 0.85, 0.83), Spokes: 10},
	})

	// Dump truck: the long-hood chassis with a longer wheelbase, stiffer
	// rear springs for the load and a hydraulic tipping body (tipper.go)
	// worked from two buttons on the left side of the chassis.
	register(&Def{
		ID: "truck_dump", Name: "Ironside 9000 Tipper", Category: CategoryTruck,
		Description: "12.5 t long-hood dump truck: 9.0 L diesel, hydraulic tipping body (green / red buttons on the left side, from outside), loaded with rock.",
		Mass:        12500, EngineMass: 950, EngineX: 2.75,
		Shape: BodyShape{Wheelbase: 4.9, FrontOverhang: 1.3, RearOverhang: 1.15, HalfWidth: 1.22,
			FloorZ: 0.98, CabFloorZ: 1.32, NoseZ: 1.8, HoodZ: 1.95, BeltZ: 2.12, RoofZ: 2.9, DeckZ: 1.25, TailZ: 1.25,
			CabinFront: 1.65, RoofFront: 1.3, RoofRear: -0.5, CabinRear: -0.5, RoofInset: 0.06,
			OpenBed: true, HighBody: true, Spacing: 0.55},
		Stiffness: 1.6, Strength: 1.8,
		Front: AxleDef{HalfTrack: 1.0, Radius: 0.52, Width: 0.31, WheelMass: 120, Type: SolidAxle,
			Travel: 0.17, StaticFrac: 0.45, SpringK: 320e3, BumpC: 14e3, ReboundC: 20e3, BumpStopK: 2.5e6,
			ARB: 70e3, StaticToe: deg(0.1), Steered: true, Tire: tt},
		Rear: AxleDef{HalfTrack: 0.92, Radius: 0.52, Width: 0.52, WheelMass: 240, Type: SolidAxle,
			Travel: 0.2, StaticFrac: 0.35, SpringK: 480e3, BumpC: 18e3, ReboundC: 26e3, BumpStopK: 3.5e6,
			ARB: 80e3, Tire: tt},
		Powertrain: pt.Spec{
			Engine: diesel("9.0 L straight-six turbodiesel", 600, 1750),
			Gears:  gears, Reverse: 4.5, FinalDrive: 4.9, ShiftTime: 0.55,
			Automatic: true, Layout: pt.RWD, RearDiff: pt.DiffSpec{Type: pt.Open},
			ClutchTorque: 4000, BrakeFront: 11000, BrakeRear: 16000, Handbrake: 18000,
		},
		MaxSteer: deg(37), SteerSpeed: deg(70), AssistLatG: 0.38, Ackermann: 0.9, DragArea: 0.85 * 7.5, LiftArea: 0,
		Color: [3]float32{0.9, 0.55, 0.06},
		Look: Look{Grille: "tipper_guard", Headlight: "round", Taillight: "vertical", Mirror: "truck", Interior: "tipper",
			Extras: []string{"truck_steps", "fuel_tank", "exhaust_stack", "air_horns", "mudflaps"}, HeadlightY: 0.82, HeadlightDZ: 0.05, TaillightY: 0.85,
			Chrome: V3c(0.8, 0.8, 0.78), Trim: V3c(0.05, 0.05, 0.05), Cabin: V3c(0.22, 0.2, 0.17),
			Seat: V3c(0.2, 0.2, 0.22), Accent: V3c(0.1, 0.1, 0.1), RimColor: V3c(0.7, 0.7, 0.7), Spokes: 10},
		Tipper: &TipperSpec{Height: 1.0, Mass: 2400, MaxAngle: deg(52), RaiseTime: 12, LowerTime: 9, Load: 3600, LoadRocks: 6},
	})

	// 9. Fire engine: cab-over crew cab, equipment body with roller-shutter
	//    lockers, roof ladder, light bars.
	register(&Def{
		ID: "truck_fire", Name: "Sentinel Fire Engine", Category: CategoryTruck,
		Description: "12 t fire engine: crew cab for six, pump and equipment lockers, roof ladder, emergency lights (N).",
		Mass:        12500, EngineMass: 1000, EngineX: 2.2,
		Shape: BodyShape{Wheelbase: 4.8, FrontOverhang: 1.5, RearOverhang: 2.3, HalfWidth: 1.24,
			FloorZ: 1.02, CabFloorZ: 1.3, NoseZ: 2.0, HoodZ: 2.05, BeltZ: 2.08, RoofZ: 3.0, DeckZ: 2.08, TailZ: 2.08,
			CabinFront: 3.78, RoofFront: 3.55, RoofRear: -4.7, CabinRear: -4.7, RoofInset: 0.05,
			FourDoor: true, DoorSplit: 2.3, HighBody: true, CargoFront: 1.05, Spacing: 0.55},
		Stiffness: 1.7, Strength: 1.9, FrontShare: 0.42,
		Front: AxleDef{HalfTrack: 1.0, Radius: 0.53, Width: 0.32, WheelMass: 130, Type: SolidAxle,
			Travel: 0.15, StaticFrac: 0.45, SpringK: 380e3, BumpC: 16e3, ReboundC: 24e3, BumpStopK: 3e6,
			ARB: 90e3, StaticToe: deg(0.1), Steered: true, Tire: tt},
		Rear: AxleDef{HalfTrack: 0.92, Radius: 0.53, Width: 0.54, WheelMass: 240, Type: SolidAxle,
			Travel: 0.17, StaticFrac: 0.4, SpringK: 460e3, BumpC: 18e3, ReboundC: 27e3, BumpStopK: 3e6,
			ARB: 70e3, Tire: tt},
		Powertrain: pt.Spec{
			Engine: diesel("9.0 L straight-six turbodiesel", 650, 1700),
			Gears:  gears, Reverse: 4.5, FinalDrive: 4.6, ShiftTime: 0.45,
			Automatic: true, Layout: pt.RWD, RearDiff: pt.DiffSpec{Type: pt.Open},
			ClutchTorque: 4000, BrakeFront: 11000, BrakeRear: 14000, Handbrake: 17000,
		},
		MaxSteer: deg(42), SteerSpeed: deg(85), AssistLatG: 0.38, Ackermann: 0.9, DragArea: 0.8 * 8, LiftArea: 0,
		Color: [3]float32{0.72, 0.03, 0.02},
		Look: Look{Grille: "fire", Headlight: "quad_rect", Taillight: "tall", Mirror: "truck", Interior: "fire",
			Extras: []string{"truck_steps", "fire_body", "light_bar", "roof_ladder", "fire_beacons", "push_bumper"}, HeadlightY: 0.72, HeadlightDZ: -0.35, TaillightY: 0.8,
			Chrome: V3c(0.8, 0.8, 0.82), Trim: V3c(0.92, 0.92, 0.9), Cabin: V3c(0.15, 0.15, 0.16),
			Seat: V3c(0.08, 0.08, 0.09), Accent: V3c(0.95, 0.95, 0.9), RimColor: V3c(0.85, 0.85, 0.85), Spokes: 10},
	})

	// The trailer: tandem axle under the rear half, dropside body, drawbar.
	trt := roadTire(0.9, 0.36)
	trt.NominalLoad = 6000
	trt.VerticalK = 4e5
	trt.VerticalC = 1200
	register(&Def{
		ID: "trailer_dropside", Name: "Tandem Dropside Trailer", Category: CategoryTrailer,
		Description: "Twin-axle 5.6 m dropside trailer with a load of crates, 2.4 t. Trucks only (K to hitch).",
		Mass:        2400, EngineMass: 400, EngineX: -0.6,
		Shape: BodyShape{Wheelbase: 1.1, FrontOverhang: 2.9, RearOverhang: 1.6, HalfWidth: 1.15,
			FloorZ: 0.84, NoseZ: 1.4, HoodZ: 1.4, BeltZ: 1.4, RoofZ: 1.4, DeckZ: 1.4, TailZ: 1.4,
			CabinFront: 9, RoofFront: 10, RoofRear: 10, CabinRear: 8, RoofInset: 0,
			OpenBed: true, HighBody: true, Trailer: true, Spacing: 0.55},
		Stiffness: 1.2, Strength: 1.2, FrontShare: 0.5,
		Front: AxleDef{HalfTrack: 0.95, Radius: 0.36, Width: 0.2, WheelMass: 35, Type: SolidAxle,
			Travel: 0.12, StaticFrac: 0.45, SpringK: 110e3, BumpC: 5000, ReboundC: 7500, BumpStopK: 8e5, Tire: trt},
		Rear: AxleDef{HalfTrack: 0.95, Radius: 0.36, Width: 0.2, WheelMass: 35, Type: SolidAxle,
			Travel: 0.12, StaticFrac: 0.45, SpringK: 110e3, BumpC: 5000, ReboundC: 7500, BumpStopK: 8e5, Tire: trt},
		Powertrain: pt.Spec{
			Engine: pt.EngineSpec{Name: "none", Electric: true, IdleRPM: 0, RedlineRPM: 1000, LimiterRPM: 1100, Inertia: 0.1,
				FrictionBase: 0, ThrottleSpeed: 1, Torque: []pt.CurvePoint{{RPM: 0, Torque: 0}, {RPM: 1100, Torque: 0}}},
			Gears: []float64{1}, Reverse: 1, FinalDrive: 1, ShiftTime: 0.1,
			Layout: pt.RWD, RearDiff: pt.DiffSpec{Type: pt.Open},
			ClutchTorque: 10, BrakeFront: 2600, BrakeRear: 2600, Handbrake: 3500,
		},
		MaxSteer: deg(1), SteerSpeed: deg(1), DragArea: 0.6 * 2, LiftArea: 0,
		Color: [3]float32{0.55, 0.57, 0.6},
		Look: Look{Taillight: "corner", TaillightY: 0.85, Interior: "none",
			Extras: []string{"cargo_crates", "trailer_fenders"},
			Chrome: V3c(0.7, 0.7, 0.72), Trim: V3c(0.12, 0.12, 0.12), Accent: V3c(0.95, 0.5, 0.05),
			RimColor: V3c(0.7, 0.7, 0.72), Spokes: 5},
	})
}
