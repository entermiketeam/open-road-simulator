package vehicle

import pt "openroad/sim/powertrain"

// UnlockRelic is the progress unlock that makes the Halcyon available in
// free roam (earned by finishing the campaign).
const UnlockRelic = "vehicle_relic"

// The Halcyon is a late-1950s two-door saloon: a rounded body on soft
// springs, a heavy iron straight-six, a three-speed automatic, skinny
// bias-ply tyres and drum brakes. It is the campaign's car: lent for its
// last two missions and only yours once you have finished them.
func init() {
	t := roadTire(0.84, 0.33)
	t.ShapeY = 1.2
	t.PeakSlipAngle = deg(10) // soft sidewalls: lazy, forgiving grip
	t.VerticalK = 2.1e5
	register(&Def{
		ID: "relic", Name: "Halcyon '58 Saloon", Order: 4, Locked: UnlockRelic,
		Description: "Late-1950s two-door saloon: chrome, soft springs, a lazy iron six, drum brakes. Earned in the Campaign.",
		Mass:        1480, EngineMass: 230, EngineX: 1.1,
		Shape: BodyShape{Wheelbase: 2.8, FrontOverhang: 0.98, RearOverhang: 1.12, HalfWidth: 0.9,
			FloorZ: 0.3, NoseZ: 0.74, HoodZ: 0.98, BeltZ: 1.0, RoofZ: 1.46, DeckZ: 1.0, TailZ: 0.94,
			CabinFront: 0.5, RoofFront: -0.05, RoofRear: -1.0, CabinRear: -1.5, RoofInset: 0.13,
			DoorSplit: -0.55, Spacing: 0.42, Round: 0.85},
		Stiffness: 0.85, Strength: 0.95,
		Front: AxleDef{HalfTrack: 0.75, Radius: 0.33, Width: 0.175, WheelMass: 40, Type: Independent,
			Travel: 0.22, StaticFrac: 0.48, SpringK: 26e3, BumpC: 1900, ReboundC: 2800, BumpStopK: 3e5,
			ARB: 5e3, CamberGain: -0.4, StaticToe: deg(0.15), Steered: true, Tire: t},
		Rear: AxleDef{HalfTrack: 0.74, Radius: 0.33, Width: 0.175, WheelMass: 55, Type: SolidAxle,
			Travel: 0.24, StaticFrac: 0.48, SpringK: 26e3, BumpC: 1800, ReboundC: 2700, BumpStopK: 3e5,
			Tire: t},
		Powertrain: pt.Spec{
			Engine: pt.EngineSpec{Name: "3.4 L straight-six", IdleRPM: 650, RedlineRPM: 4600, LimiterRPM: 4900,
				Inertia: 0.3, FrictionBase: 16, FrictionPerK: 7, ThrottleSpeed: 5,
				Torque: []pt.CurvePoint{{800, 190}, {1600, 230}, {2400, 248}, {3200, 240}, {4000, 215}, {4900, 175}}},
			Gears: []float64{2.45, 1.45, 1.0}, Reverse: 2.2, FinalDrive: 3.4, ShiftTime: 0.6,
			Automatic: true, Layout: pt.RWD, RearDiff: pt.DiffSpec{Type: pt.Open},
			ClutchTorque: 450, BrakeFront: 1300, BrakeRear: 800, Handbrake: 1600,
		},
		MaxSteer: deg(34), SteerSpeed: deg(95), Ackermann: 0.75, DragArea: 0.48 * 2.1, LiftArea: -0.12,
		Color: [3]float32{0.55, 0.75, 0.7},
		Look: Look{Grille: "halcyon_teeth", Headlight: "round", Taillight: "vertical", Mirror: "chrome", Interior: "classic",
			HeadlightY: 0.66, HeadlightDZ: 0, TaillightY: 0.7,
			Chrome: V3c(0.85, 0.85, 0.82), Trim: V3c(0.92, 0.9, 0.84), Cabin: V3c(0.55, 0.22, 0.18),
			Seat: V3c(0.62, 0.2, 0.16), Accent: V3c(0.92, 0.9, 0.84), RimColor: V3c(0.92, 0.9, 0.84), Spokes: 0},
	})
}

// LockedFor reports whether a vehicle (or a configured variant of it) is
// locked in free roam for a player holding the unlocks has.
func LockedFor(id string, has func(string) bool) bool {
	d, err := Lookup(id)
	if err != nil {
		return false
	}
	if base, ok := defs[baseID(id)]; ok {
		d = base
	}
	return d.Locked != "" && !has(d.Locked)
}

// baseID strips a variant's configuration ("relic@wheels=sport" -> "relic").
func baseID(id string) string {
	for i := 0; i < len(id); i++ {
		if id[i] == '@' {
			return id[:i]
		}
	}
	return id
}
