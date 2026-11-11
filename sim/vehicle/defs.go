package vehicle

import (
	"fmt"
	"math"
	"sort"
	"strings"

	pt "openroad/sim/powertrain"
	"openroad/sim/tire"
)

// Def is a complete vehicle definition.
type Def struct {
	ID          string
	Name        string
	Description string
	Category    string // car (default) | truck | trailer
	// Order groups vehicles in menus: the original cars (0), the trucks
	// (1), then later additions (2...).
	Order       int
	Mass        float64 // total curb mass (kg) including wheels
	FuelTank    float64 // litres; 0 = sized from the vehicle's mass (fuel.go)
	EngineMass  float64
	EngineX     float64 // engine position along X
	Shape       BodyShape
	Stiffness   float64 // body stiffness factor
	Strength    float64 // crash strength factor (yield/break forces)
	Front, Rear AxleDef
	// FrontShare, if set, is the front axle's share of the sprung weight
	// (otherwise computed from the centre of mass). Trailers set it: their
	// drawbar carries part of the moment.
	FrontShare float64
	Powertrain pt.Spec
	MaxSteer   float64 // rad at the wheels
	// AssistLatG, if set, lets speed-sensitive steering also limit the lock
	// to about this cornering acceleration (g): for tippy vehicles.
	AssistLatG float64
	SteerSpeed float64 // rad/s of rack travel at the wheels
	Ackermann  float64 // 0..1
	DragArea   float64 // Cd·A (m²)
	LiftArea   float64 // Cl·A (m²), positive = downforce
	Color      [3]float32
	Look       Look // styling of bolt-on parts and the interior
	// Tipper, if set, gives the vehicle a hydraulic tipping body (tipper.go).
	Tipper *TipperSpec `json:"-"`
	// Removed lists the components taken off in this configuration
	// (remove.go); empty for a complete vehicle.
	Removed []string `json:"-"`
	// Upgrade, if set, modifies a copy of the definition into its unlockable
	// upgraded version (see Upgraded).
	Upgrade func(*Def) `json:"-"`
	// Locked, if set, is the progress unlock without which the vehicle can
	// only be driven where a mission lends it (LockedFor).
	Locked string `json:"-"`
}

var defs = map[string]*Def{}

func register(d *Def) { defs[d.ID] = d }

// Lookup returns the definition for an id.
func Lookup(id string) (*Def, error) {
	if strings.Contains(id, "@") { // a configured variant, e.g. kx_classic@drift
		return kxLookup(id)
	}
	d, ok := defs[id]
	if !ok {
		return nil, fmt.Errorf("unknown vehicle %q", id)
	}
	return d, nil
}

// IDs returns the ids of all drivable vehicles: cars, then trucks, each
// sorted. Trailers are listed by TrailerIDs.
func IDs() []string {
	var ids []string
	for id, d := range defs {
		if d.Category != CategoryTrailer {
			ids = append(ids, id)
		}
	}
	rank := func(d *Def) int {
		if d.Order == 0 && d.Category == CategoryTruck {
			return 1
		}
		return d.Order
	}
	sort.Slice(ids, func(i, j int) bool {
		ri, rj := rank(defs[ids[i]]), rank(defs[ids[j]])
		if ri != rj {
			return ri < rj
		}
		return ids[i] < ids[j]
	})
	return ids
}

// TrailerIDs returns the ids of all trailers, sorted.
func TrailerIDs() []string {
	var ids []string
	for id, d := range defs {
		if d.Category == CategoryTrailer {
			ids = append(ids, id)
		}
	}
	sort.Strings(ids)
	return ids
}

// CanTow reports whether vehicles of this definition have a tow hitch.
func (d *Def) CanTow() bool { return d.Category == CategoryTruck }

func deg(d float64) float64 { return d * math.Pi / 180 }

func roadTire(mu, r float64) tire.Params {
	return tire.Params{Mu: mu, PeakSlipRatio: 0.1, PeakSlipAngle: deg(8), ShapeX: 1.4, ShapeY: 1.3,
		LoadSensitivity: 0.12, NominalLoad: 3800, RollingRes: 0.012, VerticalK: 2.4e5, VerticalC: 900}
}

func init() {
	// 1. An ordinary old sedan: soft, comfortable, rear-wheel drive, old
	//    four-speed automatic, open diff, solid rear axle, mild steel.
	sedanTire := roadTire(0.92, 0.31)
	sedanTire.ShapeY = 1.25
	sedanTire.PeakSlipAngle = deg(9)
	register(&Def{
		ID: "sedan", Name: "Meridian 2.8 Sedan",
		Description: "1980s family sedan: soft springs, lots of body roll, lazy straight-six, RWD.",
		Mass:        1350, EngineMass: 190, EngineX: 1.05,
		Shape: BodyShape{Wheelbase: 2.72, FrontOverhang: 0.95, RearOverhang: 1.08, HalfWidth: 0.86,
			FloorZ: 0.27, NoseZ: 0.70, HoodZ: 0.93, BeltZ: 0.96, RoofZ: 1.40, DeckZ: 0.98, TailZ: 0.92,
			CabinFront: 0.55, RoofFront: -0.08, RoofRear: -1.02, CabinRear: -1.58, RoofInset: 0.12,
			FourDoor: true, DoorSplit: -0.55, Spacing: 0.45},
		Stiffness: 1, Strength: 1,
		Front: AxleDef{HalfTrack: 0.74, Radius: 0.31, Width: 0.195, WheelMass: 38, Type: Independent,
			Travel: 0.20, StaticFrac: 0.45, SpringK: 30e3, BumpC: 2400, ReboundC: 3600, BumpStopK: 3e5,
			ARB: 9e3, CamberGain: -0.6, StaticCamber: deg(-0.5), StaticToe: deg(0.1), Steered: true, Tire: sedanTire},
		Rear: AxleDef{HalfTrack: 0.74, Radius: 0.31, Width: 0.195, WheelMass: 52, Type: SolidAxle,
			Travel: 0.22, StaticFrac: 0.45, SpringK: 30e3, BumpC: 2200, ReboundC: 3400, BumpStopK: 3e5,
			ARB: 4e3, Tire: sedanTire},
		Powertrain: pt.Spec{
			Engine: pt.EngineSpec{Name: "2.8 L straight-six", IdleRPM: 750, RedlineRPM: 5500, LimiterRPM: 5800,
				Inertia: 0.22, FrictionBase: 14, FrictionPerK: 6, ThrottleSpeed: 6,
				Torque: []pt.CurvePoint{{1000, 175}, {2000, 205}, {3000, 222}, {4000, 214}, {5000, 192}, {5800, 160}}},
			Gears: []float64{2.48, 1.48, 1.0, 0.73}, Reverse: 2.1, FinalDrive: 3.55, ShiftTime: 0.45,
			Automatic: true, Layout: pt.RWD, RearDiff: pt.DiffSpec{Type: pt.Open},
			ClutchTorque: 420, BrakeFront: 1600, BrakeRear: 900, Handbrake: 1800,
		},
		MaxSteer: deg(36), SteerSpeed: deg(110), Ackermann: 0.8, DragArea: 0.42 * 2.0, LiftArea: -0.1,
		Color: [3]float32{0.45, 0.32, 0.18},
		Look: Look{Grille: "chrome_bars", Headlight: "sealed_rect", Taillight: "wide_bar", Mirror: "chrome", Interior: "vintage",
			HeadlightY: 0.68, HeadlightDZ: 0, TaillightY: 0.62,
			Chrome: V3c(0.75, 0.75, 0.72), Trim: V3c(0.05, 0.05, 0.05), Cabin: V3c(0.32, 0.2, 0.12),
			Seat: V3c(0.4, 0.24, 0.13), Accent: V3c(0.35, 0.2, 0.08), RimColor: V3c(0.75, 0.75, 0.72), Spokes: 0},
	})

	// 2. A modern sports car: stiff, low, wide tires, LSD, big power,
	//    quick-shifting automated gearbox, light (weaker) structure.
	sportTire := roadTire(1.12, 0.335)
	sportTire.ShapeX, sportTire.ShapeY = 1.45, 1.4
	sportTire.PeakSlipAngle = deg(6.5)
	sportTire.PeakSlipRatio = 0.09
	sportTire.VerticalK = 3e5
	register(&Def{
		ID: "sports", Name: "Vanta GT",
		Description: "Modern front-mid engine sports coupe: 300 kW, stiff suspension, LSD, aero downforce.",
		Mass:        1420, EngineMass: 175, EngineX: 0.75,
		Shape: BodyShape{Wheelbase: 2.55, FrontOverhang: 0.98, RearOverhang: 0.95, HalfWidth: 0.94,
			FloorZ: 0.13, NoseZ: 0.46, HoodZ: 0.80, BeltZ: 0.85, RoofZ: 1.22, DeckZ: 0.90, TailZ: 0.86,
			CabinFront: 0.35, RoofFront: -0.35, RoofRear: -0.90, CabinRear: -1.60, RoofInset: 0.16,
			Spacing: 0.45},
		Stiffness: 1.1, Strength: 0.8,
		Front: AxleDef{HalfTrack: 0.80, Radius: 0.335, Width: 0.255, WheelMass: 34, Type: Independent,
			Travel: 0.12, StaticFrac: 0.4, SpringK: 75e3, BumpC: 5200, ReboundC: 7200, BumpStopK: 6e5,
			ARB: 32e3, CamberGain: -1.2, StaticCamber: deg(-1.5), StaticToe: deg(0.05), Steered: true, Tire: sportTire},
		Rear: AxleDef{HalfTrack: 0.79, Radius: 0.345, Width: 0.295, WheelMass: 36, Type: Independent,
			Travel: 0.12, StaticFrac: 0.4, SpringK: 85e3, BumpC: 5600, ReboundC: 7800, BumpStopK: 6e5,
			ARB: 22e3, CamberGain: -1.0, StaticCamber: deg(-1.2), StaticToe: deg(0.15), Tire: sportTire},
		Powertrain: pt.Spec{
			Engine: pt.EngineSpec{Name: "3.8 L twin-turbo V6", IdleRPM: 900, RedlineRPM: 7500, LimiterRPM: 7800,
				Inertia: 0.17, FrictionBase: 18, FrictionPerK: 7, ThrottleSpeed: 14,
				Torque: []pt.CurvePoint{{1000, 250}, {2500, 390}, {4000, 455}, {5500, 470}, {6800, 430}, {7800, 375}}},
			Gears: []float64{3.13, 2.10, 1.55, 1.22, 1.0, 0.82}, Reverse: 3.0, FinalDrive: 3.7, ShiftTime: 0.12,
			Automatic: true, Layout: pt.RWD, RearDiff: pt.DiffSpec{Type: pt.LSD, Preload: 100, LockRatio: 0.45},
			ClutchTorque: 700, BrakeFront: 3000, BrakeRear: 1800, Handbrake: 2200,
		},
		MaxSteer: deg(32), SteerSpeed: deg(140), Ackermann: 0.6, DragArea: 0.32 * 1.95, LiftArea: 0.35,
		Color: [3]float32{0.75, 0.04, 0.03},
		Look: Look{Grille: "mesh", Headlight: "led_slim", Taillight: "led_strip", Mirror: "aero", Interior: "sport",
			Extras: []string{"spoiler"}, HeadlightY: 0.66, HeadlightDZ: 0.04, TaillightY: 0.6,
			Chrome: V3c(0.6, 0.6, 0.62), Trim: V3c(0.03, 0.03, 0.03), Cabin: V3c(0.05, 0.05, 0.055),
			Seat: V3c(0.06, 0.06, 0.065), Accent: V3c(0.85, 0.05, 0.03), RimColor: V3c(0.12, 0.12, 0.13), Spokes: 5},
	})

	// 3. A pickup truck: body-on-frame (strong), heavy, V8, leaf-sprung
	//    solid rear axle, long travel, all-terrain tires.
	atTire := roadTire(0.9, 0.39)
	atTire.LooseBias = 0.5
	atTire.PeakSlipAngle = deg(9.5)
	atTire.NominalLoad = 5000
	atTire.VerticalK = 2.8e5
	register(&Def{
		ID: "pickup", Name: "Hauler 1500",
		Description: "Full-size pickup: 5.0 V8, body-on-frame, solid rear axle, open bed.",
		Mass:        2100, EngineMass: 260, EngineX: 1.45,
		Shape: BodyShape{Wheelbase: 3.4, FrontOverhang: 0.95, RearOverhang: 1.35, HalfWidth: 0.99,
			FloorZ: 0.50, NoseZ: 1.05, HoodZ: 1.22, BeltZ: 1.24, RoofZ: 1.90, DeckZ: 1.24, TailZ: 1.22,
			CabinFront: 0.80, RoofFront: 0.25, RoofRear: -0.75, CabinRear: -0.75, RoofInset: 0.08,
			OpenBed: true, Spacing: 0.5},
		Stiffness: 1.2, Strength: 1.25,
		Front: AxleDef{HalfTrack: 0.85, Radius: 0.39, Width: 0.265, WheelMass: 50, Type: Independent,
			Travel: 0.22, StaticFrac: 0.4, SpringK: 48e3, BumpC: 3600, ReboundC: 5200, BumpStopK: 5e5,
			ARB: 14e3, CamberGain: -0.4, StaticToe: deg(0.1), Steered: true, Tire: atTire},
		Rear: AxleDef{HalfTrack: 0.85, Radius: 0.39, Width: 0.265, WheelMass: 70, Type: SolidAxle,
			Travel: 0.25, StaticFrac: 0.3, SpringK: 62e3, BumpC: 3200, ReboundC: 4600, BumpStopK: 5e5,
			Tire: atTire},
		Powertrain: pt.Spec{
			Engine: pt.EngineSpec{Name: "5.0 L V8", IdleRPM: 650, RedlineRPM: 5200, LimiterRPM: 5500,
				Inertia: 0.34, FrictionBase: 20, FrictionPerK: 8, ThrottleSpeed: 7,
				Torque: []pt.CurvePoint{{1000, 380}, {2000, 470}, {3000, 520}, {4000, 505}, {5000, 440}, {5500, 400}}},
			Gears: []float64{3.06, 1.63, 1.0, 0.70}, Reverse: 2.3, FinalDrive: 3.73, ShiftTime: 0.4,
			Automatic: true, Layout: pt.RWD, RearDiff: pt.DiffSpec{Type: pt.LSD, Preload: 80, LockRatio: 0.3},
			ClutchTorque: 900, BrakeFront: 2800, BrakeRear: 1700, Handbrake: 2500,
		},
		MaxSteer: deg(35), SteerSpeed: deg(100), Ackermann: 0.9, DragArea: 0.45 * 3.2, LiftArea: -0.1,
		Color: [3]float32{0.12, 0.22, 0.38},
		Look: Look{Grille: "crosshair", Headlight: "quad_rect", Taillight: "vertical", Mirror: "tow", Interior: "work",
			Extras: []string{"sport_bar"}, HeadlightY: 0.72, HeadlightDZ: 0.02, TaillightY: 0.88,
			Chrome: V3c(0.8, 0.8, 0.78), Trim: V3c(0.06, 0.06, 0.06), Cabin: V3c(0.18, 0.18, 0.19),
			Seat: V3c(0.3, 0.3, 0.32), Accent: V3c(0.7, 0.7, 0.7), RimColor: V3c(0.7, 0.7, 0.68), Spokes: 6},
	})

	// 4. An off-road SUV: solid axles front and rear with long travel,
	//    permanent AWD with LSD centre and rear diffs, off-road tires.
	mtTire := roadTire(0.86, 0.40)
	mtTire.LooseBias = 1
	mtTire.PeakSlipAngle = deg(10)
	mtTire.PeakSlipRatio = 0.13
	mtTire.ShapeX, mtTire.ShapeY = 1.3, 1.2
	mtTire.NominalLoad = 4800
	mtTire.VerticalK = 2.2e5
	register(&Def{
		ID: "suv", Name: "Ridgeback 4x4",
		Description: "Off-road SUV: solid axles with 30 cm travel, AWD with lockable diffs, mud tires.",
		Mass:        1950, EngineMass: 220, EngineX: 1.15,
		Shape: BodyShape{Wheelbase: 2.75, FrontOverhang: 0.80, RearOverhang: 0.95, HalfWidth: 0.93,
			FloorZ: 0.48, NoseZ: 1.02, HoodZ: 1.16, BeltZ: 1.20, RoofZ: 1.88, DeckZ: 1.2, TailZ: 1.2,
			CabinFront: 0.75, RoofFront: 0.20, RoofRear: -2.30, CabinRear: -2.30, RoofInset: 0.07,
			FourDoor: true, DoorSplit: -0.45, Spacing: 0.45},
		Stiffness: 1.1, Strength: 1.15,
		Front: AxleDef{HalfTrack: 0.80, Radius: 0.40, Width: 0.265, WheelMass: 62, Type: SolidAxle,
			Travel: 0.30, StaticFrac: 0.45, SpringK: 38e3, BumpC: 2800, ReboundC: 4000, BumpStopK: 4e5,
			ARB: 4e3, StaticToe: deg(0.1), Steered: true, Tire: mtTire},
		Rear: AxleDef{HalfTrack: 0.80, Radius: 0.40, Width: 0.265, WheelMass: 66, Type: SolidAxle,
			Travel: 0.30, StaticFrac: 0.45, SpringK: 40e3, BumpC: 2800, ReboundC: 4000, BumpStopK: 4e5,
			ARB: 2e3, Tire: mtTire},
		Powertrain: pt.Spec{
			Engine: pt.EngineSpec{Name: "4.0 L straight-six", IdleRPM: 700, RedlineRPM: 5000, LimiterRPM: 5300,
				Inertia: 0.3, FrictionBase: 16, FrictionPerK: 7, ThrottleSpeed: 7,
				Torque: []pt.CurvePoint{{1000, 255}, {2000, 305}, {3000, 330}, {4000, 315}, {5000, 270}, {5300, 250}}},
			Gears: []float64{3.6, 2.1, 1.4, 1.0, 0.8}, Reverse: 3.2, FinalDrive: 4.1, ShiftTime: 0.4,
			Automatic: true, Layout: pt.AWD, FrontSplit: 0.45,
			FrontDiff:    pt.DiffSpec{Type: pt.Open},
			RearDiff:     pt.DiffSpec{Type: pt.LSD, Preload: 60, LockRatio: 0.3},
			CenterDiff:   pt.DiffSpec{Type: pt.LSD, Preload: 200, LockRatio: 0.5},
			ClutchTorque: 750, BrakeFront: 2600, BrakeRear: 1600, Handbrake: 2300,
		},
		MaxSteer: deg(34), SteerSpeed: deg(100), Ackermann: 0.9, DragArea: 0.44 * 2.8, LiftArea: -0.1,
		Color: [3]float32{0.25, 0.32, 0.16},
		Look: Look{Grille: "slots", Headlight: "round", Taillight: "corner", Mirror: "square", Interior: "offroad",
			Extras: []string{"spare_wheel", "bull_bar"}, HeadlightY: 0.72, HeadlightDZ: 0, TaillightY: 0.86,
			Chrome: V3c(0.6, 0.6, 0.58), Trim: V3c(0.25, 0.32, 0.16), Cabin: V3c(0.22, 0.2, 0.17),
			Seat: V3c(0.5, 0.42, 0.3), Accent: V3c(0.9, 0.5, 0.1), RimColor: V3c(0.08, 0.08, 0.08), Spokes: 8},
	})

	// 5. A small delivery van: tall, front-wheel drive, torquey diesel,
	//    stiff rear axle for payload, weaker thin-panel body.
	vanTire := roadTire(0.9, 0.33)
	vanTire.NominalLoad = 4500
	register(&Def{
		ID: "van", Name: "Courier Van",
		Description: "Compact delivery van: 2.0 diesel, FWD, tall body that rolls a lot in corners.",
		Mass:        1800, EngineMass: 200, EngineX: 1.6,
		Shape: BodyShape{Wheelbase: 3.0, FrontOverhang: 0.82, RearOverhang: 0.9, HalfWidth: 0.97,
			FloorZ: 0.38, NoseZ: 0.92, HoodZ: 1.12, BeltZ: 1.16, RoofZ: 2.05, DeckZ: 1.16, TailZ: 1.16,
			CabinFront: 1.40, RoofFront: 1.0, RoofRear: -2.40, CabinRear: -2.40, RoofInset: 0.06,
			Spacing: 0.5},
		Stiffness: 0.95, Strength: 0.9,
		Front: AxleDef{HalfTrack: 0.83, Radius: 0.33, Width: 0.215, WheelMass: 42, Type: Independent,
			Travel: 0.18, StaticFrac: 0.45, SpringK: 42e3, BumpC: 3000, ReboundC: 4400, BumpStopK: 4e5,
			ARB: 12e3, CamberGain: -0.5, StaticToe: deg(0.1), Steered: true, Tire: vanTire},
		Rear: AxleDef{HalfTrack: 0.83, Radius: 0.33, Width: 0.215, WheelMass: 50, Type: SolidAxle,
			Travel: 0.20, StaticFrac: 0.3, SpringK: 52e3, BumpC: 2800, ReboundC: 4000, BumpStopK: 4e5,
			Tire: vanTire},
		Powertrain: pt.Spec{
			Engine: pt.EngineSpec{Name: "2.0 L turbodiesel", IdleRPM: 800, RedlineRPM: 4500, LimiterRPM: 4700,
				Inertia: 0.26, FrictionBase: 18, FrictionPerK: 9, ThrottleSpeed: 5,
				Torque: []pt.CurvePoint{{1000, 210}, {1800, 320}, {2600, 320}, {3500, 270}, {4500, 200}, {4700, 170}}},
			Gears: []float64{3.8, 2.1, 1.35, 0.95, 0.75}, Reverse: 3.5, FinalDrive: 4.2, ShiftTime: 0.35,
			Automatic: true, Layout: pt.FWD, FrontDiff: pt.DiffSpec{Type: pt.Open},
			ClutchTorque: 600, BrakeFront: 2400, BrakeRear: 1200, Handbrake: 2000,
		},
		MaxSteer: deg(37), SteerSpeed: deg(100), Ackermann: 0.9, DragArea: 0.38 * 3.4, LiftArea: -0.1,
		Color: [3]float32{0.85, 0.85, 0.82},
		Look: Look{Grille: "slats", Headlight: "tall", Taillight: "tall", Mirror: "van", Interior: "commercial",
			Extras: []string{"roof_rack"}, HeadlightY: 0.74, HeadlightDZ: 0.05, TaillightY: 0.9,
			Chrome: V3c(0.6, 0.6, 0.62), Trim: V3c(0.04, 0.04, 0.04), Cabin: V3c(0.16, 0.16, 0.17),
			Seat: V3c(0.15, 0.17, 0.22), Accent: V3c(0.1, 0.35, 0.75), RimColor: V3c(0.85, 0.85, 0.85), Spokes: 4},
	})
}
