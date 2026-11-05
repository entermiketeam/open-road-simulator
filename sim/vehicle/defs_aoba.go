package vehicle

import (
	. "openroad/sim/mathx"
	pt "openroad/sim/powertrain"
)

// Kestrel Aoba: a fictional early-1990s Japanese four-door family sedan.
// Soft, rounded body (bulging sides, tapered ends, crowned hood and deck),
// flush aero headlamps either side of a thin chrome-edged grille, a full-
// width tail-lamp band, a front-drive 2.2 L four and a calm grey cloth
// interior. Fourteen factory configurations (from taxi to drag car) and
// a builder, all on the same body generator, soft body and damage model.
//
// Variant ids: "aoba@police" or "aoba@engine=v6_30;suspension=comfort".

var aobaGen *KXGen

func aobaBase() *Def {
	return &Def{
		Name: "Kestrel Aoba", Order: 3,
		Description: "1990s Japanese four-door family sedan: rounded aero body, 2.2 L DOHC four, FWD. Fourteen configurations and a builder.",
		Mass:        1340, EngineMass: 135, EngineX: 1.12,
		Shape: BodyShape{Wheelbase: 2.72, FrontOverhang: 0.94, RearOverhang: 1.04, HalfWidth: 0.88,
			FloorZ: 0.2, NoseZ: 0.6, HoodZ: 0.84, BeltZ: 0.9, RoofZ: 1.4, DeckZ: 0.96, TailZ: 0.92,
			CabinFront: 0.6, RoofFront: -0.02, RoofRear: -1.06, CabinRear: -1.62, RoofInset: 0.15,
			FourDoor: true, DoorSplit: -0.52, Spacing: 0.36, Round: 0.8},
		Stiffness: 1, Strength: 1,
		Front: AxleDef{HalfTrack: 0.76, Radius: 0.31, Width: 0.205, WheelMass: 18, Type: Independent,
			Travel: 0.18, StaticFrac: 0.45, SpringK: 28e3, BumpC: 2100, ReboundC: 3100, BumpStopK: 3e5,
			ARB: 10e3, CamberGain: -0.7, StaticCamber: deg(-0.6), StaticToe: deg(0.1), Steered: true},
		Rear: AxleDef{HalfTrack: 0.75, Radius: 0.31, Width: 0.205, WheelMass: 18, Type: Independent,
			Travel: 0.18, StaticFrac: 0.45, SpringK: 25e3, BumpC: 1900, ReboundC: 2900, BumpStopK: 3e5,
			ARB: 5e3, CamberGain: -0.6, StaticToe: deg(0.15)},
		Powertrain: pt.Spec{Automatic: true, Layout: pt.FWD, FrontDiff: pt.DiffSpec{Type: pt.Open},
			BrakeFront: 1700, BrakeRear: 900, Handbrake: 1500},
		MaxSteer: deg(37), SteerSpeed: deg(115), Ackermann: 0.85, DragArea: 0.31 * 2.05, LiftArea: -0.03,
		Color: [3]float32{0.62, 0.64, 0.66},
		Look: Look{Grille: "aoba_thin", Headlight: "aoba_aero", Taillight: "aoba_band", Mirror: "aero", Interior: "aoba",
			HeadlightY: 0.66, HeadlightDZ: -0.01, TaillightY: 0.62,
			Chrome: V3c(0.7, 0.7, 0.72), Trim: V3c(0.05, 0.05, 0.055), Cabin: V3c(0.36, 0.36, 0.38),
			Seat: V3c(0.42, 0.42, 0.45), Accent: V3c(0.75, 0.62, 0.3), RimColor: V3c(0.72, 0.72, 0.74), Spokes: 6},
	}
}

// aobaDrive sets the layout and differentials (the KX options assume RWD).
func aobaDrive(key, name, desc string, layout pt.Layout, diff pt.DiffSpec, mass float64) KXOption {
	return opt(key, name, desc, func(b *kxBuild) {
		p := &b.d.Powertrain
		b.layout = true
		p.Layout = layout
		p.FrontDiff, p.RearDiff, p.CenterDiff = pt.DiffSpec{Type: pt.Open}, pt.DiffSpec{Type: pt.Open}, pt.DiffSpec{}
		switch layout {
		case pt.FWD:
			p.FrontDiff = diff
		case pt.RWD:
			p.RearDiff = diff
			b.d.EngineX -= 0.15 // longitudinal engine set back for the rear-drive conversion
		case pt.AWD:
			p.FrontSplit = 0.45
			p.CenterDiff = pt.DiffSpec{Type: pt.LSD, Preload: 150, LockRatio: 0.45}
			p.RearDiff = pt.DiffSpec{Type: pt.LSD, Preload: 80, LockRatio: 0.35}
		}
		b.d.Mass += mass
	})
}

func newAobaGen() *KXGen {
	_, bumper, spoiler, hood, _, _, _, _, _, _ := kxCommonSlots()
	silver, black, gold, white, chrome := V3c(0.72, 0.72, 0.74), V3c(0.06, 0.06, 0.065), V3c(0.75, 0.6, 0.2), V3c(0.9, 0.9, 0.88), V3c(0.9, 0.9, 0.92)

	engines := KXSlot{Key: "engine", Name: "Engine", Options: []KXOption{
		engine("i4_22", "2.2 L DOHC four", "Factory engine: smooth and frugal, 100 kW.", 750, 6300, 0.14, 135,
			curve(1000, 150, 2500, 185, 4000, 200, 5000, 192, 6000, 170, 6600, 150)),
		engine("i4_18", "1.8 L SOHC four", "Fleet engine: tough, economical, 77 kW.", 750, 6000, 0.13, 125,
			curve(1000, 125, 2500, 145, 3500, 152, 4800, 145, 5600, 130, 6300, 112)),
		engine("v6_30", "3.0 L DOHC V6", "Silky V6 from the luxury trim, 140 kW.", 650, 6500, 0.18, 165,
			curve(1000, 210, 2500, 250, 4000, 275, 5000, 270, 6000, 245, 6800, 215)),
		engine("i4_22t", "2.2 L turbo four", "Intercooled turbo: 175 kW with a kick at 3000 rpm.", 850, 7000, 0.14, 150,
			curve(1000, 160, 2500, 260, 3500, 330, 5000, 320, 6200, 290, 7300, 240)),
		engine("v6_30tt", "3.0 L twin-turbo V6", "Twin turbos on the V6: 260 kW, quietly.", 700, 7000, 0.18, 182,
			curve(1000, 250, 2500, 400, 3500, 470, 5000, 460, 6200, 420, 7300, 350)),
		engine("v6_30d", "3.0 L big-turbo V6 (drag)", "One enormous turbo: lag, then 480 kW.", 950, 7600, 0.19, 195,
			curve(1000, 220, 2500, 300, 3500, 560, 5000, 740, 6500, 700, 7900, 600)),
	}}
	chassis := KXSlot{Key: "chassis", Name: "Chassis", Options: []KXOption{
		opt("standard", "Standard monocoque", "Factory shell.", nil),
		opt("lightweight", "Lightweight shell", "Sound deadening and spare metal out: −95 kg, crumples sooner.", func(b *kxBuild) {
			b.d.Mass -= 95
			b.d.Strength *= 0.85
		}),
		opt("reinforced", "Seam-welded & reinforced", "Stitch-welded, underbody plates: +65 kg, much stronger.", func(b *kxBuild) {
			b.d.Mass += 65
			b.d.Strength *= 1.3
			b.d.Stiffness *= 1.15
		}),
		opt("pursuit", "Pursuit package", "Heavy-duty subframes, push-bar mounts, cooling: +80 kg, stronger front.", func(b *kxBuild) {
			b.d.Mass += 80
			b.d.Strength *= 1.4
			b.d.Stiffness *= 1.1
		}),
	}}
	susp := KXSlot{Key: "suspension", Name: "Suspension", Options: []KXOption{
		suspension("stock", "Factory struts", "Soft, quiet family-car ride.", 1, 1, 1, 1, 0, 0, nil),
		suspension("comfort", "Comfort air struts", "Extra-soft springs, slow dampers: floats over bumps, rolls a lot.", 0.75, 0.8, 0.7, 0.7, 0.01, 0.2, nil),
		suspension("street", "Street lowering", "Lowering springs, −3 cm.", 1.35, 1.15, 1.3, 1.2, -0.03, 0.15, nil),
		suspension("sport", "Sport coilovers", "Stiff coilovers, −4.5 cm, thick bars.", 1.8, 1.45, 1.8, 1.6, -0.045, 0.13, func(b *kxBuild) {
			b.d.Front.StaticCamber, b.d.Rear.StaticCamber = deg(-2), deg(-1.5)
		}),
		suspension("drift", "Drift coilovers + angle kit", "57° steering lock, stiff front, soft rear bar.", 1.6, 1.3, 1.9, 0.7, -0.03, 0.13, func(b *kxBuild) {
			b.d.MaxSteer, b.d.Ackermann, b.d.SteerSpeed = deg(57), 0.1, deg(220)
			b.d.Front.StaticCamber, b.d.Front.CamberGain = deg(-3.5), -0.4
		}),
		suspension("track", "Track coilovers", "Race springs and dampers, −6 cm, aggressive camber.", 2.5, 1.85, 2.3, 1.9, -0.06, 0.1, func(b *kxBuild) {
			b.d.Front.StaticCamber, b.d.Rear.StaticCamber = deg(-3), deg(-2)
		}),
		suspension("rally", "Gravel rally", "Long-travel dampers, +8 cm, soft bars.", 1.15, 1.35, 0.8, 0.6, 0.08, 0.25, nil),
		suspension("drag", "Drag", "Soft rear for squat, stiff front, short lock.", 1, 1, 1.3, 0.3, 0, 0.17, func(b *kxBuild) {
			b.d.Rear.SpringK *= 0.75
			b.d.Rear.ReboundC *= 0.7
			b.d.MaxSteer = deg(27)
		}),
		suspension("offroad", "Off-road lift", "Lift kit, +14 cm, long travel.", 0.95, 1.3, 0.5, 0.4, 0.14, 0.3, nil),
		suspension("police", "Police heavy-duty", "Firmer springs and dampers for pursuit, +1 cm.", 1.4, 1.4, 1.5, 1.3, 0.01, 0.17, nil),
	}}
	trans := KXSlot{Key: "transmission", Name: "Transmission", Options: []KXOption{
		gearbox("auto4", "4-speed automatic", "Factory automatic: lazy, smooth shifts.", 3.9, 0.55, true, 2.8, 1.55, 1.0, 0.72),
		gearbox("manual5", "5-speed manual", "Short-throw five-speed.", 4.06, 0.35, true, 3.3, 1.9, 1.3, 0.97, 0.8),
		gearbox("manual6", "6-speed manual", "Close ratios, quicker shifts.", 4.1, 0.28, true, 3.5, 2.2, 1.55, 1.2, 1.0, 0.84),
		gearbox("sequential6", "6-speed sequential", "Dog-box: 70 ms shifts.", 4.4, 0.07, true, 3.0, 2.15, 1.7, 1.38, 1.15, 0.98),
		gearbox("drag3", "3-speed drag box", "Air-shifted, three long gears.", 3.3, 0.1, true, 2.4, 1.45, 1.0),
	}}
	drive := KXSlot{Key: "drivetrain", Name: "Drivetrain", Options: []KXOption{
		aobaDrive("fwd_open", "FWD, open diff", "Factory front drive.", pt.FWD, pt.DiffSpec{Type: pt.Open}, 0),
		aobaDrive("fwd_lsd", "FWD, helical LSD", "Front LSD: pulls out of corners, some torque steer.", pt.FWD, pt.DiffSpec{Type: pt.LSD, Preload: 60, LockRatio: 0.4}, 3),
		aobaDrive("rwd_lsd", "RWD conversion, LSD", "Longitudinal swap, rear LSD: +40 kg.", pt.RWD, pt.DiffSpec{Type: pt.LSD, Preload: 100, LockRatio: 0.45}, 40),
		aobaDrive("rwd_locked", "RWD conversion, welded diff", "Locked rear axle for drifting: +40 kg.", pt.RWD, pt.DiffSpec{Type: pt.Locked}, 40),
		aobaDrive("awd", "AWD (all-trac)", "Factory-style AWD with centre and rear LSDs: +70 kg.", pt.AWD, pt.DiffSpec{}, 70),
	}}
	whl := KXSlot{Key: "wheels", Name: "Wheels & tyres", Options: []KXOption{
		wheels("alloy15", "15\" alloys, touring tyres", "", wheelOpt{0.31, 0.205, 0.95, 0, 0, 18}, wheelOpt{0.31, 0.205, 0.95, 0, 0, 18}, silver, 6),
		wheels("steel14", "14\" steelies with hubcaps", "Fleet wheels on hard-wearing economy tyres.", wheelOpt{0.3, 0.185, 0.88, 0, 0, 20}, wheelOpt{0.3, 0.185, 0.88, 0, 0, 20}, V3c(0.55, 0.55, 0.57), 0),
		wheels("lux16", "16\" chrome lace, comfort tyres", "Plush tall sidewalls.", wheelOpt{0.315, 0.205, 0.95, 0, 0, 19}, wheelOpt{0.315, 0.205, 0.95, 0, 0, 19}, chrome, 12),
		wheels("sport17", "17\" sport, performance tyres", "", wheelOpt{0.315, 0.225, 1.04, 0, 0, 17}, wheelOpt{0.315, 0.225, 1.04, 0, 0, 17}, black, 10),
		wheels("track18", "18\" forged, semi-slicks", "R-compound tyres.", wheelOpt{0.32, 0.245, 1.17, 0, 0.09, 15}, wheelOpt{0.32, 0.245, 1.17, 0, 0.09, 15}, gold, 6),
		wheels("drift_stretch", "17\" stretched, hard rear tyres", "Low rear grip for easy slides.", wheelOpt{0.315, 0.225, 1.02, 0, 0, 17}, wheelOpt{0.315, 0.215, 0.86, 0, 0, 17}, white, 6),
		wheels("rally15", "15\" gravel tyres", "Tall knobbly gravel tread.", wheelOpt{0.31, 0.195, 0.95, 0.7, 0.13, 19}, wheelOpt{0.31, 0.195, 0.95, 0.7, 0.13, 19}, white, 5),
		wheels("offroad_at", "16\" all-terrain", "Big all-terrain tyres (needs lift).", wheelOpt{0.355, 0.235, 0.9, 1, 0.13, 25}, wheelOpt{0.355, 0.235, 0.9, 1, 0.13, 25}, black, 6),
		wheels("drag_slicks", "Drag slicks", "Huge slicks on the driven axle, skinnies on the other.", wheelOpt{0.33, 0.3, 1.4, 0, 0.15, 24}, wheelOpt{0.33, 0.3, 1.4, 0, 0.15, 24}, silver, 0),
		wheels("pursuit16", "16\" pursuit steelies, V-rated", "Heavy-duty steel wheels on fast tyres.", wheelOpt{0.315, 0.215, 1.0, 0, 0, 20}, wheelOpt{0.315, 0.215, 1.0, 0, 0, 20}, black, 0),
	}}
	lamps := KXSlot{Key: "headlights", Name: "Headlights", Options: []KXOption{
		opt("aero", "Flush aero headlamps", "Factory composite lamps.", nil),
		opt("quad", "Quad rectangles (export)", "Export-market sealed beams.", func(b *kxBuild) { b.d.Look.Headlight = "quad_rect" }),
	}}
	interior := KXSlot{Key: "interior", Name: "Interior", Options: []KXOption{
		opt("cloth", "Grey cloth", "Factory velour seats and grey plastics.", nil),
		opt("leather", "Leather & wood", "Luxury trim: leather, wood dash: +25 kg.", func(b *kxBuild) {
			b.d.Mass += 25
			b.d.Look.Interior = "aoba_lux"
			b.d.Look.Seat, b.d.Look.Cabin = V3c(0.55, 0.45, 0.32), V3c(0.42, 0.36, 0.28)
		}),
		opt("fleet", "Fleet vinyl", "Wipe-clean vinyl and rubber mats: −8 kg.", func(b *kxBuild) {
			b.d.Mass -= 8
			b.d.Look.Seat, b.d.Look.Cabin = V3c(0.12, 0.12, 0.13), V3c(0.18, 0.18, 0.2)
		}),
		opt("bucket", "Bucket seats", "Fixed-back buckets and harnesses: −14 kg.", func(b *kxBuild) { b.d.Mass -= 14; b.extra("bucket_seats") }),
		opt("stripped_cage", "Stripped, half cage", "Interior stripped, bolt-in cage: −70 kg, stiffer shell.", func(b *kxBuild) {
			b.d.Mass -= 70
			b.d.Stiffness *= 1.12
			b.extra("roll_cage", "bucket_seats")
		}),
		opt("rally_cage", "Rally interior, full cage", "Welded cage and co-driver kit: −35 kg, stronger.", func(b *kxBuild) {
			b.d.Mass -= 35
			b.d.Stiffness *= 1.15
			b.d.Strength *= 1.12
			b.extra("roll_cage", "bucket_seats", "rally_gear")
		}),
	}}
	lights := KXSlot{Key: "lights", Name: "Roof & extra lights", Options: []KXOption{
		opt("none", "None", "", nil),
		opt("fog", "Fog lamps", "Amber fog lamps in the bumper.", func(b *kxBuild) { b.extra("fog_lights") }),
		opt("roof_pods", "Rally light pods", "Four spot lamps on a roof bar.", func(b *kxBuild) { b.d.Mass += 9; b.dragA += 0.03; b.extra("roof_pods") }),
		opt("light_bar", "LED light bar", "Off-road LED bar.", func(b *kxBuild) { b.d.Mass += 6; b.dragA += 0.03; b.extra("led_bar") }),
		opt("taxi", "Taxi roof sign", "Lit TAXI sign on the roof.", func(b *kxBuild) { b.d.Mass += 4; b.dragA += 0.02; b.extra("taxi_sign") }),
		opt("police", "Police light bar & push bar", "Red/blue light bar (N), push bar, spotlight: +22 kg.", func(b *kxBuild) {
			b.d.Mass += 22
			b.dragA += 0.04
			b.extra("police_bar", "push_bar")
		}),
	}}
	g := &KXGen{ID: "aoba", Name: "Kestrel Aoba", Era: "1991–1996 family sedan",
		Slots: []KXSlot{engines, chassis, bumper, lamps, spoiler, hood, susp, trans, drive, whl, interior, lights},
		Rules: []KXRule{
			{Slot: "wheels", Option: "offroad_at", Needs: "suspension", Allowed: []string{"offroad", "rally"}, Why: "all-terrain tyres need the off-road or rally suspension"},
			{Slot: "wheels", Option: "track18", Needs: "suspension", Allowed: []string{"stock", "street", "sport", "drift", "track", "police"}, Why: "semi-slicks don't fit long-travel suspension"},
			{Slot: "suspension", Option: "offroad", Needs: "bumper", Allowed: []string{"oem", "rally"}, Why: "the lift needs the factory or rally bumper"},
			{Slot: "spoiler", Option: "gt_wing", Needs: "suspension", Allowed: []string{"sport", "track", "drift", "street"}, Why: "the GT wing needs a lowered, stiff car"},
			{Slot: "engine", Option: "v6_30d", Needs: "transmission", Allowed: []string{"sequential6", "drag3"}, Why: "the drag V6 needs the sequential or drag box"},
			{Slot: "engine", Option: "v6_30tt", Needs: "transmission", Allowed: []string{"manual6", "sequential6", "drag3", "auto4"}, Why: "the 5-speed can't take the twin-turbo V6"},
			{Slot: "suspension", Option: "drift", Needs: "drivetrain", Allowed: []string{"rwd_lsd", "rwd_locked"}, Why: "the drift kit is for the rear-drive conversion"},
		},
		base: aobaBase}
	g.Presets = []KXPreset{
		kxPreset("stock", "Stock", "The 1993 Aoba 2.2: comfortable, quiet, dependable."),
		kxPreset("comfort", "Comfort", "Air struts, plush tyres, leather: floats over the road.",
			"suspension", "comfort", "wheels", "lux16", "interior", "leather"),
		kxPreset("luxury", "Luxury", "3.0 V6, leather and wood, chrome lace wheels, fog lamps.",
			"engine", "v6_30", "wheels", "lux16", "interior", "leather", "lights", "fog", "chassis", "reinforced"),
		kxPreset("sport", "Sport", "Turbo four, LSD, six-speed, coilovers, lip and wing.",
			"engine", "i4_22t", "bumper", "lip", "spoiler", "wing", "suspension", "sport", "transmission", "manual6",
			"drivetrain", "fwd_lsd", "wheels", "sport17", "interior", "bucket"),
		kxPreset("street", "Street", "Lowered on 17s, five-speed, ducktail.",
			"bumper", "lip", "spoiler", "ducktail", "suspension", "street", "transmission", "manual5", "wheels", "sport17", "drivetrain", "fwd_lsd"),
		kxPreset("drift", "Drift", "Twin-turbo V6, RWD conversion, welded diff, angle kit.",
			"engine", "v6_30tt", "chassis", "lightweight", "bumper", "lip", "spoiler", "ducktail", "hood", "vented",
			"suspension", "drift", "transmission", "manual6", "drivetrain", "rwd_locked", "wheels", "drift_stretch", "interior", "stripped_cage"),
		kxPreset("track", "Track", "Lightweight turbo AWD on semi-slicks with a GT wing.",
			"engine", "i4_22t", "chassis", "lightweight", "bumper", "lip", "spoiler", "gt_wing", "hood", "carbon",
			"suspension", "track", "transmission", "sequential6", "drivetrain", "awd", "wheels", "track18", "interior", "stripped_cage"),
		kxPreset("rally", "Rally", "Group-A style: turbo AWD, gravel tyres, full cage, pods.",
			"engine", "i4_22t", "chassis", "reinforced", "bumper", "rally", "spoiler", "wing", "hood", "vented",
			"suspension", "rally", "transmission", "manual6", "drivetrain", "awd", "wheels", "rally15", "interior", "rally_cage", "lights", "roof_pods"),
		kxPreset("drag", "Drag", "Big-turbo V6, RWD, slicks and a three-speed.",
			"engine", "v6_30d", "chassis", "lightweight", "bumper", "drag", "hood", "scoop", "suspension", "drag",
			"transmission", "drag3", "drivetrain", "rwd_lsd", "wheels", "drag_slicks", "interior", "stripped_cage"),
		kxPreset("offroad", "Off-road", "Lifted AWD on all-terrains with a light bar.",
			"chassis", "reinforced", "bumper", "rally", "suspension", "offroad", "transmission", "manual5", "drivetrain", "awd",
			"wheels", "offroad_at", "lights", "light_bar"),
		kxPreset("sleeper", "Sleeper", "Looks stock. Twin-turbo V6, AWD, quietly fast.",
			"engine", "v6_30tt", "chassis", "reinforced", "suspension", "street", "transmission", "auto4", "drivetrain", "awd"),
		kxPreset("taxi", "Taxi", "1.8 fleet engine, steelies, vinyl and a roof sign.",
			"engine", "i4_18", "wheels", "steel14", "interior", "fleet", "lights", "taxi", "chassis", "reinforced"),
		kxPreset("police", "Police", "Pursuit V6, heavy-duty suspension, light bar (N) and push bar.",
			"engine", "v6_30", "chassis", "pursuit", "headlights", "aero", "suspension", "police", "transmission", "auto4",
			"drivetrain", "fwd_lsd", "wheels", "pursuit16", "interior", "fleet", "lights", "police"),
		kxPreset("custom", "Custom", "Your own build: pick every part."),
	}
	return g
}

// ----------------------------------------------------------------- decor --

// aobaGrille: a thin black grille with a chrome top edge and oval badge,
// set between the flush lamps on a rounded nose.
func (bb *BodyBuild) aobaGrille(l Look, a int, c Vec3, nose *station) bool {
	if l.Grille != "aoba_thin" {
		return false
	}
	k := bb.kit(a)
	h := nose.topZ - nose.floorZ
	w := nose.hw * 0.4
	cc := c.Add(V(0, 0, h*0.02))
	k.box(cc, V(0.02, w, h*0.06), QuatIdent, colBlack, "")
	k.box(cc.Add(V(0.012, 0, h*0.06)), V(0.012, w+0.01, 0.008), QuatIdent, l.Chrome, "")
	for i := -1; i <= 1; i++ {
		k.box(cc.Add(V(0.01, 0, float64(i)*h*0.03)), V(0.006, w-0.01, 0.004), QuatIdent, V3c(0.15, 0.15, 0.16), "")
	}
	k.ring(cc.Add(V(0.026, 0, 0)), V(1, 0, 0), 0.04, 0.006, l.Chrome)
	k.cyl(cc.Add(V(0.024, 0, 0)), V(1, 0, 0), 0.034, 0.004, V3c(0.12, 0.2, 0.35), "")
	// Lower intake in the bumper.
	k.box(c.Add(V(0.03, 0, -h*0.42)), V(0.012, nose.hw*0.5, h*0.05), QuatIdent, colBlack, "")
	return true
}

func (bb *BodyBuild) aobaHeadlight(l Look, k kit, p Vec3, ys float64) bool {
	if l.Headlight != "aoba_aero" {
		return false
	}
	// Flush composite lamp swept back into the fender, amber wrap corner.
	f := k.sweep(p, ys, 0.18)
	f.box(V(0, 0, 0), V(0.03, 0.17, 0.055), V3c(0.5, 0.53, 0.56), "") // clear composite housing
	f.box(V(0.032, -ys*0.02, 0.004), V(0.005, 0.13, 0.04), colLens, "emit")
	f.box(V(0.031, ys*0.16, 0), V(0.005, 0.02, 0.04), colAmber, "emit") // wrap-round corner lamp
	return true
}

func (bb *BodyBuild) aobaTaillight(l Look, k kit, p Vec3, ys float64) bool {
	if l.Taillight != "aoba_band" {
		return false
	}
	// Each lamp runs inboard to meet the other across the trunk: a band.
	w := bb.sts[0].hw * l.TaillightY
	k.box(p.Add(V(0, -ys*w*0.1, 0)), V(0.02, w*0.62, 0.06), QuatIdent, V3c(0.12, 0.02, 0.02), "")
	k.box(p.Add(V(-0.012, ys*0.04, 0.012)), V(0.012, 0.15, 0.04), QuatIdent, colRed, "emit")
	k.box(p.Add(V(-0.012, -ys*0.2, 0.012)), V(0.012, 0.1, 0.03), QuatIdent, colAmber, "emit")
	k.box(p.Add(V(-0.012, -ys*0.4, 0.012)), V(0.012, 0.08, 0.03), QuatIdent, V3c(1.2, 1.2, 1.1), "")
	return true
}

// aobaExtra builds the Aoba's service equipment; false if unknown.
func (bb *BodyBuild) aobaExtra(def *Def, e string, front []int32) bool {
	sh := bb.shape
	k := def.Strength
	roof := func(x0, x1 float64) []int32 { return bb.stationNodes(x0, x1, true) }
	mid := (sh.RoofFront + sh.RoofRear) / 2
	switch e {
	case "taxi_sign":
		p := V(mid+0.1, 0, sh.RoofZ+0.1)
		ids, a := bb.unit(PartExtra, p, V(0.12, 0, 0), V(0, 0.3, 0), V(0, 0, 0.06), 4)
		bb.mount(PartExtra, ids, roof(mid-0.4, mid+0.5), 1500, k)
		kt := bb.kit(a)
		kt.box(p, V(0.1, 0.3, 0.07), QuatIdent, V3c(1.4, 1.1, 0.25), "emit").T = "lamp_extra"
		for _, s := range []float64{1, -1} {
			kt.box(p.Add(V(s*0.102, 0, 0)), V(0.004, 0.22, 0.035), QuatIdent, colBlack, "") // TAXI lettering panel
		}
		kt.box(p.Add(V(0, 0, -0.075)), V(0.12, 0.32, 0.01), QuatIdent, colBlack, "")
	case "police_bar":
		p := V(mid+0.05, 0, sh.RoofZ+0.07)
		ids, a := bb.unit(PartExtra, p, V(0.15, 0, 0), V(0, 0.5, 0), V(0, 0, 0.06), 14)
		bb.mount(PartExtra, ids, roof(mid-0.5, mid+0.5), 3500, k)
		kt := bb.kit(a)
		w := sh.HalfWidth - sh.RoofInset - 0.1
		kt.box(p, V(0.13, w, 0.04), QuatIdent, colBlack, "")
		for i := 0; i < 6; i++ {
			s := 1.0
			col, tag := colBeaconR, "beacon_a"
			if i >= 3 {
				s, col, tag = -1, colBeaconB, "beacon_b"
			}
			y := s * (0.1 + float64(i%3)*(w-0.1)/3)
			kt.box(p.Add(V(0, y, 0.04)), V(0.12, (w-0.1)/7, 0.035), QuatIdent, col, "emit").animate(tag, p, V(1, 0, 0))
		}
		kt.box(p.Add(V(0, 0, 0.04)), V(0.12, 0.08, 0.03), QuatIdent, colWhiteLit, "emit")
		// A-pillar spotlight.
		sp := V(sh.RoofFront-0.05, sh.HalfWidth-sh.RoofInset+0.02, sh.BeltZ+0.25)
		kp := bb.kit(bb.stationAnchor(sh.RoofFront, true))
		kp.cyl(sp, V(1, 0, 0), 0.06, 0.06, l3(def), "")
		kp.cyl(sp.Add(V(0.062, 0, 0)), V(1, 0, 0), 0.05, 0.004, colLens, "emit").T = "lamp_extra"
	case "push_bar":
		nose := &bb.sts[len(bb.sts)-1]
		p := V(bb.xf+0.1, 0, nose.floorZ+0.22)
		ids, a := bb.unit(PartExtra, p, V(0, 0.4, 0), V(0, 0, 0.25), V(-0.12, 0, 0), 12)
		bb.mount(PartExtra, ids, front, 7000, k)
		kt := bb.kit(a)
		for _, y := range []float64{-0.2, 0.2} {
			kt.box(p.Add(V(0, y, 0.05)), V(0.03, 0.03, 0.26), QuatIdent, colBlack, "")
			kt.box(p.Add(V(0.035, y, 0.05)), V(0.008, 0.035, 0.24), QuatIdent, colRubber, "")
		}
		for _, z := range []float64{-0.1, 0.25} {
			kt.box(p.Add(V(0, 0, z)), V(0.025, 0.26, 0.025), QuatIdent, colBlack, "")
		}
	default:
		return false
	}
	return true
}

func l3(def *Def) [3]float32 { return def.Look.Chrome }
