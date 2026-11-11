package vehicle

import (
	. "openroad/sim/mathx"
	pt "openroad/sim/powertrain"
)

// UnlockVireo is the progress unlock that makes the Arden Vireo family
// available in free roam (earned by finishing the three Arden missions).
const UnlockVireo = "vehicle_vireo"

// UnlockShadow makes the black Vireo V6 "Shadow" available in free roam
// (earned by escaping it in the Arden mission Escape).
const UnlockShadow = "vehicle_vireo_shadow"

// LockHint says how a locked vehicle is earned.
func LockHint(id string) string {
	d, ok := defs[baseID(id)]
	if !ok {
		return ""
	}
	switch d.Locked {
	case UnlockRelic:
		return "Complete the Campaign"
	case UnlockVireo:
		return "Finish the three Arden missions (Missions → Arden)"
	case UnlockShadow:
		return "Escape it in the Arden mission Escape (Missions → Arden)"
	}
	return ""
}

// Arden Vireo: a fictional early-2000s family car on one platform, sold as
// a four-door sedan, a five-door estate and a five-door hatchback. Each
// body is generated with its own geometry and structure (the sedan's
// separate boot, the estate's long roof and load bay, the hatchback's short
// tail and big tailgate), with the period's look: soft rounded panels,
// body-colour bumpers, big swept clear-lens headlamps, an oval grille and
// wrap-round tail lamps. A 1.8 L sixteen-valve four, front-wheel drive and
// a four-speed automatic; the cabin is grey plastic with a centre console.

func vireoLook(grille, interior, tail string, extras ...string) Look {
	return Look{Grille: grille, Headlight: "vireo_swept", Taillight: tail, Mirror: "aero", Interior: interior,
		Extras: extras, HeadlightY: 0.64, HeadlightDZ: 0.03, TaillightY: 0.76,
		Chrome: V3c(0.7, 0.7, 0.72), Trim: V3c(0.08, 0.08, 0.085), Cabin: V3c(0.3, 0.3, 0.32),
		Seat: V3c(0.24, 0.25, 0.3), Accent: V3c(0.75, 0.75, 0.78), RimColor: V3c(0.68, 0.69, 0.72), Spokes: 5}
}

func init() {
	tyre := roadTire(0.93, 0.3)
	tyre.NominalLoad = 3400
	front := AxleDef{HalfTrack: 0.75, Radius: 0.3, Width: 0.195, WheelMass: 17, Type: Independent,
		Travel: 0.17, StaticFrac: 0.45, SpringK: 27e3, BumpC: 2100, ReboundC: 3100, BumpStopK: 2.6e5,
		ARB: 9e3, CamberGain: -0.7, StaticCamber: deg(-0.7), StaticToe: deg(0.1), Steered: true, Tire: tyre}
	rear := func(k float64) AxleDef {
		return AxleDef{HalfTrack: 0.74, Radius: 0.3, Width: 0.195, WheelMass: 17, Type: Independent,
			Travel: 0.17, StaticFrac: 0.45, SpringK: k, BumpC: 1900, ReboundC: 2900, BumpStopK: 2.6e5,
			ARB: 5e3, CamberGain: -0.6, StaticToe: deg(0.15), Tire: tyre}
	}
	drive := pt.Spec{
		Engine: pt.EngineSpec{Name: "1.8 L 16V four", IdleRPM: 800, RedlineRPM: 6300, LimiterRPM: 6600,
			Inertia: 0.13, FrictionBase: 9, FrictionPerK: 4.5, ThrottleSpeed: 8,
			Torque: []pt.CurvePoint{{RPM: 1000, Torque: 128}, {RPM: 2500, Torque: 152}, {RPM: 3800, Torque: 168},
				{RPM: 4800, Torque: 165}, {RPM: 5800, Torque: 150}, {RPM: 6600, Torque: 128}}},
		Gears: []float64{2.85, 1.6, 1.05, 0.76}, Reverse: 2.7, FinalDrive: 4.1, ShiftTime: 0.4,
		Automatic: true, Layout: pt.FWD, FrontDiff: pt.DiffSpec{Type: pt.Open},
		ClutchTorque: 330, BrakeFront: 1600, BrakeRear: 750, Handbrake: 1300,
	}
	shape := func(rearOverhang, roofRear, cabinRear, deckZ, tailZ float64) BodyShape {
		return BodyShape{Wheelbase: 2.62, FrontOverhang: 0.88, RearOverhang: rearOverhang, HalfWidth: 0.86,
			FloorZ: 0.22, NoseZ: 0.66, HoodZ: 0.9, BeltZ: 0.97, RoofZ: 1.45, DeckZ: deckZ, TailZ: tailZ,
			CabinFront: 0.62, RoofFront: -0.08, RoofRear: roofRear, CabinRear: cabinRear, RoofInset: 0.12,
			FourDoor: true, DoorSplit: -0.48, Spacing: 0.42, Round: 0.55}
	}
	const desc = "Early-2000s family car: 1.8 L 16V four, FWD, four-speed automatic, ABS. Earned in the Arden missions."

	// Sedan: four doors and a separate boot behind a sloping rear window.
	register(&Def{
		ID: "vireo_sedan", Name: "Arden Vireo Sedan", Order: 5, Locked: UnlockVireo,
		Description: "Four-door " + desc,
		Mass:        1250, EngineMass: 135, EngineX: 1.35,
		Shape:     shape(0.98, -1.12, -1.6, 1.02, 0.98),
		Stiffness: 1, Strength: 1,
		Front: front, Rear: rear(25e3),
		Powertrain: drive,
		MaxSteer:   deg(36), SteerSpeed: deg(120), Ackermann: 0.85, DragArea: 0.31 * 2.1, LiftArea: -0.04,
		Color: [3]float32{0.42, 0.45, 0.5}, Look: vireoLook("vireo_oval", "vireo", "vireo_wrap"),
	})
	// Estate: the roof runs to the tail over a long load bay, roof rails,
	// tall lamps in the rear pillars and a heavier-sprung rear.
	register(&Def{
		ID: "vireo_wagon", Name: "Arden Vireo Estate", Order: 5, Locked: UnlockVireo,
		Description: "Five-door estate " + desc,
		Mass:        1320, EngineMass: 135, EngineX: 1.35,
		Shape:     shape(1.02, -2.22, -2.36, 1.0, 1.0),
		Stiffness: 1, Strength: 1,
		Front: front, Rear: rear(30e3),
		Powertrain: drive,
		MaxSteer:   deg(36), SteerSpeed: deg(115), Ackermann: 0.85, DragArea: 0.33 * 2.2, LiftArea: -0.03,
		Color: [3]float32{0.16, 0.3, 0.22}, Look: vireoLook("vireo_oval_bars", "vireo_e", "vireo_pillar", "roof_rails"),
	})
	// Hatchback: shorter tail, steeply raked tailgate with a roof spoiler.
	register(&Def{
		ID: "vireo_hatch", Name: "Arden Vireo Hatchback", Order: 5, Locked: UnlockVireo,
		Description: "Five-door hatchback " + desc,
		Mass:        1210, EngineMass: 135, EngineX: 1.35,
		Shape:     shape(0.66, -1.62, -1.86, 0.98, 0.96),
		Stiffness: 1, Strength: 1,
		Front: front, Rear: rear(24e3),
		Powertrain: drive,
		MaxSteer:   deg(37), SteerSpeed: deg(125), Ackermann: 0.85, DragArea: 0.32 * 2.1, LiftArea: -0.04,
		Color: [3]float32{0.62, 0.08, 0.1}, Look: vireoLook("vireo_mesh", "vireo_h", "vireo_hatch", "spoiler"),
	})
}

// The Vireo V6 "Shadow": the sedan body in gloss black with dark trim,
// the 2.5 L V6, a five-speed manual, lowered sport suspension, wider tyres
// and bigger brakes. The pursuer of the Arden mission Escape, and the
// player's once they have got away from it.
func init() {
	base, ok := defs["vireo_sedan"]
	if !ok {
		return
	}
	d := *base
	d.ID, d.Name, d.Locked = "vireo_shadow", "Arden Vireo V6 'Shadow'", UnlockShadow
	d.Description = "Black early-2000s sedan: 2.5 L V6, five-speed manual, lowered sport suspension, big brakes. Earned by escaping it."
	d.Mass += 60
	d.EngineMass += 45
	d.Color = [3]float32{0.015, 0.015, 0.018}
	l := d.Look
	l.Grille, l.Interior = "vireo_shadow", "vireo_s"
	l.Chrome, l.Trim, l.RimColor, l.Accent = V3c(0.12, 0.12, 0.13), V3c(0.03, 0.03, 0.03), V3c(0.1, 0.1, 0.11), V3c(0.7, 0.05, 0.05)
	l.Extras = append(append([]string(nil), l.Extras...), "spoiler")
	d.Look = l
	t := roadTire(1.02, 0.31)
	t.NominalLoad = 3600
	sh := d.Shape
	sh.FloorZ -= 0.03
	d.Shape = sh
	f, r := d.Front, d.Rear
	f.Tire, r.Tire = t, t
	f.Width, r.Width = 0.215, 0.215
	f.SpringK, r.SpringK = f.SpringK*1.35, r.SpringK*1.35
	f.ARB, r.ARB = f.ARB*1.5, r.ARB*1.6
	f.Travel, r.Travel = f.Travel-0.02, r.Travel-0.02
	d.Front, d.Rear = f, r
	p := d.Powertrain
	p.Engine = pt.EngineSpec{Name: "2.5 L V6 24V", IdleRPM: 750, RedlineRPM: 6800, LimiterRPM: 7100,
		Inertia: 0.15, FrictionBase: 11, FrictionPerK: 5, ThrottleSpeed: 10,
		Torque: []pt.CurvePoint{{RPM: 1000, Torque: 180}, {RPM: 2500, Torque: 220}, {RPM: 4000, Torque: 245},
			{RPM: 5200, Torque: 240}, {RPM: 6300, Torque: 220}, {RPM: 7100, Torque: 190}}}
	p.Gears, p.FinalDrive, p.ShiftTime, p.ClutchTorque = []float64{2.75, 1.7, 1.22, 0.95, 0.76}, 3.9, 0.3, 480
	p.BrakeFront, p.BrakeRear = 2300, 1100
	d.Powertrain = p
	d.MaxSteer, d.SteerSpeed = deg(35), deg(140)
	register(&d)
}

// vireoGrille: an oval grille with a chrome surround, one bar and the
// Arden badge, plus a wide lower intake in the bumper.
func (bb *BodyBuild) vireoGrille(l Look, a int, c Vec3, nose *station) bool {
	if l.Grille != "vireo_oval" && l.Grille != "vireo_oval_bars" && l.Grille != "vireo_mesh" && l.Grille != "vireo_shadow" {
		return false
	}
	k := bb.kit(a)
	h := nose.topZ - nose.floorZ
	w, ht := nose.hw*0.3, h*0.09
	k.box(c, V(0.02, w, ht), QuatIdent, colBlack, "")
	for _, s := range []float64{-1, 1} { // rounded chrome surround
		k.box(c.Add(V(0.012, 0, s*ht)), V(0.015, w*0.85, 0.01), QuatIdent, l.Chrome, "")
		k.cyl(c.Add(V(0.012, s*w, 0)), V(0, 0, 1), ht*0.95, 0.012, l.Chrome, "")
	}
	switch l.Grille {
	case "vireo_oval": // sedan: one chrome bar
		k.box(c.Add(V(0.014, 0, 0)), V(0.008, w*0.95, 0.008), QuatIdent, scaleCol(l.Chrome, 0.8), "")
	case "vireo_oval_bars": // estate: three thin chrome bars
		for i := -1; i <= 1; i++ {
			k.box(c.Add(V(0.014, 0, float64(i)*ht*0.5)), V(0.008, w*0.95, 0.006), QuatIdent, scaleCol(l.Chrome, 0.8), "")
		}
	case "vireo_shadow": // the V6: blacked-out mesh, a thin red line
		for i := -4; i <= 4; i++ {
			k.box(c.Add(V(0.012, float64(i)*w/4.6, 0)), V(0.006, 0.006, ht*0.85), QuatIdent, V3c(0.05, 0.05, 0.05), "")
		}
		k.box(c.Add(V(0.016, 0, -ht*0.6)), V(0.005, w*0.9, 0.006), QuatIdent, l.Accent, "")
	case "vireo_mesh": // hatchback: black honeycomb, no bar
		for i := -4; i <= 4; i++ {
			k.box(c.Add(V(0.012, float64(i)*w/4.6, 0)), V(0.006, 0.006, ht*0.85), QuatIdent, V3c(0.12, 0.12, 0.13), "")
		}
	}
	k.cyl(c.Add(V(0.03, 0, 0)), V(1, 0, 0), 0.035, 0.008, l.Accent, "") // badge
	lo := c.Add(V(0, 0, -h*0.3))                                        // lower intake
	k.box(lo, V(0.02, nose.hw*0.5, h*0.06), QuatIdent, colBlack, "")
	k.box(lo.Add(V(0.012, 0, 0)), V(0.008, nose.hw*0.48, 0.006), QuatIdent, V3c(0.15, 0.15, 0.16), "")
	for _, s := range []float64{-1, 1} { // round fog lamps
		k.cyl(lo.Add(V(0.01, s*nose.hw*0.72, 0)), V(1, 0, 0), 0.045, 0.012, colBlack, "")
		k.cyl(lo.Add(V(0.022, s*nose.hw*0.72, 0)), V(1, 0, 0), 0.035, 0.004, V3c(1.2, 1.2, 1.1), "")
	}
	return true
}

// vireoHeadlight: a big clear-lens lamp swept back into the wing, with a
// projector bulb, a reflector and the indicator at its outer corner.
func (bb *BodyBuild) vireoHeadlight(l Look, k kit, p Vec3, ys float64) bool {
	if l.Headlight != "vireo_swept" {
		return false
	}
	f := k.sweep(p, ys, 0.32)
	f.box(V(0, 0, 0), V(0.03, 0.17, 0.06), V3c(0.16, 0.17, 0.18), "")     // housing
	f.box(V(0.032, -ys*0.02, 0.004), V(0.004, 0.155, 0.05), colGlass, "") // the clear lens
	f.cyl(V(0.028, -ys*0.07, 0), V(1, 0, 0), 0.034, 0.006, colLens, "emit")
	f.cyl(V(0.028, ys*0.03, 0), V(1, 0, 0), 0.03, 0.006, colLens, "emit")
	f.box(V(0.03, ys*0.13, -0.01), V(0.005, 0.03, 0.03), colAmber, "emit")
	return true
}

// vireoTaillight: the sedan's wrap-round clusters, the estate's tall
// pillar lamps, the hatchback's lamps beside the tailgate glass.
func (bb *BodyBuild) vireoTaillight(l Look, k kit, p Vec3, ys float64) bool {
	switch l.Taillight {
	case "vireo_wrap":
		k.box(p, V(0.025, 0.17, 0.065), QuatIdent, colBlack, "")
		k.box(p.Add(V(-0.014, -ys*0.03, 0.025)), V(0.012, 0.14, 0.03), QuatIdent, colRed, "emit")
		k.box(p.Add(V(-0.014, ys*0.1, -0.03)), V(0.012, 0.06, 0.022), QuatIdent, colAmber, "emit")
		k.box(p.Add(V(-0.014, -ys*0.06, -0.03)), V(0.012, 0.05, 0.022), QuatIdent, V3c(1.4, 1.4, 1.3), "emit") // reversing
		k.box(p.Add(V(-0.005, ys*0.16, 0)), V(0.06, 0.012, 0.05), QuatIdent, colRed, "emit")                   // the wrap
	case "vireo_pillar":
		k.box(p.Add(V(0, 0, 0.14)), V(0.025, 0.07, 0.26), QuatIdent, colBlack, "")
		k.box(p.Add(V(-0.014, 0, 0.27)), V(0.012, 0.06, 0.1), QuatIdent, colRed, "emit")
		k.box(p.Add(V(-0.014, 0, 0.12)), V(0.012, 0.06, 0.04), QuatIdent, colAmber, "emit")
		k.box(p.Add(V(-0.014, 0, 0.04)), V(0.012, 0.06, 0.03), QuatIdent, V3c(1.4, 1.4, 1.3), "emit")
		k.box(p.Add(V(-0.014, 0, -0.05)), V(0.012, 0.06, 0.05), QuatIdent, colRed, "emit")
	case "vireo_hatch":
		k.box(p.Add(V(0, 0, 0.05)), V(0.025, 0.11, 0.11), QuatIdent, colBlack, "")
		k.box(p.Add(V(-0.014, 0, 0.1)), V(0.012, 0.1, 0.05), QuatIdent, colRed, "emit")
		k.box(p.Add(V(-0.014, ys*0.04, 0.01)), V(0.012, 0.06, 0.025), QuatIdent, colAmber, "emit")
		k.box(p.Add(V(-0.014, -ys*0.06, 0.01)), V(0.012, 0.04, 0.025), QuatIdent, V3c(1.4, 1.4, 1.3), "emit")
	default:
		return false
	}
	return true
}
