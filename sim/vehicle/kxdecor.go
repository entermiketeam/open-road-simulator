package vehicle

import (
	"math"

	. "openroad/sim/mathx"
)

// Kestrel KX styling: lamps, grilles, aero and interior options.
//
// Pop-up headlights: each pod is part of its headlight unit (a bolted part,
// so it is torn off with the lamp) and pivots about a hinge along its rear
// edge (animation tag "popup"; the lens carries "popup_lens"). Renderers
// raise the pods when the headlights or high beams are switched on and
// only light the lamps once they are up.

// Lighting-channel tags carried by lamp decor: lamp_head (headlights and
// high beams), lamp_rear, lamp_dome (interior), lamp_extra (fog lamps,
// light pods and bars). Gauge needles are the dashboard channel.

func hasExtra(l Look, name string) bool {
	for _, e := range l.Extras {
		if e == name {
			return true
		}
	}
	return false
}

// popupPod is where a pop-up headlight pod sits: on top of the nose.
func (bb *BodyBuild) popupPod(l Look, ys float64) Vec3 {
	x := bb.xf - 0.36
	nose := &bb.sts[len(bb.sts)-1]
	return V(x, ys*nose.hw*l.HeadlightY, bb.topAt(x)-0.035)
}

func isPopup(l Look) bool { return l.Headlight == "popup" || l.Headlight == "popup_quad" }

// kxHeadlight draws the KX headlamps; false if l is not a KX style.
func (bb *BodyBuild) kxHeadlight(l Look, k kit, p Vec3, ys float64) bool {
	switch l.Headlight {
	case "popup", "popup_quad":
		// Pod: a shallow box whose top is the body-coloured lid, flush with
		// the nose; the lamps face down while retracted.
		hl, hw, hh := 0.11, 0.13, 0.04
		hinge := p.Add(V(-hl, 0, hh))
		axis := V(0, 1, 0)
		for _, d := range []*Decor{
			k.box(p, V(hl, hw, hh), QuatIdent, colBlack, ""),
			k.box(p.Add(V(0, 0, hh+0.004)), V(hl+0.004, hw+0.004, 0.006), QuatIdent, l.Paint, ""),
		} {
			d.animate("popup", hinge, axis)
		}
		lamps := []float64{0}
		r := 0.075
		if l.Headlight == "popup_quad" {
			lamps, r = []float64{-0.065, 0.065}, 0.05
		}
		for _, dy := range lamps {
			c := p.Add(V(0.01, dy, -hh-0.004))
			k.cyl(c, V(0, 0, 1), r+0.012, 0.004, l.Chrome, "").animate("popup", hinge, axis)
			k.cyl(c.Add(V(0, 0, -0.004)), V(0, 0, 1), r, 0.003, colLens, "emit").animate("popup_lens", hinge, axis)
		}
		return true
	case "kx_covered": // fixed lamps behind a glass cover, on the nose
		k.box(p, V(0.03, 0.15, 0.045), QuatIdent, colBlack, "")
		for _, dy := range []float64{-0.06, 0.06} {
			k.cyl(p.Add(V(0.02, dy, 0)), V(1, 0, 0), 0.035, 0.01, colLens, "emit")
		}
		k.box(p.Add(V(0.035, 0, 0)), V(0.004, 0.155, 0.05), QuatIdent, colGlass, "glass")
		return true
	case "projector": // swept housing, twin projector lenses, amber corner
		f := k.sweep(p, ys, 0.35)
		f.box(V(0, 0, 0), V(0.06, 0.17, 0.045), colBlack, "")
		for _, dy := range []float64{-0.06, 0.05} {
			f.cyl(V(0.06, dy, 0), V(1, 0, 0), 0.03, 0.012, l.Chrome, "")
			f.cyl(V(0.07, dy, 0), V(1, 0, 0), 0.024, 0.004, colLens, "emit")
		}
		f.box(V(0.062, ys*0.135, -0.01), V(0.004, 0.03, 0.02), colAmber, "emit")
		return true
	case "kx_led": // slim LED units with a light-guide brow
		f := k.sweep(p, ys, 0.35)
		f.box(V(0, 0, 0), V(0.05, 0.18, 0.035), colBlack, "")
		f.box(V(0.052, 0, 0.025), V(0.004, 0.17, 0.006), colLens, "emit") // light-guide brow
		for _, dy := range []float64{-0.08, 0, 0.08} {
			f.box(V(0.054, dy, -0.005), V(0.005, 0.02, 0.015), colLens, "emit")
		}
		return true
	}
	return false
}

// kxTaillight draws the KX tail lamps.
func (bb *BodyBuild) kxTaillight(l Look, k kit, p Vec3, ys float64) bool {
	switch l.Taillight {
	case "kx_louvre": // full-height red lamp with black louvres (late 80s)
		k.box(p, V(0.02, 0.2, 0.06), QuatIdent, colBlack, "")
		k.box(p.Add(V(-0.012, 0, 0)), V(0.012, 0.19, 0.05), QuatIdent, colRed, "emit")
		for i := -2; i <= 2; i++ {
			k.box(p.Add(V(-0.026, 0, float64(i)*0.02)), V(0.004, 0.19, 0.004), QuatIdent, colBlack, "")
		}
		k.box(p.Add(V(-0.014, -ys*0.21, 0)), V(0.012, 0.04, 0.05), QuatIdent, colAmber, "emit")
	case "kx_blade": // LED blade wrapping round the corner
		k.box(p, V(0.03, 0.2, 0.03), QuatIdent, colBlack, "")
		k.box(p.Add(V(-0.02, 0, 0.01)), V(0.008, 0.19, 0.008), QuatIdent, V3c(1.6, 0.05, 0.03), "emit")
		k.box(p.Add(V(0.05, ys*0.2, 0.01)), V(0.07, 0.008, 0.008), QuatIdent, V3c(1.6, 0.05, 0.03), "emit")
		k.cyl(p.Add(V(-0.02, -ys*0.1, -0.02)), V(1, 0, 0), 0.025, 0.006, colRed, "emit")
	default:
		return false
	}
	return true
}

// kxGrille draws the KX noses.
func (bb *BodyBuild) kxGrille(l Look, a int, c Vec3, nose *station) bool {
	k := bb.kit(a)
	h := nose.topZ - nose.floorZ
	switch l.Grille {
	case "kx_classic": // pop-up era: no upper grille, a slim slot and a badge
		k.box(c.Add(V(0, 0, -h*0.25)), V(0.02, nose.hw*0.55, h*0.06), QuatIdent, colBlack, "")
		k.box(c.Add(V(0.015, 0, h*0.05)), V(0.008, 0.06, 0.02), QuatIdent, l.Accent, "")
		k.box(c.Add(V(0.012, 0, h*0.05)), V(0.006, nose.hw*0.8, 0.004), QuatIdent, l.Accent, "") // pinstripe
	case "kx_modern": // trapezoid intake with honeycomb, splitter, badge
		w, ht := nose.hw*0.5, h*0.18
		cc := c.Add(V(0, 0, -h*0.2))
		k.box(cc, V(0.02, w, ht), QuatIdent, colBlack, "")
		for i := -5; i <= 5; i++ {
			for j := -1; j <= 1; j++ {
				k.box(cc.Add(V(0.012, float64(i)*w/5.5, float64(j)*ht/1.7)), V(0.004, w/14, ht/4), QuatFromAxisAngle(V(1, 0, 0), 0.5), V3c(0.1, 0.1, 0.11), "")
			}
		}
		k.box(c.Add(V(0.02, 0, h*0.12)), V(0.01, 0.07, 0.025), QuatIdent, l.Chrome, "")
	default:
		return false
	}
	return true
}

// kxHood draws hood options on the hood panel (they fly off with it).
func (bb *BodyBuild) kxHood(def *Def, k kit, x0, x1, z0, z1 float64) {
	l := def.Look
	at := func(t float64) Vec3 { return V(x0+(x1-x0)*t, 0, z0+(z1-z0)*t+0.012) }
	switch {
	case hasExtra(l, "hood_vents"):
		for _, y := range []float64{-0.32, 0.32} {
			for i := 0; i < 5; i++ {
				k.box(at(0.55).Add(V(float64(i)*0.05-0.1, y, 0)), V(0.012, 0.12, 0.006), QuatIdent, colBlack, "")
			}
		}
	case hasExtra(l, "carbon_hood"):
		k.box(at(0.5), V((x1-x0)/2*0.97, bb.hwAt((x0+x1)/2)*0.86, 0.006), QuatFromAxisAngle(V(0, 1, 0), math.Atan2(z0-z1, x1-x0)), colCarbonWeave, "")
	case hasExtra(l, "hood_scoop"):
		p := at(0.35)
		k.box(p.Add(V(0, 0, 0.05)), V(0.3, 0.3, 0.05), QuatIdent, def.Color, "")
		k.box(p.Add(V(-0.29, 0, 0.05)), V(0.012, 0.26, 0.035), QuatIdent, colBlack, "") // opening faces the windscreen
	}
}

var colCarbonWeave = [3]float32{0.035, 0.035, 0.04}

// kxExtra builds a KX option part; false if unknown.
func (bb *BodyBuild) kxExtra(def *Def, e string, front, rearStruct []int32) bool {
	sh := bb.shape
	l := def.Look
	k := def.Strength
	nose := &bb.sts[len(bb.sts)-1]
	switch e {
	case "front_lip":
		kt := bb.kit(bb.stationAnchor(bb.xf, false))
		kt.box(V(bb.xf+0.04, 0, nose.floorZ+0.01), V(0.06, nose.hw*0.95, 0.008), QuatIdent, colBlack, "")
	case "rally_guard":
		p := V(bb.xf+0.06, 0, nose.floorZ+0.02)
		ids, a := bb.unit(PartExtra, p, V(0, 0.3, 0), V(0, 0, 0.12), V(-0.3, 0, 0), 12)
		bb.mount(PartExtra, ids, front, 5000, k)
		kt := bb.kit(a)
		kt.box(p.Add(V(-0.25, 0, -0.03)), V(0.4, nose.hw*0.7, 0.008), QuatFromAxisAngle(V(0, 1, 0), 0.1), V3c(0.55, 0.55, 0.57), "") // skid plate
		for _, y := range []float64{-0.25, 0.25} {
			kt.cyl(p.Add(V(0.02, y, 0.1)), V(0, 0, 1), 0.022, 0.12, colBlack, "")
		}
		kt.cyl(p.Add(V(0.03, 0, 0.2)), V(0, 1, 0), 0.022, 0.3, colBlack, "")
	case "drag_nose":
		kt := bb.kit(bb.stationAnchor(bb.xf, false))
		kt.box(V(bb.xf+0.01, 0, nose.floorZ+0.06), V(0.02, nose.hw*0.4, 0.05), QuatIdent, colBlack, "") // intake
		kt.box(V(bb.xf+0.012, 0, nose.topZ-0.05), V(0.012, 0.18, 0.02), QuatIdent, l.Accent, "")
	case "ducktail":
		kt := bb.kit(bb.stationAnchor(bb.xr+0.2, false))
		z := bb.sts[0].topZ
		kt.box(V(bb.xr+0.12, 0, z+0.03), V(0.12, bb.sts[0].hw*0.9, 0.012), QuatFromAxisAngle(V(0, 1, 0), 0.3), def.Color, "")
	case "gt_wing": // swan-neck wing on a bolted mount
		p := V(bb.xr+0.25, 0, bb.topAt(bb.xr+0.25)+0.32)
		ids, a := bb.unit(PartExtra, p, V(0, 0.5, 0), V(0, 0, 0.12), V(0.2, 0, 0), 8)
		bb.mount(PartExtra, ids, rearStruct, 3500, k)
		kt := bb.kit(a)
		for _, y := range []float64{-0.4, 0.4} {
			pipe(kt, V(bb.xr+0.35, y, bb.topAt(bb.xr+0.35)), p.Add(V(-0.05, y, 0.02)), 0.012, colBlack)
		}
		kt.box(p.Add(V(0, 0, 0.04)), V(0.15, sh.HalfWidth*0.92, 0.01), QuatFromAxisAngle(V(0, 1, 0), 0.15), colCarbonWeave, "")
		for _, y := range []float64{-1, 1} {
			kt.box(p.Add(V(0, y*sh.HalfWidth*0.93, 0.03)), V(0.18, 0.006, 0.08), QuatIdent, colCarbonWeave, "") // end plates
		}
	case "rally_flaps":
		roof := bb.stationAnchor(sh.RoofRear, true)
		kr := bb.kit(roof)
		kr.box(V(sh.RoofRear-0.05, 0, sh.RoofZ+0.02), V(0.1, sh.HalfWidth-sh.RoofInset-0.04, 0.01), QuatFromAxisAngle(V(0, 1, 0), 0.2), def.Color, "")
		for _, ys := range []float64{1, -1} { // mud flaps behind the wheels
			kt := bb.kit(bb.stationAnchor(-sh.Wheelbase/2, false))
			kt.box(V(-sh.Wheelbase/2-def.Rear.Radius-0.1, ys*def.Rear.HalfTrack, 0.18), V(0.006, def.Rear.Width/2+0.03, 0.15), QuatIdent, V3c(0.1, 0.25, 0.75), "")
		}
	case "wide_arches":
		for _, ax := range []float64{sh.Wheelbase / 2, -sh.Wheelbase / 2} {
			ka := bb.kit(bb.stationAnchor(ax, false))
			for _, ys := range []float64{1, -1} {
				ka.box(V(ax, ys*(sh.HalfWidth+0.02), sh.FloorZ+0.3), V(bb.archHalf+0.08, 0.04, 0.03), QuatIdent, def.Color, "")
				for _, dx := range []float64{-1, 1} {
					ka.box(V(ax+dx*(bb.archHalf+0.04), ys*(sh.HalfWidth+0.02), sh.FloorZ+0.17), V(0.04, 0.04, 0.12), QuatIdent, def.Color, "")
				}
			}
		}
	case "fog_lights":
		kt := bb.kit(bb.stationAnchor(bb.xf, false))
		for _, ys := range []float64{1, -1} {
			c := V(bb.xf+0.02, ys*nose.hw*0.7, nose.floorZ+0.12)
			kt.cyl(c, V(1, 0, 0), 0.045, 0.02, colBlack, "")
			kt.cyl(c.Add(V(0.02, 0, 0)), V(1, 0, 0), 0.038, 0.006, V3c(1.6, 1.25, 0.4), "emit").animate("lamp_extra", c, V(1, 0, 0))
		}
	case "roof_pods":
		p := V(sh.RoofFront-0.15, 0, sh.RoofZ+0.08)
		roof := bb.stationNodes(sh.RoofFront-0.6, sh.RoofFront+0.01, true)
		ids, a := bb.unit(PartExtra, p, V(0, 0.4, 0), V(0, 0, 0.08), V(-0.1, 0, 0), 7)
		bb.mount(PartExtra, ids, roof, 2500, k)
		kt := bb.kit(a)
		kt.box(p, V(0.02, sh.HalfWidth-sh.RoofInset-0.1, 0.015), QuatIdent, colBlack, "")
		for i := -3; i <= 3; i += 2 {
			c := p.Add(V(0.03, float64(i)*0.13, 0.06))
			kt.cyl(c, V(1, 0, 0), 0.07, 0.04, colBlack, "")
			kt.cyl(c.Add(V(0.042, 0, 0)), V(1, 0, 0), 0.06, 0.005, colLens, "emit").animate("lamp_extra", c, V(1, 0, 0))
		}
	case "led_bar":
		p := V(sh.RoofFront-0.1, 0, sh.RoofZ+0.07)
		roof := bb.stationNodes(sh.RoofFront-0.6, sh.RoofFront+0.01, true)
		ids, a := bb.unit(PartExtra, p, V(0, 0.4, 0), V(0, 0, 0.06), V(-0.1, 0, 0), 5)
		bb.mount(PartExtra, ids, roof, 2500, k)
		kt := bb.kit(a)
		w := sh.HalfWidth - sh.RoofInset - 0.05
		kt.box(p, V(0.04, w, 0.035), QuatIdent, colBlack, "")
		kt.box(p.Add(V(0.042, 0, 0)), V(0.004, w-0.02, 0.022), QuatIdent, colLens, "emit").animate("lamp_extra", p, V(1, 0, 0))
	case "roll_cage": // tube cage following the roof line
		kr := bb.kit(bb.stationAnchor((sh.RoofFront+sh.RoofRear)/2, true))
		tube := V3c(0.85, 0.85, 0.82)
		if hasExtra(l, "rally_gear") {
			tube = V3c(0.9, 0.85, 0.1)
		}
		floor := cabFloor(sh) + 0.05
		top := sh.RoofZ - 0.06
		hw := sh.HalfWidth - sh.RoofInset - 0.08
		xm := sh.RoofRear + 0.25 // main hoop behind the seats
		if xm < sh.RoofFront-1.1 {
			xm = sh.RoofFront - 1.1
		}
		for _, ys := range []float64{1, -1} {
			pipe(kr, V(xm, ys*(sh.HalfWidth-0.12), floor), V(xm, ys*hw, top), 0.02, tube)
			pipe(kr, V(sh.RoofFront-0.02, ys*hw, top), V(xm, ys*hw, top), 0.02, tube)
			pipe(kr, V(sh.RoofFront-0.02, ys*hw, top), V(sh.CabinFront-0.05, ys*(sh.HalfWidth-0.12), sh.BeltZ-0.05), 0.02, tube)
			pipe(kr, V(xm, ys*hw, top), V(xm-0.6, ys*(sh.HalfWidth-0.15), floor+0.1), 0.02, tube) // rear stays
		}
		pipe(kr, V(xm, hw, top), V(xm, -hw, top), 0.02, tube)
		pipe(kr, V(xm, hw, top), V(xm, -(sh.HalfWidth-0.12), floor+0.1), 0.018, tube) // diagonal
	case "rally_gear": // co-driver trip meter and intercom box, door numbers
		kd := bb.kit(bb.stationAnchor(sh.CabinFront, false))
		eye := eyePoint(sh)
		kd.box(V(eye.X+0.5, -eye.Y, sh.BeltZ+0.08), V(0.03, 0.08, 0.04), QuatIdent, colBlack, "")
		kd.box(V(eye.X+0.47, -eye.Y, sh.BeltZ+0.08), V(0.003, 0.06, 0.025), QuatIdent, V3c(0.2, 1.2, 0.3), "emit")
		for _, d := range bb.doors {
			for sd, ys := range []float64{1, -1} {
				_ = sd
				kt := bb.kit(bb.stationAnchor((d[0]+d[1])/2, false))
				kt.cyl(V((d[0]+d[1])/2, ys*(sh.HalfWidth+0.04), (sh.FloorZ+sh.BeltZ)/2), V(0, 1, 0), 0.16, 0.002, V3c(0.95, 0.95, 0.92), "")
			}
			break
		}
	case "bucket_seats": // handled by the interior builder
	default:
		return false
	}
	return true
}
