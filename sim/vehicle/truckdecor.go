package vehicle

import (
	"math"

	. "openroad/sim/mathx"
)

// Styling of the trucks and the trailer: grilles, mirrors, the exposed
// chassis under the high body, and the per-truck extras. Body-anchored
// decor follows the nearest structure; the light bar and the roof ladder
// are bolted parts (they can be torn off). Emergency lights carry the tags
// beacon_a / beacon_b, which renderers flash in turn while the lights are on.

var (
	colAluTruck = [3]float32{0.62, 0.63, 0.65}
	colBeaconR  = [3]float32{1.6, 0.05, 0.03}
	colBeaconB  = [3]float32{0.08, 0.25, 1.8}
	colWhiteLit = [3]float32{1.5, 1.5, 1.4}
	colReflect  = [3]float32{0.95, 0.75, 0.05}
)

// truckGrille draws the truck grilles (called from grilleDecor).
func (bb *BodyBuild) truckGrille(l Look, a int, c Vec3, nose *station) bool {
	k := bb.kit(a)
	h := nose.topZ - nose.floorZ
	switch l.Grille {
	case "cabover": // flat front: wide black grille, chrome slats, badge bar
		w, ht := nose.hw*0.62, h*0.16
		k.box(c, V(0.02, w, ht), QuatIdent, colBlack, "")
		for i := -2; i <= 2; i++ {
			k.box(c.Add(V(0.014, 0, float64(i)*ht*0.4)), V(0.01, w, 0.018), QuatIdent, l.Chrome, "")
		}
		k.box(c.Add(V(0.02, 0, ht+0.07)), V(0.012, w*0.55, 0.03), QuatIdent, l.Accent, "")
		k.box(c.Add(V(0.025, 0, ht+0.07)), V(0.01, 0.16, 0.022), QuatIdent, l.Chrome, "")
	case "truck_bars": // long-hood truck: tall chrome grille with vertical bars
		w, ht := nose.hw*0.55, h*0.34
		cc := c.Add(V(0, 0, -h*0.12))
		k.box(cc, V(0.02, w, ht), QuatIdent, colBlack, "")
		for i := -7; i <= 7; i++ {
			k.box(cc.Add(V(0.012, float64(i)*w/7.5, 0)), V(0.01, 0.012, ht), QuatIdent, l.Chrome, "")
		}
		for _, s := range []float64{-1, 1} {
			k.box(cc.Add(V(0.015, 0, s*(ht+0.03))), V(0.025, w+0.05, 0.035), QuatIdent, l.Chrome, "")
			k.box(cc.Add(V(0.015, s*(w+0.03), 0)), V(0.025, 0.035, ht+0.06), QuatIdent, l.Chrome, "")
		}
		k.box(cc.Add(V(0.04, 0, ht+0.1)), V(0.012, 0.18, 0.05), QuatIdent, l.Chrome, "") // name plate
	case "tipper_guard": // dump truck: black mesh grille behind a steel guard
		w, ht := nose.hw*0.55, h*0.34
		cc := c.Add(V(0, 0, -h*0.12))
		k.box(cc, V(0.02, w, ht), QuatIdent, colBlack, "")
		for i := -5; i <= 5; i++ {
			for _, a := range []float64{0.7, -0.7} {
				k.box(cc.Add(V(0.012, float64(i)*w/5.5, 0)), V(0.006, 0.006, ht*0.98), QuatFromAxisAngle(V(1, 0, 0), a*0.25), V3c(0.15, 0.15, 0.16), "")
			}
		}
		for _, s := range []float64{-1, 1} { // guard uprights and rails
			k.box(cc.Add(V(0.07, s*w*0.6, 0)), V(0.03, 0.035, ht+0.05), QuatIdent, V3c(0.12, 0.12, 0.12), "")
			k.box(cc.Add(V(0.07, 0, s*ht*0.6)), V(0.03, w+0.04, 0.03), QuatIdent, V3c(0.12, 0.12, 0.12), "")
		}
		k.box(cc.Add(V(0.04, 0, ht+0.1)), V(0.012, 0.18, 0.05), QuatIdent, l.Chrome, "") // name plate
	case "fire": // chrome grille, red surround, white "rescue" band
		w, ht := nose.hw*0.5, h*0.18
		k.box(c, V(0.02, w, ht), QuatIdent, l.Chrome, "")
		for i := -4; i <= 4; i++ {
			k.box(c.Add(V(0.014, 0, float64(i)*ht/4.5)), V(0.01, w-0.02, 0.008), QuatIdent, colBlack, "")
		}
		k.box(c.Add(V(0.02, 0, ht+0.09)), V(0.012, nose.hw*0.95, 0.04), QuatIdent, l.Trim, "")
		for _, s := range []float64{-1, 1} { // grille flashers
			k.box(c.Add(V(0.025, s*(w+0.12), 0)), V(0.012, 0.06, 0.03), QuatIdent, colBeaconR, "emit").animate(beaconTag(s), c, V(1, 0, 0))
		}
	default:
		return false
	}
	return true
}

func beaconTag(s float64) string {
	if s > 0 {
		return "beacon_a"
	}
	return "beacon_b"
}

// truckMirror draws the large truck mirrors on their arms.
func (bb *BodyBuild) truckMirror(l Look, a int, p Vec3, ys float64) bool {
	if l.Mirror != "truck" {
		return false
	}
	k := bb.kit(a)
	out := V(0, ys, 0)
	pipe(k, p, p.Add(out.Scale(0.28)).Add(V(0, 0, 0.12)), 0.012, l.Chrome)
	pipe(k, p.Add(V(0, 0, 0.02)), p.Add(out.Scale(0.28)).Add(V(0, 0, -0.18)), 0.012, l.Chrome)
	m := p.Add(out.Scale(0.3))
	k.box(m.Add(V(0, 0, 0.05)), V(0.03, 0.08, 0.17), QuatIdent, colBlack, "")
	k.box(m.Add(V(-0.032, 0, 0.05)), V(0.003, 0.07, 0.16), QuatIdent, colGlass, "")
	k.box(m.Add(V(0, 0, -0.2)), V(0.03, 0.08, 0.06), QuatIdent, colBlack, "") // wide-angle mirror
	k.box(m.Add(V(-0.032, 0, -0.2)), V(0.003, 0.07, 0.05), QuatIdent, colGlass, "")
	return true
}

// truckChassis draws what shows under a high body: frame rails and
// cross members (trucks and trailers).
func (bb *BodyBuild) truckChassis(def *Def) {
	sh := bb.shape
	steel := V3c(0.07, 0.07, 0.075)
	if def.Category == CategoryTrailer {
		steel = V3c(0.15, 0.15, 0.16)
	}
	rail := 0.42 * sh.HalfWidth
	for i := 1; i+1 < len(bb.sts)-1; i++ {
		a, c := &bb.sts[i], &bb.sts[i+1]
		k := bb.kit(bb.anchor(a.F[0], c.F[0], a.F[1]))
		for _, y := range []float64{rail, -rail} {
			k.box(V((a.x+c.x)/2, y, sh.FloorZ-0.12), V((c.x-a.x)/2+0.01, 0.045, 0.12), QuatIdent, steel, "")
		}
		if i%2 == 0 {
			k.box(V(a.x, 0, sh.FloorZ-0.1), V(0.04, rail, 0.06), QuatIdent, steel, "")
		}
	}
}

// truckExtra builds one truck or trailer extra; false if unknown.
func (bb *BodyBuild) truckExtra(def *Def, e string, front, rearStruct []int32) bool {
	sh := bb.shape
	l := def.Look
	k := def.Strength
	fa, ra := sh.Wheelbase/2, -sh.Wheelbase/2
	body := func(x float64) kit { return bb.kit(bb.stationAnchor(x, false)) }
	roofKit := func(x float64) kit { return bb.kit(bb.stationAnchor(x, true)) }
	switch e {
	case "truck_steps": // two steps and a grab handle under each front door
		if len(bb.doors) == 0 {
			return true
		}
		for di, d := range bb.doors {
			x := d[1] - 0.35
			if di > 0 {
				x = (d[0] + d[1]) / 2
			}
			kt := body(x)
			for _, ys := range []float64{1, -1} {
				for i, z := range []float64{sh.FloorZ - 0.32, sh.FloorZ - 0.02} {
					y := ys * (sh.HalfWidth - 0.05 - 0.08*float64(i))
					kt.box(V(x, y, z), V(0.2, 0.12, 0.02), QuatIdent, colAluTruck, "")
					kt.box(V(x, y, z-0.04), V(0.2, 0.12, 0.02), QuatIdent, colBlack, "")
				}
				kt.cyl(V(d[0]+0.06, ys*(sh.HalfWidth+0.06), (sh.FloorZ+sh.BeltZ)/2), V(0, 0, 1), 0.015, 0.3, l.Chrome, "")
			}
		}
	case "fuel_tank": // diesel tank and air tank slung from the frame
		x := (fa - bb.archHalf + ra + bb.archHalf) / 2
		kt := body(x)
		y := sh.HalfWidth - 0.32
		kt.cyl(V(x, y, sh.FloorZ-0.3), V(1, 0, 0), 0.27, 0.55, colAluTruck, "")
		kt.cyl(V(x+0.56, y, sh.FloorZ-0.3), V(1, 0, 0), 0.2, 0.012, V3c(0.4, 0.4, 0.42), "")
		kt.cyl(V(x+0.2, y+0.05, sh.FloorZ-0.03), V(0, 0, 1), 0.05, 0.02, colBlack, "") // filler cap
		for _, dx := range []float64{-0.35, 0.35} {
			kt.box(V(x+dx, y, sh.FloorZ-0.3), V(0.025, 0.29, 0.29), QuatIdent, colBlack, "")
		}
		kt.cyl(V(x, -y-0.05, sh.FloorZ-0.25), V(1, 0, 0), 0.16, 0.4, V3c(0.12, 0.12, 0.13), "") // air tank
		kt.box(V(x+0.6, -y, sh.FloorZ-0.25), V(0.25, 0.22, 0.18), QuatIdent, colBlack, "")      // battery box
	case "box_body": // cargo box: rub rails, corner posts, roof rail, roller door
		x0, x1 := bb.xr+0.02, sh.CargoFront
		z0, z1 := sh.FloorZ, sh.RoofZ
		for i := 0; i+1 < len(bb.sts); i++ {
			a, c := &bb.sts[i], &bb.sts[i+1]
			if c.x > x1+0.01 {
				break
			}
			for sd, ys := range []float64{1, -1} {
				kt := bb.kit(bb.anchor(a.F[sd], c.F[sd], a.T[sd]))
				xm, hl := (a.x+c.x)/2, (c.x-a.x)/2+0.005
				y := ys * (a.hw + 0.02)
				kt.box(V(xm, y, z0+0.12), V(hl, 0.02, 0.04), QuatIdent, colAluTruck, "")
				kt.box(V(xm, y, (z0+z1)/2+0.15), V(hl, 0.008, 0.18), QuatIdent, l.Accent, "") // livery band
				kt.box(V(xm, y, z1-0.04), V(hl, 0.02, 0.035), QuatIdent, colAluTruck, "")
			}
		}
		for _, x := range []float64{x0, x1 - 0.02} {
			kt := body(x)
			for _, ys := range []float64{1, -1} {
				kt.box(V(x, ys*(sh.HalfWidth+0.015), (z0+z1)/2), V(0.04, 0.03, (z1-z0)/2), QuatIdent, colAluTruck, "")
			}
		}
		kr := body(bb.xr + 0.3)
		rx := bb.xr - 0.045
		for i := 0; i < 16; i++ { // roller door slats
			z := z0 + 0.1 + float64(i)*(z1-z0-0.25)/15
			kr.box(V(rx, 0, z), V(0.012, sh.HalfWidth-0.12, 0.012), QuatIdent, V3c(0.75, 0.75, 0.73), "")
		}
		kr.box(V(rx-0.01, 0, z0+0.2), V(0.015, 0.15, 0.03), QuatIdent, colBlack, "") // handle
		for _, ys := range []float64{1, -1} {
			kr.box(V(rx, ys*(sh.HalfWidth-0.3), z0+0.05), V(0.01, 0.25, 0.04), QuatIdent, colReflect, "")
		}
	case "sun_visor":
		kt := roofKit(sh.RoofFront)
		kt.box(V(sh.RoofFront+0.12, 0, sh.RoofZ-0.04), V(0.16, sh.HalfWidth-0.1, 0.012), QuatFromAxisAngle(V(0, 1, 0), 0.25), def.Color, "")
		for _, y := range []float64{-0.6, -0.2, 0.2, 0.6} { // marker lights on the visor
			kt.box(V(sh.RoofFront+0.27, y, sh.RoofZ-0.07), V(0.02, 0.04, 0.015), QuatIdent, colAmber, "emit")
		}
	case "mudflaps":
		kt := body(ra - bb.archHalf)
		for _, ys := range []float64{1, -1} {
			kt.box(V(ra-bb.archHalf+0.05, ys*def.Rear.HalfTrack, 0.42), V(0.008, def.Rear.Width/2+0.04, 0.24), QuatIdent, colBlack, "")
		}
	case "exhaust_stack": // vertical chrome stack behind the cab
		x := sh.CabinRear - 0.12
		kt := body(x)
		y := -(sh.HalfWidth - 0.12)
		kt.cyl(V(x, y, (sh.FloorZ+sh.RoofZ+0.4)/2), V(0, 0, 1), 0.065, (sh.RoofZ+0.4-sh.FloorZ)/2, l.Chrome, "")
		kt.cyl(V(x, y, sh.FloorZ+0.9), V(0, 0, 1), 0.085, 0.35, V3c(0.3, 0.3, 0.32), "") // heat shield
		kt.cyl(V(x, y, sh.RoofZ+0.42), V(-0.6, 0, 1), 0.066, 0.04, colBlack, "")         // rain cap
	case "headache_rack": // steel guard frame over the back of the cab
		x := sh.CabinRear - 0.06
		kt := body(x)
		zt := sh.RoofZ - 0.05
		hw := sh.HalfWidth - 0.08
		for _, ys := range []float64{1, -1} {
			kt.box(V(x, ys*hw, (sh.DeckZ+zt)/2), V(0.04, 0.04, (zt-sh.DeckZ)/2), QuatIdent, colBlack, "")
		}
		kt.box(V(x, 0, zt), V(0.05, hw+0.04, 0.04), QuatIdent, colBlack, "")
		for i := -6; i <= 6; i++ {
			kt.box(V(x, float64(i)*hw/6.5, (sh.DeckZ+zt)/2), V(0.012, 0.012, (zt-sh.DeckZ)/2), QuatIdent, V3c(0.12, 0.12, 0.13), "")
		}
	case "air_horns":
		kt := roofKit(sh.RoofFront - 0.4)
		for i, y := range []float64{0.3, 0.45} {
			kt.cyl(V(sh.RoofFront-0.4, y, sh.RoofZ+0.07), V(1, 0, 0), 0.04+0.01*float64(i), 0.2+0.08*float64(i), l.Chrome, "")
		}
	case "push_bumper":
		kt := bb.kit(bb.stationAnchor(bb.xf, false))
		z := bb.sts[len(bb.sts)-1].floorZ + 0.12
		kt.box(V(bb.xf+0.12, 0, z), V(0.1, sh.HalfWidth-0.05, 0.16), QuatIdent, l.Chrome, "")
		for _, y := range []float64{-0.5, 0.5} {
			kt.box(V(bb.xf+0.23, y, z), V(0.012, 0.18, 0.05), QuatIdent, colReflect, "")
		}
	case "fire_body": // equipment lockers with roller shutters, pump panel, hose reel
		x0, x1 := bb.xr+0.12, sh.CargoFront-0.08
		n := 3
		lw := (x1 - x0) / float64(n)
		z0, z1 := sh.FloorZ+0.08, sh.RoofZ-0.12
		for i := 0; i < n; i++ {
			xc := x0 + lw*(float64(i)+0.5)
			kt := body(xc)
			for _, ys := range []float64{1, -1} {
				y := ys * (bb.hwAt(xc) + 0.02)
				if i == n-1 && ys < 0 { // pump panel instead of a locker
					kt.box(V(xc, y, (z0+z1)/2), V(lw/2-0.04, 0.012, (z1-z0)/2), QuatIdent, V3c(0.75, 0.76, 0.78), "")
					for g := 0; g < 4; g++ {
						kt.cyl(V(xc-0.35+float64(g)*0.23, y+ys*0.015, z1-0.35), V(0, 1, 0), 0.06, 0.012, V3c(0.95, 0.95, 0.92), "")
					}
					for g := 0; g < 3; g++ {
						kt.cyl(V(xc-0.3+float64(g)*0.3, y+ys*0.06, z0+0.35), V(0, 1, 0), 0.07, 0.06, V3c(0.85, 0.7, 0.15), "") // outlets
					}
					continue
				}
				kt.box(V(xc, y, (z0+z1)/2), V(lw/2-0.04, 0.012, (z1-z0)/2), QuatIdent, colAluTruck, "")
				for r := 0; r < 14; r++ {
					z := z0 + 0.08 + float64(r)*(z1-z0-0.16)/13
					kt.box(V(xc, y+ys*0.012, z), V(lw/2-0.06, 0.006, 0.008), QuatIdent, V3c(0.45, 0.46, 0.48), "")
				}
				kt.box(V(xc, y+ys*0.02, z0+0.06), V(0.12, 0.012, 0.025), QuatIdent, colBlack, "") // handle bar
			}
		}
		// Reflective band along the whole body and cab, rear chevrons.
		for i := 1; i+1 < len(bb.sts)-1; i++ {
			a, c := &bb.sts[i], &bb.sts[i+1]
			for sd, ys := range []float64{1, -1} {
				bb.kit(bb.anchor(a.F[sd], c.F[sd], a.T[sd])).box(V((a.x+c.x)/2, ys*(a.hw+0.035), sh.FloorZ+0.04), V((c.x-a.x)/2, 0.006, 0.05), QuatIdent, l.Trim, "")
			}
		}
		kr := body(bb.xr + 0.3)
		for i := -4; i <= 4; i++ {
			kr.box(V(bb.xr-0.05, float64(i)*0.25, sh.FloorZ+0.35), V(0.01, 0.07, 0.25), QuatFromAxisAngle(V(1, 0, 0), 0.5*float64((i+8)%2*2-1)), [][3]float32{colReflect, colRed}[(i+8)%2], "")
		}
		kh := body(bb.xr + 0.5) // hose reel on the rear deck
		kh.cyl(V(bb.xr+0.5, 0, sh.RoofZ+0.25), V(0, 1, 0), 0.25, 0.45, V3c(0.85, 0.75, 0.2), "")
		kh.cyl(V(bb.xr+0.5, 0, sh.RoofZ+0.25), V(0, 1, 0), 0.32, 0.02, colAluTruck, "")
	case "light_bar": // bolted roof light bar over the windscreen
		p := V(sh.RoofFront-0.25, 0, sh.RoofZ+0.07)
		roof := bb.stationNodes(sh.RoofFront-0.8, sh.RoofFront+0.01, true)
		ids, a := bb.unit(PartExtra, p, V(0, 0.5, 0), V(0, 0, 0.08), V(-0.15, 0, 0), 12)
		bb.mount(PartExtra, ids, roof, 3500, k)
		kt := bb.kit(a)
		w := sh.HalfWidth - sh.RoofInset - 0.12
		kt.box(p, V(0.14, w, 0.05), QuatIdent, colBlack, "")
		for i := -5; i <= 5; i++ {
			y := float64(i) * w / 5.6
			col, tag := colBeaconR, "beacon_a"
			if i%2 != 0 {
				col, tag = colBeaconB, "beacon_b"
			}
			if i == 0 {
				col = colWhiteLit
			}
			kt.box(p.Add(V(0, y, 0.035)), V(0.13, w/12.5, 0.045), QuatIdent, col, "emit").animate(tag, p, V(1, 0, 0))
		}
	case "roof_ladder": // aluminium extension ladder on the body roof
		x0, x1 := bb.xr+0.4, sh.CargoFront-0.2
		p := V((x0+x1)/2, -(sh.HalfWidth - sh.RoofInset - 0.45), sh.RoofZ+0.12)
		roof := bb.stationNodes(x0, x1, true)
		ids, a := bb.unit(PartExtra, p, V(0.8, 0, 0), V(0, 0.3, 0), V(0, 0, 0.05), 30)
		bb.mount(PartExtra, ids, roof, 5000, k)
		kt := bb.kit(a)
		half := (x1 - x0) / 2
		for _, dy := range []float64{-0.22, 0.22} {
			kt.box(p.Add(V(0, dy, 0)), V(half, 0.025, 0.04), QuatIdent, colAluTruck, "")
		}
		for x := -half + 0.15; x < half; x += 0.3 {
			kt.cyl(p.Add(V(x, 0, 0)), V(0, 1, 0), 0.016, 0.22, colAluTruck, "")
		}
		for _, dx := range []float64{-half * 0.7, half * 0.7} {
			kt.box(p.Add(V(dx, 0, -0.08)), V(0.04, 0.3, 0.04), QuatIdent, colBlack, "") // brackets
		}
	case "fire_beacons": // rotating beacons at the rear corners, side flashers
		kr := roofKit(bb.xr + 0.2)
		for _, ys := range []float64{1, -1} {
			c := V(bb.xr+0.15, ys*(sh.HalfWidth-sh.RoofInset-0.15), sh.RoofZ+0.1)
			kr.cyl(c.Add(V(0, 0, -0.05)), V(0, 0, 1), 0.08, 0.03, colBlack, "")
			kr.cyl(c, V(0, 0, 1), 0.07, 0.07, [][3]float32{colBeaconR, colBeaconB}[int(ys+1)/2], "emit").animate(beaconTag(-ys), c, V(0, 0, 1))
		}
		for _, x := range []float64{sh.CargoFront - 0.3, bb.xr + 0.6} {
			kt := body(x)
			for _, ys := range []float64{1, -1} {
				kt.box(V(x, ys*(bb.hwAt(x)+0.03), sh.RoofZ-0.25), V(0.08, 0.015, 0.04), QuatIdent, colBeaconR, "emit").animate(beaconTag(ys), V(x, 0, sh.RoofZ), V(0, 0, 1))
			}
		}
	case "cargo_crates": // a load of crates and a pallet strapped in the bed
		x0, x1 := bb.xr+0.25, bb.xf-0.25
		z := sh.FloorZ + 0.02
		for i, xc := range []float64{x1 - 0.5, x1 - 1.6, x0 + 1.6, x0 + 0.5} {
			kt := body(xc)
			for j, y := range []float64{0.48, -0.48} {
				h := 0.32 + 0.12*float64((i+j)%3)
				col := V3c(0.55, 0.4, 0.22)
				if (i+j)%2 == 1 {
					col = V3c(0.45, 0.32, 0.18)
				}
				kt.box(V(xc, y, z+0.07), V(0.46, 0.46, 0.06), QuatIdent, V3c(0.5, 0.42, 0.3), "") // pallet
				kt.box(V(xc, y, z+0.14+h), V(0.42, 0.42, h), QuatIdent, col, "")
				kt.box(V(xc, y, z+0.14+2*h+0.004), V(0.425, 0.03, 0.004), QuatIdent, l.Accent, "") // strap
			}
		}
	case "trailer_fenders": // tandem mudguards, side reflectors, front marker lights
		kt := body(0)
		for _, ys := range []float64{1, -1} {
			y := ys * def.Front.HalfTrack
			kt.box(V(0, y, def.Front.Radius*2+0.04), V(sh.Wheelbase/2+def.Front.Radius+0.05, def.Front.Width/2+0.05, 0.015), QuatIdent, colBlack, "")
			for _, x := range []float64{bb.xr + 0.4, 0, bb.xf - 0.4} {
				body(x).box(V(x, ys*(bb.hwAt(x)+0.02), sh.FloorZ+0.12), V(0.04, 0.008, 0.025), QuatIdent, colAmber, "emit")
			}
		}
		kf := body(bb.xf - 0.1)
		for _, ys := range []float64{1, -1} {
			kf.box(V(bb.xf+0.02, ys*(sh.HalfWidth-0.12), sh.DeckZ-0.08), V(0.01, 0.05, 0.03), QuatIdent, colLens, "emit")
			kf.box(V(bb.xf+0.02, ys*(sh.HalfWidth-0.12), sh.FloorZ+0.1), V(0.01, 0.06, 0.03), QuatIdent, colLens, "")
		}
	default:
		return false
	}
	return true
}

var _ = math.Pi
