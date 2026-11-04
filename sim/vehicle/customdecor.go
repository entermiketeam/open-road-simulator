package vehicle

import (
	. "openroad/sim/mathx"
)

// Visual and structural parts of the universal customization (custom.go).

// doorSkin overlays carbon weave or armour plates on a customized door.
func (bb *BodyBuild) doorSkin(l Look, pr *panelResult, dr [2]float64, y, ys, zb, zt float64) {
	k := bb.kit(pr.anchor)
	c := V((dr[0]+dr[1])/2, y+ys*0.006, (zb+zt)/2)
	h := V((dr[1]-dr[0])/2-0.02, 0.003, (zt-zb)/2-0.03)
	switch l.Doors {
	case "carbon":
		k.box(c, h, QuatIdent, colCarbonWeave, "")
	case "armored":
		k.box(c.Add(V(0, ys*0.01, 0)), h, QuatIdent, V3c(0.28, 0.29, 0.27), "")
		for i := 0; i < 3; i++ { // rivet rows
			z := zb + 0.12 + float64(i)*(zt-zb-0.24)/2
			k.box(V(c.X, y+ys*0.02, z), V(h.X, 0.004, 0.008), QuatIdent, V3c(0.15, 0.15, 0.15), "")
		}
	}
}

// customExhaust draws the customized exhaust tips.
func (bb *BodyBuild) customExhaust(l Look, k kit, p Vec3) bool {
	steel := V3c(0.25, 0.24, 0.22)
	switch l.Exhaust {
	case "twin":
		k.cyl(p.Add(V(0.15, 0, 0)), V(1, 0, 0), 0.03, 0.2, steel, "")
		for _, dy := range []float64{-0.06, 0.06} {
			k.cyl(p.Add(V(-0.06, dy, 0)), V(1, 0, 0), 0.045, 0.04, l.Chrome, "")
			k.cyl(p.Add(V(-0.1, dy, 0)), V(1, 0, 0), 0.035, 0.002, colBlack, "")
		}
	case "straight":
		k.cyl(p.Add(V(0.1, 0, 0)), V(1, 0, 0), 0.04, 0.25, V3c(0.45, 0.3, 0.2), "") // heat-blued pipe
		k.cyl(p.Add(V(-0.17, 0, 0)), V(1, 0, 0), 0.042, 0.02, V3c(0.35, 0.3, 0.35), "")
	case "side": // runs forward to exit beside the sill
		sh := bb.shape
		x := -sh.Wheelbase/2 + bb.archHalf + 0.25
		y := -(sh.HalfWidth + 0.02)
		pipe(k, p, V(x, y, sh.FloorZ+0.05), 0.03, steel)
		k.cyl(V(x+0.25, y, sh.FloorZ+0.08), V(1, 0, 0), 0.045, 0.25, l.Chrome, "")
	default:
		return false
	}
	return true
}

// customExtra builds the parts added by customization; false if unknown.
func (bb *BodyBuild) customExtra(def *Def, e string, rearStruct []int32) bool {
	sh := bb.shape
	l := def.Look
	k := def.Strength
	tail := &bb.sts[0]
	switch e {
	case "side_skirts":
		for i := 1; i+1 < len(bb.sts)-1; i++ {
			a, c := &bb.sts[i], &bb.sts[i+1]
			if xm := (a.x + c.x) / 2; abs(xm-sh.Wheelbase/2) < bb.archHalf || abs(xm+sh.Wheelbase/2) < bb.archHalf {
				continue // not across the arches
			}
			for sd, ys := range []float64{1, -1} {
				bb.kit(bb.anchor(a.F[sd], c.F[sd], a.T[sd])).box(V((a.x+c.x)/2, ys*(a.hw+0.03), a.floorZ+0.04), V((c.x-a.x)/2+0.005, 0.03, 0.06), QuatIdent, def.Color, "")
			}
		}
	case "rear_diffuser":
		kt := bb.kit(bb.stationAnchor(bb.xr+0.3, false))
		kt.box(V(bb.xr+0.15, 0, tail.floorZ+0.02), V(0.2, tail.hw*0.7, 0.012), QuatFromAxisAngle(V(0, 1, 0), 0.2), colCarbonWeave, "")
		for i := -3; i <= 3; i++ {
			kt.box(V(bb.xr+0.12, float64(i)*tail.hw*0.2, tail.floorZ+0.05), V(0.18, 0.006, 0.04), QuatIdent, colCarbonWeave, "")
		}
	case "rear_step":
		p := V(bb.xr-0.1, 0, tail.floorZ+0.05)
		ids, a := bb.unit(PartExtra, p, V(0, 0.4, 0), V(0, 0, 0.1), V(0.15, 0, 0), 12)
		bb.mount(PartExtra, ids, rearStruct, 6000, k)
		kt := bb.kit(a)
		kt.box(p, V(0.08, tail.hw*0.95, 0.07), QuatIdent, V3c(0.12, 0.12, 0.13), "")
		kt.box(p.Add(V(0, 0, 0.072)), V(0.07, tail.hw*0.9, 0.004), QuatIdent, V3c(0.5, 0.5, 0.52), "") // tread plate
	case "rear_guard":
		p := V(bb.xr-0.12, 0, tail.floorZ+0.2)
		ids, a := bb.unit(PartExtra, p, V(0, 0.4, 0), V(0, 0, 0.2), V(0.15, 0, 0), 10)
		bb.mount(PartExtra, ids, rearStruct, 5000, k)
		kt := bb.kit(a)
		kt.cyl(p, V(0, 1, 0), 0.03, tail.hw*0.95, colBlack, "")
		for _, y := range []float64{-0.5, 0.5} {
			kt.cyl(p.Add(V(0, y*tail.hw*1.4, -0.12)), V(0, 0, 1), 0.03, 0.15, colBlack, "")
		}
	case "bed_load":
		// 350 kg of crates strapped to the bed: a real mass on breakable
		// straps, so the suspension carries it and a crash can throw it.
		bed := bb.stationNodes(bb.xr-0.01, sh.CabinRear+0.01, false)
		x0, x1 := bb.xr+0.2, sh.CabinRear-0.15
		p := V((x0+x1)/2, 0, sh.FloorZ+0.05)
		ids, a := bb.unit(PartExtra, p, V((x1-x0)*0.4, 0, 0), V(0, sh.HalfWidth*0.6, 0), V(0, 0, 0.35), 350)
		bb.mount(PartExtra, ids, bed, 25000, k)
		kt := bb.kit(a)
		hx := (x1 - x0) / 4
		for i, c := range [][2]float64{{-1, 1}, {-1, -1}, {1, 1}, {1, -1}} {
			h := 0.18 + 0.05*float64(i%2)
			col := V3c(0.55, 0.4, 0.22)
			if i%3 == 0 {
				col = V3c(0.42, 0.3, 0.17)
			}
			cc := V(p.X+c[0]*hx, c[1]*sh.HalfWidth*0.38, p.Z+h)
			kt.box(cc, V(hx*0.92, sh.HalfWidth*0.36, h), QuatIdent, col, "")
		}
		for _, x := range []float64{-hx, hx} { // ratchet straps
			kt.box(V(p.X+x, 0, p.Z+0.47), V(0.025, sh.HalfWidth*0.8, 0.004), QuatIdent, V3c(0.9, 0.55, 0.05), "")
		}
	default:
		return false
	}
	_ = l
	return true
}

func abs(x float64) float64 {
	if x < 0 {
		return -x
	}
	return x
}
