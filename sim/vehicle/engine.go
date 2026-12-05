package vehicle

import (
	"math"
	"strings"

	. "openroad/sim/mathx"
)

// Engine bays: every combustion vehicle gets a visible engine built from
// decor over its physical components (enginephys.go). Each piece of decor
// rides on the component it belongs to: the pan on the oil pan nodes, the
// block on the block, the head and valve cover on the cylinder head, the
// manifold on the intake. So the engine shakes on its mounts, is shoved
// back in a frontal crash, and shows a head knocked askew or a pan pushed
// in, exactly as the soft body does. The radiator rides on the radiator
// node and the battery, reservoirs and brake booster on the body. It is
// seen once the hood is torn off (interaction mode, crashes). Decor itself
// has no physics.
//
// The layout follows the engine type, read from the engine's name:
// straight-six, V8, twin-turbo V6, transverse turbodiesel four, or a small
// twin hung under the bed of a cab-over truck.

var (
	colIron   = [3]float32{0.15, 0.15, 0.16}
	colAlu    = [3]float32{0.52, 0.53, 0.55}
	colSteel  = [3]float32{0.38, 0.38, 0.4}
	colRust   = [3]float32{0.3, 0.16, 0.09}
	colHot    = [3]float32{0.45, 0.3, 0.2} // heat-tinted turbo housings
	colTank   = [3]float32{0.75, 0.75, 0.68}
	colYellow = [3]float32{0.9, 0.7, 0.05}
	colCore   = [3]float32{0.05, 0.05, 0.055}
	colCarbon = [3]float32{0.04, 0.04, 0.045}
)

// eng places decor in an engine-local frame: x' along the crankshaft with
// the pulleys at +x', y' toward the intake side, z up, origin at the bottom
// centre of the oil pan. yaw turns the frame about Z (transverse engines).
type eng struct {
	k   kit
	o   Vec3
	q   Quat
	sw  float64 // scale of the side (y') offsets, to fit narrow bays
	l   float64 // block length along x'
	h   float64 // height from the pan to the top of the engine
	fan bool    // belt-driven fan at the front
	// The engine type (engineStyle) and the kits that carry the decor of
	// each physical component: block, heads (per bank), pan and intake.
	style      string
	kb, kp, ki kit
	kh         [2]kit
	kx         [2]kit // exhaust manifold (per bank)
	ka, kg     kit    // accessory drive, gearbox
}

// on selects the kit the following decor is mounted on.
func (e *eng) on(k kit) { e.k = k }

func (e *eng) at(p Vec3) Vec3 { return e.o.Add(e.q.Rotate(V(p.X, p.Y*e.sw, p.Z))) }

func (e *eng) box(c, h Vec3, q Quat, col [3]float32) *Decor {
	return e.k.box(e.at(c), h, e.q.Mul(q), col, "")
}

func (e *eng) cyl(c, axis Vec3, r, halfLen float64, col [3]float32) *Decor {
	return e.k.cyl(e.at(c), e.q.Rotate(axis), r, halfLen, col, "")
}

// pipe is a cylinder from a to b (engine-local points).
func (e *eng) pipe(a, b Vec3, r float64, col [3]float32) {
	pipe(e.k, e.at(a), e.at(b), r, col)
}

// pipe is a cylinder from a to b (vehicle rest coordinates).
func pipe(k kit, a, b Vec3, r float64, col [3]float32) {
	d := b.Sub(a)
	if d.Len() < 1e-4 {
		return
	}
	k.cyl(a.Add(d.Scale(0.5)), d, r, d.Len()/2, col, "")
}

// engineStyle classifies an engine by its name.
func engineStyle(name string) string {
	n := strings.ToLower(name)
	switch {
	case strings.Contains(n, "v8"):
		return "v8"
	case strings.Contains(n, "v6"):
		return "v6tt"
	case strings.Contains(n, "diesel") && strings.Contains(n, "six"):
		return "i6d" // truck diesel: long straight-six, big turbo
	case strings.Contains(n, "diesel"):
		return "i4d"
	case strings.Contains(n, "six"):
		return "i6" // also "twin-turbo straight-six": six cylinders, not a twin
	case strings.Contains(n, "twin"):
		return "twin"
	}
	return "i6"
}

// engineBay builds the engine and the parts around it.
func (bb *BodyBuild) engineBay(def *Def) {
	if len(bb.Engine) < 2 || def.Powertrain.Engine.Electric {
		return
	}
	sh := bb.shape
	last := len(bb.sts) - 1
	ex := def.EngineX
	st := &bb.sts[bb.stationIndex(ex)]
	e := &eng{k: bb.kit(bb.anchor(bb.Engine[0], bb.Engine[1], st.T[0])), q: QuatIdent, sw: 1}
	e.kb, e.kp, e.ki, e.kh = e.k, e.k, e.k, [2]kit{e.k, e.k}
	e.kx, e.ka, e.kg = [2]kit{e.k, e.k}, e.k, e.k
	style := engineStyle(def.Powertrain.Engine.Name)
	cover, accent := engineColors(def.Look.Interior)

	// Cab-over: the engine hangs under the bed floor.
	if ex < sh.CabinFront {
		n, l, tall, diesel := 2, 0.3, 0.22, false
		if style == "i6d" {
			n, l, tall, diesel = 6, 1.15, 0.75, true
		}
		// The oil pan keeps some ground clearance: under a low floor the
		// engine is a flatter underfloor unit.
		zb := math.Max(0.18, sh.FloorZ-0.02-tall)
		// Seen from the side just ahead of the rear wheels (the mass node
		// may sit over the axle).
		ex = math.Max(ex, -sh.Wheelbase/2+def.Rear.Radius+0.25+l/2)
		e.o, e.l, e.h = V(ex, 0, zb), l, sh.FloorZ-0.02-zb
		e.style = "twin"
		if diesel {
			e.style = "i6d"
		}
		bb.engineBlock(def, e) // the physical engine (enginephys.go)
		e.inline(n, colAlu, colAlu, cover, diesel)
		// A small radiator beside it, and the exhaust running back.
		bk := bb.kit(bb.stationAnchor(ex, false))
		bk.box(V(ex+0.05, -0.3, zb+e.h*0.55), V(0.12, 0.025, e.h*0.4), QuatIdent, colCore, "")
		pipe(bk, V(ex-0.05, 0.3, zb+e.h*0.55), V(ex+0.05, 0.3, zb+e.h*0.55), 0.03, colRubber)
		return
	}

	s1 := &bb.sts[last-1]
	radX := (s1.x+bb.sts[last].x)/2 - 0.05
	zb := sh.FloorZ + 0.08
	zt := bb.topAt(ex) - 0.035
	h := zt - zb
	ds := Sign(eyePoint(sh).Y) // driver's side
	if ds == 0 {
		ds = 1
	}
	fire := sh.CabinFront + 0.06 // firewall clearance
	e.h = h
	var throttle Vec3 // where the intake tube meets the engine (local)
	airbox := true
	// The engine's size and orientation: the physics and the decor share it.
	switch style {
	case "i6":
		e.l = math.Min(0.78, 2*(ex-fire))
		e.o, e.fan = V(ex, 0, zb), true
		throttle = V(e.l*0.42, 0.27, 0.68*h)
	case "v8":
		e.l = math.Min(0.66, 2*(ex-fire))
		e.o, e.fan = V(ex, 0, zb), true
		airbox = false // carburettor under a round air cleaner
	case "v6tt":
		e.l = math.Min(0.52, 2*(ex-fire))
		e.o = V(ex, 0, zb)
		airbox = false // the turbos breathe through the intercooler pipes
	case "i6d": // longitudinal truck diesel
		e.l = math.Min(1.2, 2*(ex-fire))
		e.o, e.fan = V(ex, 0, zb), true
		throttle = V(e.l*0.42, 0.27, 0.68*h)
	case "i4d": // transverse: crank across the car, intake to the front
		depth := radX - 0.04 - fire
		cx := fire + depth/2
		e.o, e.l, e.q = V(cx, 0, zb), 0.5, QuatFromYaw(-math.Pi/2)
		e.sw = math.Min(1, (depth/2)/0.33)
		throttle = V(-e.l*0.3, 0.3, 0.7*h)
	}
	e.style = style
	bb.engineBlock(def, e) // the physical engine (enginephys.go)
	switch style {
	case "i6":
		e.inline(6, colIron, colAlu, cover, false)
	case "v8":
		e.vee(8, colIron, cover, accent, true)
	case "v6tt":
		e.vee(6, colAlu, colCarbon, accent, false)
	case "i6d":
		e.inline(6, colIron, colAlu, cover, true)
	case "i4d":
		e.inline(4, colIron, colAlu, cover, true)
		e.on(e.kg)
		e.box(V(-e.l/2-0.14, 0, 0.36*h), V(0.14, 0.15, 0.2*h), QuatIdent, colAlu) // gearbox
	}
	e.on(e.kb)

	// Radiator behind the grille, on the radiator support.
	rk := bb.kit(bb.anchor(bb.Radiator, s1.T[0], s1.T[1]))
	rz0, rz1 := s1.floorZ+0.12, bb.topAt(radX)-0.06
	rw := s1.hw * 0.6
	rc := V(radX, 0, (rz0+rz1)/2)
	rk.box(rc, V(0.03, rw, (rz1-rz0)/2), QuatIdent, colCore, "")
	for _, s := range []float64{1, -1} {
		rk.box(rc.Add(V(0, s*(rw+0.025), 0)), V(0.035, 0.025, (rz1-rz0)/2+0.01), QuatIdent, colBlack, "") // end tanks
	}
	rk.cyl(V(radX, 0, rz1+0.02), V(0, 0, 1), 0.025, 0.015, colBlack, "") // filler cap
	if style == "v6tt" || style == "i6d" {                               // front-mounted intercooler ahead of the radiator, fed by the turbos
		ic := V(radX+0.07, 0, rz0+(rz1-rz0)*0.3)
		rk.box(ic, V(0.025, rw*0.9, (rz1-rz0)*0.28), QuatIdent, colAlu, "")
		for _, s := range []float64{1, -1} {
			pipe(e.k, e.at(V(e.l/2+0.25, s*0.3, 0.3*h)), V(radX-0.06, s*rw*0.85, ic.Z), 0.035, colAlu)
			pipe(rk, V(radX-0.06, s*rw*0.85, ic.Z), V(radX+0.05, s*rw*0.85, ic.Z), 0.035, colAlu)
		}
	}
	if !e.fan { // electric fans on the back of the core
		n := 1
		if rw > 0.45 {
			n = 2
		}
		fr := math.Min(0.16, (rz1-rz0)/2-0.02)
		for i := 0; i < n; i++ {
			y := 0.0
			if n == 2 {
				y = (float64(i)*2 - 1) * rw * 0.5
			}
			c := V(radX-0.05, y, rc.Z)
			rk.ring(c, V(1, 0, 0), fr, 0.01, colBlack)
			fanBlades(rk, c, fr*0.95)
		}
	} else { // upper hose from the radiator to the thermostat housing
		pipe(e.k, V(radX-0.03, -rw*0.5, rz1-0.04), e.at(V(e.l/2-0.02, 0, 0.72*h)), 0.022, colRubber)
	}

	// Inner wheel arches: the bay's side walls over the front wheels, with
	// the suspension tower on top.
	fa, ax := sh.Wheelbase/2, def.Front
	inner := ax.HalfTrack - ax.Width/2 - 0.05
	if ax.HalfTrack > 0 {
		wk := bb.kit(bb.stationAnchor(fa, false))
		x0, x1 := math.Max(fa-ax.Radius-0.12, fire), math.Min(fa+ax.Radius+0.12, radX-0.04)
		zTop := math.Min(bb.topAt(fa)-0.02, 2*ax.Radius+0.15)
		for _, s := range []float64{1, -1} {
			wk.box(V((x0+x1)/2, s*inner, (sh.FloorZ+zTop)/2), V((x1-x0)/2, 0.012, (zTop-sh.FloorZ)/2), QuatIdent, colCore, "")
			wk.box(V((x0+x1)/2, s*(inner+bb.hwAt(fa))/2, zTop), V((x1-x0)/2, (bb.hwAt(fa)-inner)/2, 0.012), QuatIdent, colCore, "")
			wk.cyl(V(fa, s*(inner+0.1), zTop+0.015), V(0, 0, 1), 0.07, 0.015, colSteel, "") // strut top
		}
	} else {
		inner = sh.HalfWidth
	}
	side := func(x, frac, half float64) float64 { return math.Min(bb.hwAt(x)*frac, inner-half-0.03) }

	// Air box on the intake side; battery across from it toward the front;
	// coolant tank and brake booster (driver's side) at the firewall.
	is := Sign(e.at(throttle).Y)
	if is == 0 {
		is = -ds
	}
	front := ex + e.l/2 + 0.1
	if style == "i4d" {
		front = fire + 0.15 // no room ahead of a transverse engine
	}
	bx := Clamp((front+radX)/2, fire+0.15, radX-0.17)
	byd := -is * side(bx, 0.5, 0.085)
	bk := bb.kit(bb.stationAnchor(bx, false))
	bz := zb + 0.33*h
	if style == "i4d" {
		byd = -ds * side(bx, 0.62, 0.085) // beside the pulley end
	}
	bb.group = "battery"
	bk.box(V(bx, byd, bz), V(0.12, 0.085, 0.09), QuatIdent, colBlack, "")
	bk.box(V(bx, byd, bz+0.092), V(0.1, 0.07, 0.004), QuatIdent, V3c(0.1, 0.1, 0.12), "")
	bk.cyl(V(bx+0.07, byd+0.04, bz+0.1), V(0, 0, 1), 0.012, 0.012, colRed, "")
	bk.cyl(V(bx-0.07, byd+0.04, bz+0.1), V(0, 0, 1), 0.012, 0.012, colBlack, "")

	bb.group = ""
	fk := bb.kit(bb.stationAnchor(fire, false))
	tx, ty := fire+0.12, -ds*side(fire+0.12, 0.55, 0.05)
	fk.box(V(tx, ty, zb+0.62*h), V(0.07, 0.05, 0.07), QuatIdent, colTank, "") // coolant tank
	fk.cyl(V(tx, ty, zb+0.62*h+0.08), V(0, 0, 1), 0.025, 0.012, colBlack, "")
	br := math.Min(0.1, 0.18*h)
	bc := V(fire+0.06, ds*side(fire, 0.45, br), zb+0.62*h)
	fk.cyl(bc, V(1, 0, 0), br, 0.05, colBlack, "") // brake booster
	pipe(fk, bc.Add(V(0.05, 0, 0)), bc.Add(V(0.18, 0, 0)), 0.025, colSteel)
	fk.box(bc.Add(V(0.13, 0, 0.05)), V(0.04, 0.035, 0.03), QuatIdent, colTank, "")

	if airbox {
		ax := Clamp(radX-0.22, fire+0.2, radX-0.15)
		ay := is * side(ax, 0.5, 0.1)
		az := zb + 0.66*h
		if style == "i4d" {
			ax, ay, az = e.o.X, ds*side(e.o.X, 0.6, 0.1), zb+0.8*h // above the gearbox
		}
		ak := bb.kit(bb.stationAnchor(ax, false))
		bb.group = "air_intake"
		ak.box(V(ax, ay, az), V(0.12, 0.1, 0.06), QuatIdent, colBlack, "")
		pipe(e.k, V(ax-0.1, ay-Sign(ay)*0.06, az), e.at(throttle), 0.04, colRubber)
		bb.group = ""
	}
}

// stationIndex returns the structural station nearest x.
func (bb *BodyBuild) stationIndex(x float64) int {
	best, bi := math.Inf(1), 1
	for i := 1; i < len(bb.sts)-1; i++ {
		if d := math.Abs(bb.sts[i].x - x); d < best {
			best, bi = d, i
		}
	}
	return bi
}

// engineColors gives the valve-cover paint and an accent per vehicle style.
func engineColors(interior string) (cover, accent [3]float32) {
	switch interior {
	case "vintage":
		return V3c(0.45, 0.05, 0.03), V3c(0.6, 0.6, 0.62)
	case "classic": // turquoise valve covers, as the factory painted them
		return V3c(0.2, 0.55, 0.55), V3c(0.8, 0.8, 0.78)
	case "work":
		return V3c(0.75, 0.22, 0.02), V3c(0.7, 0.7, 0.72)
	case "offroad":
		return V3c(0.1, 0.18, 0.32), V3c(0.5, 0.5, 0.52)
	case "sport":
		return colCarbon, V3c(0.75, 0.02, 0.02)
	case "commercial":
		return V3c(0.08, 0.08, 0.09), V3c(0.3, 0.3, 0.32)
	}
	return V3c(0.55, 0.56, 0.58), V3c(0.3, 0.3, 0.32)
}

// fanBlades adds five blades and a hub turning about X (tag "fan").
func fanBlades(k kit, c Vec3, r float64) {
	k.cyl(c, V(1, 0, 0), r*0.18, 0.025, colBlack, "").animate("fan", c, V(1, 0, 0))
	for i := 0; i < 5; i++ {
		a := float64(i) / 5 * 2 * math.Pi
		q := QuatFromAxisAngle(V(1, 0, 0), a).Mul(QuatFromAxisAngle(V(0, 1, 0), 0.35))
		bc := c.Add(V(0, math.Cos(a), math.Sin(a)).Scale(r * 0.58))
		k.box(bc, V(0.004, r*0.4, r*0.13), q, V3c(0.06, 0.06, 0.065), "").animate("fan", c, V(1, 0, 0))
	}
}

// frontEnd adds the timing cover, pulleys, belt, alternator and, for
// longitudinal engines, the belt-driven fan.
func (e *eng) frontEnd(width float64) {
	l, h := e.l, e.h
	fx := l / 2
	e.box(V(fx+0.02, 0, 0.5*h), V(0.02, width*0.85, 0.3*h), QuatIdent, colBlack)
	crank, pump := V(fx+0.055, 0, 0.22*h), V(fx+0.055, 0, 0.56*h)
	alt := V(fx-0.02, 0.22, 0.52*h)
	e.cyl(crank, V(1, 0, 0), 0.075, 0.015, colSteel)
	e.cyl(pump, V(1, 0, 0), 0.055, 0.012, colSteel)
	e.cyl(alt, V(1, 0, 0), 0.07, 0.06, colAlu)
	e.cyl(alt.Add(V(0.075, 0, 0)), V(1, 0, 0), 0.035, 0.012, colSteel)
	b := V(0.07, 0, 0)
	e.pipe(crank.Add(V(0.01, 0, 0)), pump.Add(V(0.01, 0, 0)), 0.01, colRubber)
	e.pipe(pump.Add(V(0.01, 0, 0)), alt.Add(b), 0.01, colRubber)
	e.pipe(alt.Add(b), crank.Add(V(0.01, 0, 0)), 0.01, colRubber)
	if e.fan {
		r := math.Min(0.19, 0.32*h)
		c := e.at(V(fx+0.12, 0, 0.56*h))
		fanBlades(e.k, c, r)
	}
}

// inline builds an inline engine with n cylinders.
func (e *eng) inline(n int, block, head, cover [3]float32, diesel bool) {
	l, h := e.l, e.h
	e.on(e.kp)
	e.box(V(0, 0, 0.09*h), V(l*0.42, 0.13, 0.09*h), QuatIdent, colBlack) // oil pan
	e.on(e.kb)
	e.box(V(0, 0, 0.4*h), V(l/2, 0.17, 0.22*h), QuatIdent, block) // block
	e.on(e.kh[0])
	e.box(V(0, 0, 0.7*h), V(l*0.48, 0.15, 0.08*h), QuatIdent, head)       // cylinder head
	e.box(V(-0.01, 0, 0.84*h), V(l*0.44, 0.12, 0.06*h), QuatIdent, cover) // valve cover
	e.cyl(V(l*0.22, 0.05, 0.92*h), V(0, 0, 1), 0.03, 0.02*h, colBlack)    // oil filler cap
	for i := 0; i < n; i++ {
		x := (-l/2 + l*(float64(i)+0.5)/float64(n)) * 0.88
		if diesel { // injectors and their steel lines
			e.cyl(V(x, -0.04, 0.92*h), V(0, 0, 1), 0.012, 0.03*h, colSteel)
			e.pipe(V(x, -0.04, 0.95*h), V(-l*0.45, -0.13, 0.95*h), 0.004, colSteel)
		} else { // ignition coils
			e.box(V(x, 0, 0.92*h), V(0.025, 0.03, 0.025*h), QuatIdent, colBlack)
		}
		e.on(e.ki)
		e.box(V(x, 0.2, 0.68*h), V(0.028, 0.06, 0.03), QuatIdent, colAlu) // intake runner
		e.on(e.kx[0])
		e.pipe(V(x, -0.15, 0.66*h), V(x*0.6, -0.25, 0.4*h), 0.024, colRust) // exhaust header
	}
	e.on(e.ki)
	e.box(V(0, 0.27, 0.68*h), V(l*0.4, 0.05, 0.07*h), QuatIdent, colAlu) // intake plenum
	e.on(e.kx[0])
	e.pipe(V(0, -0.25, 0.4*h), V(-l*0.5, -0.22, 0.08*h), 0.04, colRust) // collector
	e.on(e.kb)
	e.pipe(V(l*0.1, -0.19, 0.55*h), V(l*0.1, -0.2, 0.86*h), 0.006, colYellow)
	e.cyl(V(l*0.1, -0.2, 0.88*h), V(1, 0, 0), 0.015, 0.004, colYellow) // dipstick handle
	if diesel {                                                        // turbocharger on the exhaust side
		t := V(-l*0.15, -0.28, 0.5*h)
		e.on(e.kx[0])
		e.cyl(t, V(1, 0, 0), 0.07, 0.04, colHot)
		e.cyl(t.Add(V(0.08, 0, 0)), V(1, 0, 0), 0.06, 0.03, colAlu)
		e.on(e.kb)
		e.pipe(t.Add(V(0.1, 0, 0.05)), V(l*0.3, 0.27, 0.68*h), 0.035, colBlack)
	}
	e.on(e.ka)
	e.frontEnd(0.17)
}

// vee builds a V engine with n cylinders (n/2 per bank).
func (e *eng) vee(n int, block, cover, accent [3]float32, carb bool) {
	l, h := e.l, e.h
	e.on(e.kp)
	e.box(V(0, 0, 0.08*h), V(l*0.42, 0.15, 0.08*h), QuatIdent, colBlack) // oil pan
	e.on(e.kb)
	e.box(V(0, 0, 0.36*h), V(l/2, 0.2, 0.2*h), QuatIdent, block) // block
	per := n / 2
	for bank, s := range []float64{1, -1} {
		e.on(e.kh[bank])
		q := QuatFromAxisAngle(V(1, 0, 0), -s*0.65) // banks lean outward
		e.box(V(0, s*0.17, 0.62*h), V(l*0.47, 0.08, 0.07*h), q, block)
		e.box(V(-0.01, s*0.21, 0.72*h), V(l*0.44, 0.06, 0.05*h), q, cover)
		for i := 0; i < per; i++ {
			x := (-l/2 + l*(float64(i)+0.5)/float64(per)) * 0.85
			e.on(e.kx[bank])
			e.pipe(V(x, s*0.26, 0.5*h), V(x*0.6, s*0.33, 0.22*h), 0.022, colRust) // header
			e.on(e.kh[bank])
			if carb {
				e.box(V(x, s*0.28, 0.62*h), V(0.012, 0.02, 0.012), QuatIdent, colBlack) // plug boot
				e.pipe(V(x, s*0.28, 0.63*h), V(-l/2+0.04, s*0.03, 0.84*h), 0.005, accent)
			}
		}
		e.on(e.kx[bank])
		e.pipe(V(0, s*0.33, 0.22*h), V(-l*0.6, s*0.3, 0.06*h), 0.035, colRust) // collector
		if !carb {                                                             // twin turbos, one per bank, piped to the front intercooler
			t := V(-l*0.15, s*0.34, 0.36*h)
			e.cyl(t, V(1, 0, 0), 0.07, 0.04, colHot)
			e.cyl(t.Add(V(0.08, 0, 0)), V(1, 0, 0), 0.06, 0.03, colAlu)
			e.pipe(t.Add(V(0.1, 0, 0)), V(l/2+0.25, s*0.3, 0.3*h), 0.035, colAlu)
		}
	}
	e.on(e.ki)
	e.box(V(0, 0, 0.72*h), V(l*0.4, 0.12, 0.08*h), QuatIdent, colAlu) // intake manifold
	if carb {
		e.cyl(V(0, 0, 0.86*h), V(0, 0, 1), 0.2, 0.05*h, accent)            // round air cleaner
		e.cyl(V(0, 0, 0.92*h), V(0, 0, 1), 0.02, 0.02*h, colBlack)         // wing nut
		e.cyl(V(-l/2+0.04, 0, 0.8*h), V(0, 0, 1), 0.035, 0.06*h, colBlack) // distributor
	} else { // engine cover with the badge-coloured plenum
		e.box(V(0, 0, 0.85*h), V(l*0.45, 0.2, 0.045*h), QuatIdent, cover)
		for _, s := range []float64{1, -1} {
			e.box(V(0, s*0.12, 0.9*h), V(l*0.4, 0.025, 0.012), QuatIdent, accent)
		}
	}
	e.on(e.ka)
	e.frontEnd(0.2)
}
