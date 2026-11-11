package vehicle

import (
	"math"

	. "openroad/sim/mathx"
)

// Interiors. Each vehicle gets its own cockpit built from its body
// dimensions and Look.Interior style. Items are anchored to the cabin
// structure so an intruding crash moves the dashboard with the firewall.
// The steering wheel, gauge needles and pedals carry animation tags that
// renderers drive from telemetry.

// eyePoint is the driver's eye in rest coordinates (also the cockpit camera).
func eyePoint(sh BodyShape) Vec3 {
	// Wide truck cabs seat the driver further out.
	return V(sh.RoofFront-0.45, 0.36+math.Max(0, sh.HalfWidth-1), math.Min(sh.RoofZ-0.2, sh.BeltZ+0.36))
}

// baseStyle maps the truck cab styles onto the van's commercial layout
// (flat bus-style wheel, dash shifter, driver seat plus passenger bench).
func baseStyle(s string) string {
	switch s {
	case "cabover", "hauler", "tipper", "fire", "bus":
		return "commercial"
	case "tora_p": // the pickup's bench seat
		return "work"
	}
	return s
}

type cabinStyle struct {
	wheelR, wheelTube, wheelTilt float64 // tilt: angle of the wheel axis above horizontal
	spokes                       int
	wheelCol, dashCol, dashTop   [3]float32
	gauges                       int
	bench                        bool // one bench seat across the cab
	shifter                      string
	pedals                       int
}

func (bb *BodyBuild) interior(def *Def) {
	sh := bb.shape
	l := def.Look
	eye := eyePoint(sh)
	floor := cabFloor(sh) + 0.06
	belt := sh.BeltZ
	cs := map[string]cabinStyle{
		"vintage":    {0.2, 0.012, 0.42, 2, V3c(0.12, 0.07, 0.04), scaleCol(l.Cabin, 0.9), scaleCol(l.Cabin, 0.6), 2, false, "column", 2},
		"classic":    {0.215, 0.01, 0.48, 3, V3c(0.9, 0.87, 0.78), scaleCol(l.Cabin, 0.85), def.Color, 2, true, "column", 2}, // 1950s: thin ivory wheel, painted dash, bench
		"sport":      {0.17, 0.024, 0.2, 3, colBlack, V3c(0.03, 0.03, 0.035), V3c(0.06, 0.06, 0.065), 3, false, "console", 2},
		"work":       {0.21, 0.02, 0.5, 4, V3c(0.08, 0.08, 0.08), scaleCol(l.Cabin, 0.9), scaleCol(l.Cabin, 0.7), 4, true, "column", 2},
		"offroad":    {0.19, 0.022, 0.35, 3, V3c(0.05, 0.05, 0.05), scaleCol(l.Cabin, 0.85), V3c(0.08, 0.08, 0.08), 3, false, "console_transfer", 2},
		"commercial": {0.23, 0.02, 0.95, 2, V3c(0.06, 0.06, 0.06), V3c(0.12, 0.12, 0.13), V3c(0.07, 0.07, 0.075), 2, false, "dash", 3},
		"cabover":    {0.24, 0.022, 0.85, 2, V3c(0.05, 0.05, 0.05), V3c(0.2, 0.2, 0.21), V3c(0.1, 0.1, 0.11), 3, false, "dash", 2},
		"hauler":     {0.25, 0.024, 0.6, 4, V3c(0.12, 0.08, 0.05), scaleCol(l.Cabin, 0.9), scaleCol(l.Cabin, 0.6), 4, false, "dash", 2},
		"tipper":     {0.25, 0.024, 0.6, 3, V3c(0.05, 0.05, 0.05), V3c(0.16, 0.16, 0.17), V3c(0.09, 0.09, 0.1), 4, false, "dash", 2}, // work-truck cab: black wheel, grey plastics
		"fire":       {0.24, 0.022, 0.85, 2, V3c(0.05, 0.05, 0.05), V3c(0.1, 0.1, 0.11), V3c(0.06, 0.06, 0.065), 3, false, "dash", 2},
		"city":       {0.18, 0.02, 0.35, 3, colBlack, V3c(0.14, 0.14, 0.15), V3c(0.08, 0.08, 0.09), 2, false, "console", 3},
		"estate":     {0.19, 0.018, 0.4, 2, V3c(0.1, 0.08, 0.06), scaleCol(l.Cabin, 0.9), scaleCol(l.Cabin, 0.6), 3, false, "console", 2},
		"bus":        {0.26, 0.022, 1.1, 2, colBlack, V3c(0.15, 0.15, 0.16), V3c(0.08, 0.08, 0.085), 2, false, "dash", 2},
		"rusty":      {0.21, 0.02, 0.5, 4, V3c(0.12, 0.08, 0.05), V3c(0.36, 0.3, 0.22), V3c(0.42, 0.33, 0.2), 4, true, "column", 2},       // the Rust Bucket: faded tan vinyl, a bench
		"vireo":      {0.19, 0.022, 0.36, 3, V3c(0.1, 0.1, 0.11), V3c(0.22, 0.22, 0.24), V3c(0.13, 0.13, 0.14), 3, false, "console", 3},   // 2000s grey plastics
		"vireo_e":    {0.19, 0.022, 0.38, 3, V3c(0.18, 0.15, 0.11), V3c(0.42, 0.38, 0.31), V3c(0.24, 0.21, 0.17), 3, false, "console", 3}, // the estate's two-tone beige
		"vireo_s":    {0.18, 0.026, 0.3, 3, colBlack, V3c(0.05, 0.05, 0.055), V3c(0.35, 0.04, 0.04), 3, false, "console", 3},              // the V6: black leather, red inserts
		"vireo_h":    {0.18, 0.024, 0.32, 3, colBlack, V3c(0.1, 0.1, 0.11), V3c(0.06, 0.06, 0.065), 3, false, "console", 3},               // the hatchback's dark trim
		"tora_h":     {0.185, 0.02, 0.35, 3, colBlack, V3c(0.16, 0.16, 0.18), V3c(0.09, 0.09, 0.1), 3, false, "console", 3},
		"tora_w":     {0.19, 0.02, 0.38, 2, colBlack, V3c(0.2, 0.19, 0.18), V3c(0.11, 0.1, 0.1), 3, false, "console", 2},
		"tora_p":     {0.2, 0.02, 0.45, 2, V3c(0.08, 0.08, 0.08), V3c(0.22, 0.22, 0.23), V3c(0.12, 0.12, 0.13), 2, true, "console", 3},
		"tora_o":     {0.19, 0.022, 0.38, 3, colBlack, V3c(0.18, 0.17, 0.14), V3c(0.1, 0.1, 0.09), 4, false, "console_transfer", 3},
		"kx80":       {0.185, 0.02, 0.3, 3, V3c(0.05, 0.05, 0.055), V3c(0.11, 0.11, 0.13), V3c(0.07, 0.07, 0.08), 4, false, "console", 3},
		"kx00":       {0.18, 0.026, 0.22, 3, colBlack, V3c(0.04, 0.04, 0.045), V3c(0.07, 0.07, 0.075), 3, false, "console", 3},
		"aoba":       {0.19, 0.022, 0.36, 4, V3c(0.2, 0.2, 0.21), scaleCol(l.Cabin, 0.75), scaleCol(l.Cabin, 0.5), 4, false, "console", 2},
		"aoba_lux":   {0.19, 0.022, 0.36, 4, V3c(0.3, 0.17, 0.08), scaleCol(l.Cabin, 0.8), V3c(0.32, 0.18, 0.08), 4, false, "console", 2},
		"micro":      {0.19, 0.014, 0.8, 2, V3c(0.85, 0.82, 0.72), V3c(0.42, 0.72, 0.62), scaleCol(l.Cabin, 0.9), 2, true, "dash", 3},
	}[l.Interior]

	dashRear := eye.X + 0.5
	dashFront := sh.CabinFront - 0.02
	dashTop := belt + 0.04
	axis := V(-math.Cos(cs.wheelTilt), 0, math.Sin(cs.wheelTilt)) // steering axis, towards the driver
	wc := V(eye.X+0.42, eye.Y, eye.Z-0.3)
	if baseStyle(l.Interior) == "commercial" {
		wc = V(eye.X+0.38, eye.Y, eye.Z-0.38)
	}
	// The interior is physical (cabin.go): every piece below is anchored to
	// its own assembly, which is bolted to the cabin skeleton.
	cb := bb.cabinStructure(def, eye, floor, dashFront, dashRear, dashTop, wc, axis, cs)
	k := bb.kit(bb.anchor(cb.dash[0], cb.dash[1], cb.dash[4]))
	kw := bb.kit(bb.anchor(cb.column[1], cb.column[0], cb.dash[0]))
	seatKit := func(y float64, rear bool) kit {
		best, bi := math.Inf(1), 0
		for i, sa := range cb.seats {
			if d := math.Abs(sa.y - y); sa.rear == rear && d < best {
				best, bi = d, i
			}
		}
		a := cb.seats[bi].anchor()
		return bb.kit(bb.anchor(a[0], a[1], a[2]))
	}
	// Every section is a removable component (decor group, see remove.go).
	defer func() { bb.group = "" }()
	bb.group = "dashboard"
	// --- Dashboard: main body, top pad and lower knee panel.
	k.box(V((dashRear+dashFront)/2, 0, dashTop-0.16), V((dashFront-dashRear)/2, sh.HalfWidth-0.04, 0.16), QuatIdent, cs.dashCol, "")
	k.box(V((dashRear+dashFront)/2+0.03, 0, dashTop+0.01), V((dashFront-dashRear)/2, sh.HalfWidth-0.06, 0.025), QuatIdent, cs.dashTop, "")
	k.box(V(dashRear+0.05, 0, dashTop-0.42), V(0.06, sh.HalfWidth-0.12, 0.1), QuatIdent, scaleCol(cs.dashCol, 0.8), "")
	// Air vents and centre stack.
	for _, y := range []float64{-0.55, -0.15, 0.15, 0.55} {
		k.box(V(dashRear-0.005, y, dashTop-0.08), V(0.008, 0.06, 0.025), QuatIdent, colBlack, "")
	}
	k.box(V(dashRear-0.01, 0, dashTop-0.22), V(0.015, 0.14, 0.1), QuatIdent, scaleCol(cs.dashCol, 0.6), "")

	bb.group = "steering_wheel"
	// --- Steering column, wheel and hub (rotate with steering), on the
	// physical column.
	kd := k
	k = kw
	k.cyl(wc.Add(axis.Scale(-0.18)), axis, 0.03, 0.18, colBlack, "")
	rim := k.ring(wc, axis, cs.wheelR, cs.wheelTube, cs.wheelCol)
	rim.animate("steer", wc, axis)
	hub := k.cyl(wc, axis, 0.055, 0.03, scaleCol(cs.wheelCol, 1.3), "")
	hub.animate("steer", wc, axis)
	// Spokes in the wheel plane.
	q := quatYTo(axis)
	for i := 0; i < cs.spokes; i++ {
		var ang float64
		switch cs.spokes {
		case 2:
			ang = []float64{0, math.Pi}[i]
		case 3:
			ang = []float64{0, math.Pi, 1.5 * math.Pi}[i]
		default:
			ang = float64(i) * math.Pi / 2
		}
		dir := q.Rotate(V(math.Cos(ang), 0, math.Sin(ang)))
		sp := k.box(wc.Add(dir.Scale(cs.wheelR/2)), V(cs.wheelR/2, 0.012, 0.018), quatXTo(dir, axis), cs.wheelCol, "")
		sp.animate("steer", wc, axis)
	}
	if l.Interior == "sport" { // top-centre marker and paddle shifters
		m := k.box(wc.Add(q.Rotate(V(0, 0, cs.wheelR))), V(0.012, 0.03, 0.012), q, l.Accent, "")
		m.animate("steer", wc, axis)
		for _, s := range []float64{1, -1} {
			k.box(wc.Add(V(0.06, s*0.12, 0.02)), V(0.008, 0.04, 0.03), QuatIdent, V3c(0.3, 0.3, 0.32), "")
		}
	}

	k = kd
	bb.group = "dashboard"
	// --- Instrument cluster behind the wheel, with live needles.
	gc := V(eye.X+0.62, eye.Y, eye.Z-0.16)
	if baseStyle(l.Interior) == "commercial" {
		gc = V(eye.X+0.58, eye.Y, eye.Z-0.24)
	}
	k.box(gc.Add(V(0.05, 0, 0.0)), V(0.06, 0.2, 0.08), QuatIdent, scaleCol(cs.dashCol, 0.7), "")
	k.box(gc.Add(V(0.02, 0, 0.09)), V(0.1, 0.21, 0.012), QuatIdent, cs.dashTop, "") // hood over the gauges
	gn := V(-1, 0, 0.25).Norm()
	gauge := func(c Vec3, r float64, tag string) {
		k.cyl(c, gn, r, 0.006, V3c(0.02, 0.02, 0.025), "")
		k.ring(c.Add(gn.Scale(0.004)), gn, r, 0.004, l.Chrome)
		n := k.box(c.Add(gn.Scale(0.008)).Add(V(0, 0, r*0.4)), V(0.002, 0.003, r*0.4), QuatIdent, V3c(1.5, 0.3, 0.1), "emit")
		n.animate(tag, c, gn)
	}
	// Turn-signal tell-tales: green chevrons beside the gauges, lit by the
	// renderer while the indicator flashes (tags signal_l / signal_r).
	for _, side := range []float64{1, -1} {
		tip := gc.Add(V(-0.014, side*0.18, 0.035))
		tag := map[bool]string{true: "signal_l", false: "signal_r"}[side > 0]
		for _, up := range []float64{1, -1} {
			c := tip.Add(V(0, -side*0.0078, up*0.0078))
			q := QuatFromAxisAngle(V(1, 0, 0), -side*up*math.Pi/4)
			k.box(c, V(0.002, 0.011, 0.0025), q, V3c(0.2, 1.4, 0.3), "emit").animate(tag, c, V(1, 0, 0))
		}
	}
	switch cs.gauges {
	case 2:
		gauge(gc.Add(V(0, 0.08, 0)), 0.055, "needle_speed")
		gauge(gc.Add(V(0, -0.08, 0)), 0.055, "needle_rpm")
	case 3:
		gauge(gc.Add(V(0, 0.11, -0.01)), 0.045, "needle_speed")
		gauge(gc, 0.06, "needle_rpm")
		gauge(gc.Add(V(0, -0.11, -0.01)), 0.035, "needle_fuel")
	case 4:
		gauge(gc.Add(V(0, 0.09, 0.015)), 0.05, "needle_speed")
		gauge(gc.Add(V(0, -0.09, 0.015)), 0.05, "needle_rpm")
		gauge(gc.Add(V(0, 0.05, -0.05)), 0.025, "needle_fuel")
		gauge(gc.Add(V(0, -0.05, -0.05)), 0.025, "")
	}

	bb.group = "seats"
	// --- Seats.
	seat := func(y, halfW float64, col [3]float32, bolster bool) {
		seatA := seatKit(y, false)
		cushion := V(eye.X-0.05, y, floor+0.24)
		seatA.box(cushion, V(0.24, halfW, 0.06), QuatFromAxisAngle(V(0, 1, 0), -0.08), col, "")
		back := V(eye.X-0.33, y, floor+0.58)
		bq := QuatFromAxisAngle(V(0, 1, 0), -0.25)
		seatA.box(back, V(0.06, halfW, 0.3), bq, col, "")
		seatA.box(V(eye.X-0.43, y, floor+0.24), V(0.03, halfW*0.6, 0.12), QuatIdent, scaleCol(col, 0.6), "") // base
		if bolster {
			for _, s := range []float64{1, -1} {
				seatA.box(back.Add(V(0.04, s*halfW, 0)), V(0.06, 0.04, 0.26), bq, scaleCol(col, 0.7), "")
				seatA.box(cushion.Add(V(0, s*halfW, 0.03)), V(0.22, 0.04, 0.05), QuatIdent, scaleCol(col, 0.7), "")
			}
		}
	}
	headrest := func(y float64, col [3]float32) {
		seatKit(y, false).box(V(eye.X-0.42, y, floor+0.95), V(0.05, 0.12, 0.08), QuatIdent, col, "")
	}
	switch {
	case cs.bench: // work truck: one bench seat for the driver and passenger
		seat(0, sh.HalfWidth-0.1, l.Seat, false)
		headrest(0.36, l.Seat)
		headrest(-0.36, l.Seat)
		seatKit(0, false).box(V(eye.X-0.05, 0, floor+0.31), V(0.2, 0.12, 0.012), QuatIdent, scaleCol(l.Seat, 0.6), "") // fold-down armrest
	case baseStyle(l.Interior) == "commercial": // driver seat + double passenger bench
		py := -eye.Y + 0.03 // passenger bench centre
		seat(eye.Y, 0.24, l.Seat, false)
		headrest(eye.Y, l.Seat)
		seat(py, 0.31, l.Seat, false)
		headrest(py+0.13, l.Seat)
		headrest(py-0.15, l.Seat)
	default:
		bolster := l.Interior == "sport" || l.Interior == "offroad" || hasExtra(l, "bucket_seats")
		seat(0.36, 0.25, l.Seat, bolster)
		seat(-0.36, 0.25, l.Seat, bolster)
		if l.Interior == "vintage" {
			seatKit(0.36, false).box(V(eye.X-0.05, 0, floor+0.25), V(0.22, 0.12, 0.05), QuatIdent, l.Seat, "") // bench centre
		} else {
			headrest(0.36, l.Seat)
			headrest(-0.36, l.Seat)
		}
		if l.Interior == "sport" {
			for _, y := range []float64{0.36, -0.36} { // seat harness slots
				seatKit(y, false).box(V(eye.X-0.36, y, floor+0.85), V(0.02, 0.05, 0.03), QuatIdent, colBlack, "")
				seatKit(y, false).box(V(eye.X-0.25, y, floor+0.6), V(0.005, 0.03, 0.3), QuatFromAxisAngle(V(0, 1, 0), -0.25), l.Accent, "")
			}
		}
	}
	if sh.FourDoor { // rear bench
		rx := sh.DoorSplit - 0.45
		rk := seatKit(0, true)
		rk.box(V(rx, 0, floor+0.24), V(0.24, sh.HalfWidth-0.12, 0.07), QuatIdent, l.Seat, "")
		rk.box(V(rx-0.27, 0, floor+0.58), V(0.07, sh.HalfWidth-0.12, 0.3), QuatFromAxisAngle(V(0, 1, 0), -0.22), l.Seat, "")
	}

	// --- Floor, tunnel, pedals and shifter.
	bb.group = "trim"
	fk := bb.kit(bb.stationAnchor(eye.X+0.2, false))
	fk.box(V(eye.X+0.1, 0, floor-0.02), V(0.9, sh.HalfWidth-0.06, 0.012), QuatIdent, scaleCol(l.Cabin, 0.45), "")
	bb.group = "" // pedals stay: they are how the car is driven
	pedal := func(y float64, tag string, w float64) {
		p := V(eye.X+0.85, y, floor+0.14)
		d := fk.box(p, V(0.012, w, 0.05), QuatFromAxisAngle(V(0, 1, 0), -0.5), V3c(0.15, 0.15, 0.16), "")
		d.animate(tag, p, V(1, 0, -0.3).Norm())
		fk.box(p.Add(V(0.03, 0, 0.1)), V(0.008, 0.01, 0.08), QuatIdent, colBlack, "")
	}
	pedal(eye.Y-0.12, "pedal_throttle", 0.03)
	pedal(eye.Y+0.02, "pedal_brake", 0.05)
	if cs.pedals == 3 {
		pedal(eye.Y+0.16, "pedal_clutch", 0.04)
	}
	bb.group = "trim"
	tunnelX := eye.X + 0.15
	switch cs.shifter {
	case "column": // on the steering column
		kw.cyl(wc.Add(axis.Scale(-0.12)).Add(V(0, -0.1, 0.04)), V(0.2, -1, 0.3), 0.008, 0.11, l.Chrome, "")
		kw.sphere(wc.Add(axis.Scale(-0.1)).Add(V(0.02, -0.2, 0.07)), 0.018, colBlack, "")
	case "console", "console_transfer":
		fk := fk
		if len(cb.console) == 4 { // on the physical console
			fk = bb.kit(bb.anchor(cb.console[0], cb.console[1], cb.console[2]))
		}
		fk.box(V(tunnelX, 0, floor+0.14), V(0.42, 0.11, 0.14), QuatIdent, scaleCol(cs.dashCol, 1.2), "")
		fk.cyl(V(tunnelX+0.15, 0, floor+0.36), V(0, 0, 1), 0.01, 0.08, l.Chrome, "")
		fk.sphere(V(tunnelX+0.15, 0, floor+0.45), 0.03, colBlack, "")
		if cs.shifter == "console_transfer" {
			fk.cyl(V(tunnelX+0.02, 0.05, floor+0.34), V(0, 0, 1), 0.008, 0.07, colBlack, "")
			fk.sphere(V(tunnelX+0.02, 0.05, floor+0.42), 0.022, l.Accent, "")
		}
		if l.Interior == "sport" {
			fk.box(V(tunnelX+0.32, 0, floor+0.3), V(0.02, 0.03, 0.02), QuatIdent, colRed, "emit") // start button
		}
	case "dash":
		k.box(V(dashRear-0.03, -0.05, dashTop-0.25), V(0.04, 0.06, 0.05), QuatIdent, colBlack, "")
		k.cyl(V(dashRear-0.08, -0.05, dashTop-0.22), V(-1, 0, 0.6), 0.008, 0.06, colBlack, "")
		k.sphere(V(dashRear-0.13, -0.05, dashTop-0.19), 0.025, colBlack, "")
	}

	bb.group = "headliner"
	// --- Headliner, rear-view mirror, sun visors.
	rk := bb.kit(bb.stationAnchor((sh.RoofFront+sh.RoofRear)/2, true))
	rlen := (sh.RoofFront - sh.RoofRear) / 2
	rk.box(V((sh.RoofFront+sh.RoofRear)/2, 0, sh.RoofZ-0.025), V(rlen*0.95, sh.HalfWidth-sh.RoofInset-0.04, 0.012), QuatIdent, scaleCol(l.Cabin, 1.3), "")
	fr := bb.kit(bb.stationAnchor(sh.RoofFront, true))
	fr.box(V(sh.RoofFront-0.06, 0, sh.RoofZ-0.09), V(0.012, 0.12, 0.035), QuatIdent, colBlack, "")
	fr.box(V(sh.RoofFront-0.055, 0, sh.RoofZ-0.09), V(0.003, 0.11, 0.03), QuatIdent, colGlass, "")
	// Dome light (interior lighting channel: lit by renderers when on).
	rk.box(V(sh.RoofFront-0.35, 0, sh.RoofZ-0.035), V(0.05, 0.08, 0.01), QuatIdent, V3c(0.75, 0.74, 0.7), "").animate("lamp_dome", V(sh.RoofFront-0.35, 0, sh.RoofZ), V(0, 0, 1))
	for _, y := range []float64{eye.Y, -eye.Y} {
		fr.box(V(sh.RoofFront-0.12, y, sh.RoofZ-0.05), V(0.1, 0.17, 0.01), QuatIdent, scaleCol(l.Cabin, 1.1), "")
	}

	bb.group = "trim"
	// --- Style-specific details.
	switch baseStyle(l.Interior) {
	case "vintage": // wood dash strip, chrome radio, ashtray
		k.box(V(dashRear-0.008, 0, dashTop-0.12), V(0.006, sh.HalfWidth-0.08, 0.02), QuatIdent, l.Accent, "")
		k.box(V(dashRear-0.012, 0, dashTop-0.2), V(0.01, 0.09, 0.025), QuatIdent, l.Chrome, "")
		for _, y := range []float64{-0.07, 0.07} {
			k.cyl(V(dashRear-0.03, y, dashTop-0.2), V(1, 0, 0), 0.012, 0.015, l.Chrome, "")
		}
	case "sport": // carbon trim and red stitching line on the dash
		k.box(V(dashRear-0.006, 0, dashTop-0.04), V(0.004, sh.HalfWidth-0.1, 0.004), QuatIdent, l.Accent, "")
		k.box(V(dashRear-0.008, -0.3, dashTop-0.15), V(0.006, 0.3, 0.04), QuatIdent, V3c(0.08, 0.08, 0.09), "")
	case "work": // overhead console, clipboard, rubber mats
		rk.box(V(sh.RoofFront-0.25, 0, sh.RoofZ-0.07), V(0.15, 0.18, 0.04), QuatIdent, scaleCol(l.Cabin, 0.8), "")
		k.box(V((dashRear+dashFront)/2, -0.45, dashTop+0.04), V(0.12, 0.09, 0.006), QuatFromAxisAngle(V(0, 1, 0), 0.2), V3c(0.7, 0.65, 0.5), "")
	case "offroad": // grab handle, inclinometer, compass
		k.cyl(V(dashRear-0.03, -0.45, dashTop+0.02), V(0, 1, 0), 0.014, 0.18, colBlack, "")
		k.cyl(V(dashRear-0.01, 0, dashTop+0.06), V(-1, 0, 0.3), 0.04, 0.02, colBlack, "")
		k.cyl(V(dashRear-0.03, 0, dashTop+0.06), V(-1, 0, 0.3), 0.035, 0.003, V3c(0.8, 0.8, 0.7), "")
	case "kx80": // 1990: boxy binnacle, cassette deck, pod switches
		k.box(V(dashRear+0.12, eye.Y, dashTop+0.06), V(0.14, 0.25, 0.06), QuatIdent, scaleCol(cs.dashCol, 0.8), "")
		for _, s := range []float64{1, -1} { // satellite switch pods beside the binnacle
			k.box(V(dashRear+0.02, eye.Y+s*0.3, dashTop+0.0), V(0.05, 0.05, 0.05), QuatIdent, scaleCol(cs.dashCol, 0.7), "")
			for i := 0; i < 3; i++ {
				k.box(V(dashRear-0.03, eye.Y+s*0.3, dashTop-0.03+float64(i)*0.025), V(0.006, 0.03, 0.008), QuatIdent, V3c(0.25, 0.25, 0.27), "")
			}
		}
		k.box(V(dashRear-0.01, 0, dashTop-0.2), V(0.01, 0.09, 0.025), QuatIdent, colBlack, "") // cassette deck
		k.box(V(dashRear-0.015, 0, dashTop-0.2), V(0.004, 0.05, 0.006), QuatIdent, V3c(0.2, 1.0, 0.3), "emit")
	case "kx00": // 2005: centre screen, aluminium trim, start button
		k.box(V(dashRear-0.01, 0, dashTop-0.1), V(0.01, 0.12, 0.07), QuatIdent, colBlack, "")
		k.box(V(dashRear-0.016, 0, dashTop-0.1), V(0.003, 0.11, 0.06), QuatIdent, V3c(0.15, 0.35, 0.9), "emit")
		k.box(V(dashRear-0.006, 0, dashTop-0.02), V(0.004, sh.HalfWidth-0.12, 0.006), QuatIdent, V3c(0.6, 0.6, 0.62), "")
		k.box(V(dashRear-0.01, -0.2, dashTop-0.24), V(0.01, 0.02, 0.02), QuatIdent, colRed, "")
	case "micro": // body-colour painted dash, one centre speedo pod, a hanging feather charm
		k.cyl(V(dashRear-0.02, 0, dashTop+0.05), V(-1, 0, 0.25), 0.07, 0.06, scaleCol(l.Cabin, 0.5), "")
		k.cyl(V(dashRear-0.055, 0, dashTop+0.06), V(-1, 0, 0.25), 0.058, 0.003, V3c(0.95, 0.92, 0.8), "")
		k.box(V(dashRear-0.06, 0, dashTop+0.06), V(0.002, 0.004, 0.05), QuatFromAxisAngle(V(1, 0, 0), 0.7), colRed, "")
		fr.cyl(V(sh.RoofFront-0.07, 0, sh.RoofZ-0.2), V(0, 0, 1), 0.002, 0.1, colBlack, "")
		fr.box(V(sh.RoofFront-0.07, 0, sh.RoofZ-0.33), V(0.005, 0.025, 0.05), QuatFromAxisAngle(V(1, 0, 0), 0.25), V3c(0.95, 0.95, 0.98), "")
	case "commercial": // cargo bulkhead behind the seats and a few parcels
		if sh.CabFloorZ > 0 { // truck cab: its back wall is the body; a box body gets a bulkhead
			if sh.CargoFront != 0 && !sh.FourDoor {
				bk := bb.kit(bb.stationAnchor(sh.CargoFront, true))
				bk.box(V(sh.CargoFront+0.03, 0, (floor+sh.RoofZ)/2), V(0.02, sh.HalfWidth-0.06, (sh.RoofZ-floor)/2-0.03), QuatIdent, scaleCol(l.Cabin, 0.8), "")
			}
			k.box(V((dashRear+dashFront)/2, 0.05, dashTop+0.04), V(0.1, 0.1, 0.006), QuatIdent, V3c(0.8, 0.8, 0.75), "")
			break
		}
		bx := eye.X - 0.6
		bk := bb.kit(bb.stationAnchor(bx, true))
		bk.box(V(bx, 0, (floor+sh.RoofZ)/2), V(0.02, sh.HalfWidth-0.08, (sh.RoofZ-floor)/2-0.05), QuatIdent, V3c(0.3, 0.3, 0.32), "")
		ck := bb.kit(bb.stationAnchor(bx-1.2, false))
		for i, p := range []Vec3{V(bx-0.6, 0.4, floor+0.2), V(bx-1.1, -0.35, floor+0.25), V(bx-1.1, 0.35, floor+0.17), V(bx-1.6, 0, floor+0.2)} {
			ck.box(p, V(0.22, 0.2, 0.18+0.04*float64(i%2)), QuatFromYaw(float64(i)*0.3), V3c(0.55, 0.4, 0.22), "")
		}
		k.box(V((dashRear+dashFront)/2, 0.05, dashTop+0.04), V(0.1, 0.1, 0.006), QuatIdent, V3c(0.8, 0.8, 0.75), "")
	}
}

// quatXTo returns a rotation whose local X is dir and local Y is up.
func quatXTo(dir, up Vec3) Quat {
	x := dir.Norm()
	y := up.Sub(x.Scale(up.Dot(x))).Norm()
	z := x.Cross(y)
	m := Mat3{{x.X, y.X, z.X}, {x.Y, y.Y, z.Y}, {x.Z, y.Z, z.Z}}
	return quatFromMat(m)
}

func quatFromMat(m Mat3) Quat {
	tr := m[0][0] + m[1][1] + m[2][2]
	var q Quat
	switch {
	case tr > 0:
		s := math.Sqrt(tr+1) * 2
		q = Quat{0.25 * s, (m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s}
	case m[0][0] > m[1][1] && m[0][0] > m[2][2]:
		s := math.Sqrt(1+m[0][0]-m[1][1]-m[2][2]) * 2
		q = Quat{(m[2][1] - m[1][2]) / s, 0.25 * s, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s}
	case m[1][1] > m[2][2]:
		s := math.Sqrt(1+m[1][1]-m[0][0]-m[2][2]) * 2
		q = Quat{(m[0][2] - m[2][0]) / s, (m[0][1] + m[1][0]) / s, 0.25 * s, (m[1][2] + m[2][1]) / s}
	default:
		s := math.Sqrt(1+m[2][2]-m[0][0]-m[1][1]) * 2
		q = Quat{(m[1][0] - m[0][1]) / s, (m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, 0.25 * s}
	}
	return q.Normalize()
}
