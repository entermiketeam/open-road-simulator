package env

import (
	"math"

	. "openroad/sim/mathx"
)

// Motorsport and traffic maps: drag strip, drift park, rally stages, a
// racing circuit, a highway, a big city and off-road badlands. All are
// built by the same map builder (terrain, roads, props) and get a road
// network for traffic like every other map.

// spline returns a Catmull-Rom curve through ctrl, about step metres
// between points (closed: the curve returns to its start).
func spline(ctrl []Vec3, closed bool, step float64) []Vec3 {
	n := len(ctrl)
	at := func(i int) Vec3 {
		if closed {
			return ctrl[((i%n)+n)%n]
		}
		return ctrl[max(0, min(i, n-1))]
	}
	segs := n - 1
	if closed {
		segs = n
	}
	var out []Vec3
	for i := 0; i < segs; i++ {
		p0, p1, p2, p3 := at(i-1), at(i), at(i+1), at(i+2)
		k := max(2, int(p1.Dist(p2)/step))
		for j := 0; j < k; j++ {
			t := float64(j) / float64(k)
			t2, t3 := t*t, t*t*t
			c := func(a, b, c, d float64) float64 {
				return 0.5 * (2*b + (-a+c)*t + (2*a-5*b+4*c-d)*t2 + (-a+3*b-3*c+d)*t3)
			}
			out = append(out, V(c(p0.X, p1.X, p2.X, p3.X), c(p0.Y, p1.Y, p2.Y, p3.Y), 0))
		}
	}
	if closed {
		out = append(out, out[0])
	} else {
		out = append(out, ctrl[n-1])
	}
	return out
}

// mark adds a painted line on the ground (z filled at finish).
func (m *mapBuilder) mark(a, b Vec3, w float64, col uint8) {
	m.marks = append(m.marks, Marking{A: a, B: b, Width: w, Color: col})
}

// crossLine paints a line across a road at fraction t of its control
// polyline (start/finish lines), w wide along the road.
func (m *mapBuilder) crossLine(x, y, yaw, halfWidth, w float64, col uint8) {
	d := V(-math.Sin(yaw), math.Cos(yaw), 0)
	c := V(x, y, 0)
	m.mark(c.Add(d.Scale(halfWidth)), c.Sub(d.Scale(halfWidth)), w, col)
}

// ---------------------------------------------------------------- drag --

// DragStrip is a dead-flat drag strip: two lanes, a staging area,
// Christmas tree, timing boards at 60 ft, 330 ft, 1/8 mile and the finish
// at 1/4 mile, a long shutdown area and a return road.
func DragStrip() *Environment {
	m := newBuilder("drag_strip", "Drag strip: quarter-mile and half-mile lanes, Christmas tree, timing boards, 1 km shutdown and a return road.", 2600, 4021)
	m.base = func(x, y float64) float64 { return 1.2 * FBM(x/500, y/500, 3, 81) }
	m.ground = func(x, y, h, slope float64) SurfaceType { return Grass }
	start := -900.0
	m.addPad(-30, 0, 1110, 30, 40, Concrete)
	m.addPad(start-80, 75, 90, 40, 30, Asphalt) // pits and staging
	m.addRoadK(KindStrip, 0, 20, Asphalt, V(-1120, 0, 0), V(1120, 0, 0))
	m.addRoadK(KindRural, 0, 8, Asphalt, V(1120, 0, 0), V(1175, -45, 0), V(1120, -110, 0), V(-1120, -110, 0),
		V(-1175, -45, 0), V(-1120, 0, 0)) // return road
	m.addRoadK(KindStreet, 0, 8, Asphalt, V(start-80, 0, 0), V(start-80, 55, 0)) // pits to the strip
	m.build()
	g := func(x, y float64) float64 { return m.hf.Height(x, y) }
	// Lane divider, start, finish and distance marks.
	m.mark(V(start-60, 0, 0), V(1100, 0, 0), 0.3, 0)
	m.crossLine(start, 0, 0, 9.5, 0.6, 0)                          // start line
	m.crossLine(start+402.3, 0, 0, 9.5, 1.2, 2)                    // 1/4 mile finish
	m.crossLine(start+804.7, 0, 0, 9.5, 0.8, 1)                    // 1/2 mile
	for _, ft := range []float64{60, 330, 660, 1000, 1320, 2640} { // timing boards
		x := start + ft*0.3048
		m.e.AddBox(V(x, 12, g(x, 12)+1.6), V(0.15, 1.6, 0.9), QuatIdent, Concrete, KindWall)
		m.pole(x, -12, 4)
	}
	// Christmas tree on the centre line, a little ahead of the start.
	m.e.AddBox(V(start+6, 0, g(start+6, 0)+1.6), V(0.25, 0.35, 1.6), QuatIdent, Concrete, KindBarrier)
	// Guard walls along the strip, grandstands on the north side.
	for x := start - 60; x < 1100; x += 20 {
		for _, y := range []float64{-11.5, 11.5} {
			m.e.AddBox(V(x+10, y, g(x+10, y)+0.4), V(10, 0.25, 0.4), QuatIdent, Concrete, KindBarrier)
		}
	}
	for k := 0; k < 6; k++ {
		x := start - 40 + float64(k)*80
		m.building(x, 40, 30, 8, 5, 0, KindBuilding)
	}
	m.building(start+402, 26, 6, 4, 9, 0, KindBuilding) // timing tower
	m.places["drag_start"] = []Vec3{V(start-3, -4.5, 0), V(start-3, 4.5, 0)}
	m.places["drag_finish"] = []Vec3{V(start+402.3, 0, 0)}
	m.trees(400, func(x, y float64) float64 { return 0.3 * Smoothstep(150, 300, math.Abs(y)) })
	return m.finish(Spawn{"start_line", V(start-4, -4.5, 0), 0}, Spawn{"pits", V(start-80, 70, 0), -math.Pi / 2},
		Spawn{"return_road", V(0, -112, 0), math.Pi})
}

// --------------------------------------------------------------- drift --

// DriftPark is a big drift practice venue: an open skid pad with clipping
// points, a twisty 2 km loop with every kind of corner and tyre walls, and
// a figure-eight.
func DriftPark() *Environment {
	m := newBuilder("drift_park", "Drift park: huge skid pad, a twisty 2 km drift loop with tyre walls, a figure-eight and clipping points.", 1000, 5150)
	m.base = func(x, y float64) float64 { return 5*FBM(x/250, y/250, 4, 51) + 10*Smoothstep(200, 450, y) }
	m.ground = func(x, y, h, slope float64) SurfaceType { return Grass }
	m.maxGrade = 0.08
	m.addPad(-150, -200, 150, 110, 30, Asphalt) // skid pad
	loop := spline([]Vec3{V(-380, -40, 0), V(-120, -40, 0), V(-40, 40, 0), V(-120, 120, 0), V(-60, 200, 0), V(120, 180, 0),
		V(180, 300, 0), V(330, 320, 0), V(380, 180, 0), V(250, 120, 0), V(330, 20, 0), V(380, -140, 0), V(260, -300, 0),
		V(120, -220, 0), V(60, -360, 0), V(-60, -380, 0), V(-20, -300, 0), V(-60, -220, 0), V(-300, -340, 0), V(-420, -220, 0)}, true, 8)
	m.addRoadK(KindCircuit, 70/3.6, 14, Asphalt, loop...)
	var eight []Vec3
	for i := 0; i <= 64; i++ { // figure-eight (lemniscate)
		a := float64(i) / 64 * 2 * math.Pi
		den := 1 + math.Sin(a)*math.Sin(a)
		eight = append(eight, V(160+130*math.Cos(a)/den, -40+130*math.Sin(a)*math.Cos(a)/den, 0))
	}
	m.addRoadK(KindCircuit, 50/3.6, 12, Asphalt, eight...)
	m.addRoadK(KindStreet, 0, 9, Asphalt, V(-150, -90, 0), V(-150, -40, 0)) // pad to the loop
	m.build()
	// Clipping points (yellow boxes) and cones on the pad.
	for _, c := range [][2]float64{{-220, -200}, {-80, -200}, {-150, -260}, {-150, -140}} {
		m.mark(V(c[0]-2, c[1], 0), V(c[0]+2, c[1], 0), 4, 1)
		for k := 0; k < 8; k++ {
			a := float64(k) / 8 * 2 * math.Pi
			x, y := c[0]+6*math.Cos(a), c[1]+6*math.Sin(a)
			m.e.AddBox(V(x, y, m.hf.Height(x, y)+0.18), V(0.15, 0.15, 0.18), QuatIdent, Concrete, KindBump)
		}
	}
	// Tyre walls on the outside of the loop's corners.
	r := &m.roads[0]
	for i := 2; i+2 < len(r.pts); i += 3 {
		a, b, c := r.pts[i-2], r.pts[i], r.pts[i+2]
		d1, d2 := V(b.X-a.X, b.Y-a.Y, 0).Norm(), V(c.X-b.X, c.Y-b.Y, 0).Norm()
		turn := d1.X*d2.Y - d1.Y*d2.X
		if math.Abs(turn) < 0.06 {
			continue
		}
		out := V(d1.Y, -d1.X, 0).Scale(Sign(turn))
		p := V(b.X, b.Y, 0).Add(out.Scale(r.width/2 + 4))
		m.e.AddBox(V(p.X, p.Y, m.hf.Height(p.X, p.Y)+0.4), V(3, 0.5, 0.4), QuatFromYaw(math.Atan2(d1.Y, d1.X)), Concrete, KindBarrier)
	}
	m.building(-150, -330, 40, 10, 6, 0, KindBuilding) // garages
	m.trees(1200, func(x, y float64) float64 { return 0.25 })
	return m.finish(Spawn{"skid_pad", V(-150, -200, 0), 0}, m.spawnOnRoad("drift_loop", 0, 0.02), Spawn{"figure_eight", V(160, -40, 0), 0.8})
}

// --------------------------------------------------------------- rally --

// wiggle offsets a polyline sideways with two sine waves (winding roads).
func wiggle(pts []Vec3, amp, wave float64, phase float64) []Vec3 {
	out := make([]Vec3, len(pts))
	acc := 0.0
	for i := range pts {
		if i > 0 {
			acc += pts[i].Dist(pts[i-1])
		}
		j := min(i+1, len(pts)-1)
		k := max(i-1, 0)
		d := pts[j].Sub(pts[k])
		side := V(-d.Y, d.X, 0).Norm()
		o := amp * (math.Sin(acc/wave+phase) + 0.45*math.Sin(acc/(wave*0.37)+phase*2))
		if i == 0 || i == len(pts)-1 {
			o = 0
		}
		out[i] = pts[i].Add(side.Scale(o))
	}
	return out
}

// RallyStages is hilly rally country: four linked stages on gravel,
// tarmac, forest dirt and a muddy valley, with a service park.
func RallyStages() *Environment {
	m := newBuilder("rally_stages", "Rally stages: long gravel, tarmac and forest-dirt stages with hairpins, crests and a muddy valley, plus a service park.", 2000, 6123)
	m.maxGrade = 0.14
	m.base = func(x, y float64) float64 {
		h := 45 * FBM(x/320, y/320, 5, 61)
		h += 110 * math.Exp(-((x-350)*(x-350)+(y-300)*(y-300))/(2*280*280)) // the tarmac hill
		return h
	}
	m.ground = func(x, y, h, slope float64) SurfaceType {
		switch {
		case slope > 0.5:
			return Gravel
		case x < -300 && y < -200:
			return Mud
		case FBM(x/40, y/40, 2, 63) > 0.3:
			return Dirt
		}
		return Grass
	}
	service := V(-650, -650, 0)
	m.addPad(service.X, service.Y, 70, 45, 30, Gravel)
	sample := func(ctrl ...Vec3) []Vec3 { return spline(ctrl, false, 10) }
	// SS1 gravel: service park north-east through the woods.
	ss1 := wiggle(sample(V(-600, -620, 0), V(-500, -300, 0), V(-650, 0, 0), V(-450, 300, 0), V(-150, 500, 0), V(100, 650, 0)), 18, 45, 0)
	// SS2 tarmac: over the hill with hairpins.
	var ss2 []Vec3
	for i := 0; i <= 10; i++ { // switchbacks up the slope
		t := float64(i) / 10
		ss2 = append(ss2, V(100+500*t, 650-60*t+(2*float64(i%2)-1)*110*(1-math.Abs(2*t-1)), 0))
	}
	ss2 = append(ss2, V(750, 450, 0), V(800, 200, 0))
	ss2 = spline(ss2, false, 10)
	// SS3 forest dirt: tight and narrow back west.
	ss3 := wiggle(sample(V(800, 200, 0), V(700, -100, 0), V(400, -250, 0), V(150, -150, 0), V(-100, -350, 0)), 25, 30, 1)
	// SS4 mud valley back to service.
	ss4 := wiggle(sample(V(-100, -350, 0), V(-350, -500, 0), V(-500, -700, 0), V(-620, -680, 0)), 12, 40, 2)
	m.addRoadK(KindGravel, 70/3.6, 6.5, Gravel, ss1...)
	m.addRoadK(KindMountain, 70/3.6, 7, Asphalt, ss2...)
	m.addRoadK(KindTrack, 50/3.6, 5, Dirt, ss3...)
	m.addRoadK(KindTrack, 45/3.6, 5.5, Mud, ss4...)
	m.addRoadK(KindRural, 0, 7, Asphalt, V(-640, -620, 0), V(-300, -560, 0), V(150, -150, 0)) // liaison road
	m.build()
	for i := range m.roads[:4] { // start and finish boards of each stage
		r := &m.roads[i]
		for _, k := range []int{2, len(r.pts) - 3} {
			a, b := r.pts[k], r.pts[k+1]
			yaw := math.Atan2(b.Y-a.Y, b.X-a.X)
			m.crossLine(a.X, a.Y, yaw, r.width/2-0.2, 0.6, uint8(map[bool]int{true: 0, false: 2}[k == 2]))
			side := V(-math.Sin(yaw), math.Cos(yaw), 0).Scale(r.width/2 + 2)
			p := V(a.X, a.Y, 0).Add(side)
			m.e.AddBox(V(p.X, p.Y, m.hf.Height(p.X, p.Y)+2), V(0.15, 1.2, 0.8), QuatFromYaw(yaw), Concrete, KindWall)
		}
	}
	for k := 0; k < 5; k++ { // service tents
		m.building(service.X-50+float64(k)*25, service.Y+30, 8, 6, 3.5, 0, KindBuilding)
	}
	m.rocks(220, 0, 0, 900, 1.1)
	m.trees(9000, func(x, y float64) float64 {
		return 0.75 * (1 - Smoothstep(80, 150, m.hf.Height(x, y))) * Smoothstep(-0.2, 0.3, FBM(x/200, y/200, 3, 64))
	})
	return m.finish(Spawn{"service_park", service.Add(V(0, 10, 0)), 0.5},
		m.spawnOnRoad("ss1_gravel", 0, 0.02), m.spawnOnRoad("ss2_tarmac", 1, 0.02),
		m.spawnOnRoad("ss3_forest", 2, 0.02), m.spawnOnRoad("ss4_mud", 3, 0.02))
}

// ------------------------------------------------------------- circuit --

// Circuit is a 4 km road-racing circuit: long straights, a hairpin, fast
// sweepers, esses and a chicane; pit lane with garages, pit wall,
// starting grid, kerbs and grandstands.
func Circuit() *Environment {
	m := newBuilder("circuit", "Racing circuit: 4 km lap with long straights, hairpin, sweepers, esses and a chicane; pit lane, garages, starting grid, kerbs.", 1500, 7007)
	m.base = func(x, y float64) float64 { return 6*FBM(x/350, y/350, 4, 71) + 14*Smoothstep(200, 600, y) }
	m.ground = func(x, y, h, slope float64) SurfaceType { return Grass }
	m.maxGrade = 0.06
	ctrl := []Vec3{
		V(-450, -400, 0), V(0, -400, 0), V(350, -400, 0), // main straight
		V(480, -360, 0), V(520, -250, 0), // turn 1
		V(430, -150, 0), V(470, -40, 0), V(400, 60, 0), // esses
		V(440, 220, 0), V(560, 330, 0), V(500, 450, 0), V(380, 430, 0), // hairpin
		V(200, 300, 0), V(-100, 330, 0), // back straight
		V(-170, 380, 0), V(-230, 330, 0), V(-190, 280, 0), // chicane
		V(-350, 180, 0), V(-520, 120, 0), V(-600, -50, 0), // fast sweeper
		V(-560, -250, 0), V(-520, -370, 0),
	}
	track := spline(ctrl, true, 8)
	m.addRoadK(KindCircuit, 0, 14, Asphalt, track...)
	// Pit lane inside the main straight.
	m.addRoadK(KindPit, 0, 9, Asphalt, V(-500, -395, 0), V(-430, -360, 0), V(250, -360, 0), V(330, -395, 0))
	m.addPad(-90, -330, 360, 30, 20, Concrete) // paddock
	m.build()
	g := func(x, y float64) float64 { return m.hf.Height(x, y) }
	// Start/finish line, grid boxes (two columns, staggered).
	m.crossLine(150, -400, 0, 6.8, 1.0, 0)
	for k := 0; k < 12; k++ {
		x := 140 - float64(k)*8
		y := -400 + 3.2*float64(1-2*(k%2))
		m.mark(V(x-0.1, y-1.4, 0), V(x-0.1, y+1.4, 0), 0.25, 0)
		m.mark(V(x-3, y+1.4, 0), V(x, y+1.4, 0), 0.15, 0)
		m.mark(V(x-3, y-1.4, 0), V(x, y-1.4, 0), 0.15, 0)
	}
	// Kerbs: red and white stripes on both edges where the track bends.
	r := &m.roads[0]
	for i := 1; i+1 < len(r.pts); i++ {
		a, b, c := r.pts[i-1], r.pts[i], r.pts[i+1]
		d1, d2 := V(b.X-a.X, b.Y-a.Y, 0).Norm(), V(c.X-b.X, c.Y-b.Y, 0).Norm()
		if math.Abs(d1.X*d2.Y-d1.Y*d2.X) < 0.025 {
			continue
		}
		side := V(-d1.Y, d1.X, 0)
		for _, s := range []float64{1, -1} {
			o := side.Scale(s * (r.width/2 - 0.5))
			m.mark(V(a.X, a.Y, 0).Add(o), V(b.X, b.Y, 0).Add(o), 1.0, uint8(2*(i%2)))
		}
	}
	// Pit wall, garages, grandstands, tyre barriers at the hairpin.
	for x := -420.0; x < 240; x += 20 {
		m.e.AddBox(V(x+10, -380, g(x+10, -380)+0.6), V(10, 0.3, 0.6), QuatIdent, Concrete, KindWall)
	}
	for k := 0; k < 16; k++ {
		x := -400 + float64(k)*40
		m.building(x, -335, 18, 9, 6, 0, KindBuilding)
	}
	for k := 0; k < 5; k++ {
		x := -350 + float64(k)*130
		m.building(x, -440, 50, 9, 9, 0, KindBuilding) // grandstands
	}
	for k := 0; k < 12; k++ {
		a := float64(k) / 12 * math.Pi
		x, y := 470+110*math.Cos(a+0.4), 400+60*math.Sin(a+0.4)
		if m.onRoad(x, y, 1.5) {
			continue // the arc crosses the track itself: barriers stay in the run-off
		}
		m.e.AddBox(V(x, y, g(x, y)+0.4), V(3, 0.5, 0.4), QuatFromYaw(a), Concrete, KindBarrier)
	}
	m.trees(1500, func(x, y float64) float64 { return 0.35 * Smoothstep(500, 650, math.Hypot(x, y)) })
	return m.finish(Spawn{"grid", V(140, -403.2, 0), 0}, Spawn{"pit_lane", V(-400, -360, 0), 0},
		m.spawnOnRoad("back_straight", 0, 0.5))
}

// ------------------------------------------------------------- highway --

// Highway is a 9 km three-lane motorway ring through forest, farmland, a
// town and a hill cutting, with slip roads to rural roads and a service
// area.
func Highway() *Environment {
	m := newBuilder("highway", "Highway: a 9 km three-lane motorway loop through forest, fields, a town and a hill cutting; slip roads, rural roads and a service area.", 3200, 9090)
	m.maxGrade = 0.05
	m.base = func(x, y float64) float64 {
		return 30*FBM(x/700, y/700, 5, 91) + 60*math.Exp(-((x-700)*(x-700)+(y+600)*(y+600))/(2*350*350))
	}
	m.ground = func(x, y, h, slope float64) SurfaceType {
		if y < -300 && x < 0 && math.Mod(math.Abs(x+y*0.4), 60) < 25 {
			return Dirt // fields
		}
		return Grass
	}
	ring := spline([]Vec3{V(-1300, -900, 0), V(0, -1150, 0), V(1200, -950, 0), V(1400, 0, 0), V(1250, 1000, 0),
		V(300, 1300, 0), V(-700, 1150, 0), V(-1400, 500, 0), V(-1450, -300, 0)}, true, 12)
	m.addRoadK(KindHighway, 0, 23, Asphalt, ring...)
	// Rural roads that join the motorway at T junctions (slip roads).
	m.addRoadK(KindRural, 0, 8, Asphalt, V(-1340, -150, 0), V(-900, -100, 0), V(-400, -300, 0), V(0, -350, 0), V(400, -150, 0), V(1350, 100, 0))
	m.addRoadK(KindRural, 0, 7.5, Asphalt, V(0, -350, 0), V(-100, 200, 0), V(250, 700, 0), V(350, 1240, 0))
	town := V(-300, 800, 0)
	deco := m.city(town.X, town.Y, 4, 3, 70) // the town by the motorway
	m.addRoadK(KindAvenue, 0, 10, Asphalt, V(town.X-160, town.Y+105, 0), V(-500, 1150, 0))
	m.addPad(900, 600, 60, 40, 25, Asphalt) // service area
	m.addRoadK(KindStreet, 0, 8, Asphalt, V(900, 600, 0), V(1280, 800, 0))
	m.build()
	deco()
	m.building(900, 615, 20, 10, 5, 0, KindBuilding) // service station
	for k := 0; k < 4; k++ {
		m.pole(880+float64(k)*14, 585, 6)
	}
	m.guardRails(0)
	m.roadside(1, 60)
	m.trees(16000, func(x, y float64) float64 {
		forest := 1 - Smoothstep(300, 600, math.Hypot(x-900, y-200))
		return math.Max(0.8*forest, 0.05)
	})
	return m.finish(m.spawnOnRoad("motorway", 0, 0.02), m.spawnOnRoad("town_exit", 2, 0.1), Spawn{"service_area", V(900, 590, 0), 0},
		m.spawnOnRoad("rural_road", 1, 0.3))
}

// ----------------------------------------------------------- big city --

// suburb lays out a residential grid: narrow streets, houses with
// gardens, trees.
func (m *mapBuilder) suburb(cx, cy float64, nx, ny int, block float64) func() {
	w, h := float64(nx)*block, float64(ny)*block
	m.addPad(cx, cy, w/2+15, h/2+15, 40, Grass)
	for i := 0; i <= nx; i++ {
		x := cx - w/2 + float64(i)*block
		m.addRoadK(KindStreet, 0, 7, Asphalt, V(x, cy-h/2-15, 0), V(x, cy+h/2+15, 0))
	}
	for j := 0; j <= ny; j++ {
		y := cy - h/2 + float64(j)*block
		m.addRoadK(KindStreet, 0, 7, Asphalt, V(cx-w/2-15, y, 0), V(cx+w/2+15, y, 0))
	}
	return func() {
		for i := 0; i < nx; i++ {
			for j := 0; j < ny; j++ {
				bx, by := cx-w/2+(float64(i)+0.5)*block, cy-h/2+(float64(j)+0.5)*block
				for _, c := range [][2]float64{{-1, -1}, {1, -1}, {-1, 1}, {1, 1}} {
					x, y := bx+c[0]*block*0.22, by+c[1]*block*0.22
					m.house(x, y, 5+m.rand()*2, 4+m.rand(), 3, 0, false)
					tx, ty := x+c[0]*block*0.12, y-c[1]*block*0.1
					m.e.AddCylinder(V(tx, ty, m.hf.Height(tx, ty)-0.2), 0.25, 6+m.rand()*4, KindTree)
				}
			}
		}
	}
}

// MetroCity is a large city: a tall downtown grid, a midtown grid, leafy
// suburbs, an industrial district and an expressway and boulevards linking
// them.
func MetroCity() *Environment {
	m := newBuilder("metro_city", "Metro City: tall downtown, midtown, leafy suburbs and an industrial district, linked by boulevards and an expressway.", 1800, 3131)
	m.base = func(x, y float64) float64 { return 6*FBM(x/400, y/400, 3, 31) + 15*Smoothstep(300, 800, y) }
	downtown := m.city(-150, -200, 8, 6, 72)
	midtown := m.city(450, 320, 5, 5, 80)
	sub := m.suburb(-480, 470, 5, 4, 100)
	ind := m.industrial(520, -520, 200, 110)
	m.addRoadK(KindBoulevard, 0, 12, Asphalt, V(-750, -440, 0), V(-150, -470, 0), V(450, -440, 0), V(700, -100, 0), V(650, 600, 0)) // south & east boulevard
	m.addRoadK(KindBoulevard, 0, 12, Asphalt, V(-750, 70, 0), V(-150, 60, 0), V(200, 120, 0))                                       // north boulevard
	m.addRoadK(KindHighway, 90/3.6, 18, Asphalt, V(-880, -700, 0), V(-300, -650, 0), V(300, -720, 0), V(880, -650, 0))              // expressway
	m.addRoadK(KindRural, 60/3.6, 9, Asphalt, V(-300, -650, 0), V(-300, -470, 0))
	m.addRoadK(KindRural, 60/3.6, 9, Asphalt, V(300, -720, 0), V(450, -440, 0))
	m.build()
	downtown()
	midtown()
	sub()
	ind()
	m.roadside(len(m.roads)-5, 30)
	m.roadside(len(m.roads)-4, 30)
	m.trees(2500, func(x, y float64) float64 { return 0.3 * Smoothstep(780, 860, math.Max(math.Abs(x), math.Abs(y))) })
	return m.finish(Spawn{"downtown", V(-150+36, -200, 0), math.Pi / 2}, Spawn{"midtown", V(450, 320+40, 0), 0},
		Spawn{"suburbs", V(-480, 470+50, 0), 0}, Spawn{"expressway", V(-800, -695, 0), 0})
}

// ------------------------------------------------------------ off-road --

// Badlands is a big off-road area: a network of dirt trails over rocky
// hills, a canyon, mud flats, dunes and a river ford.
func Badlands() *Environment {
	m := newBuilder("badlands", "Badlands: dirt trails over rocky hills, a canyon run, mud flats, dunes and a river ford.", 1600, 8080)
	m.maxGrade = 0.2
	m.base = func(x, y float64) float64 {
		h := 30*FBM(x/220, y/220, 5, 82) + 6*FBM(x/25, y/25, 2, 83)
		h -= 25 * math.Exp(-math.Pow((y-0.4*x)/45, 2)) * Smoothstep(-700, -300, x) // the canyon
		if x > 300 && y < -200 {
			h += 4 * math.Sin(x/14) * math.Sin(y/17) // dunes
		}
		return h
	}
	m.ground = func(x, y, h, slope float64) SurfaceType {
		switch {
		case x > 300 && y < -200:
			return Sand
		case math.Hypot(x+350, y-400) < 110:
			return Mud
		case slope > 0.4:
			return Gravel
		}
		return Dirt
	}
	m.addRoadK(KindTrack, 40/3.6, 5, Dirt, spline([]Vec3{V(-700, -650, 0), V(-400, -300, 0), V(-500, 100, 0), V(-350, 400, 0), V(0, 600, 0), V(450, 500, 0), V(650, 150, 0), V(550, -300, 0), V(150, -600, 0), V(-300, -680, 0), V(-700, -650, 0)}, true, 10)...)
	m.addRoadK(KindTrack, 35/3.6, 4.5, Dirt, spline([]Vec3{V(-400, -300, 0), V(-100, -150, 0), V(150, 0, 0), V(450, 500, 0)}, false, 10)...) // canyon run
	m.addRoadK(KindGravel, 45/3.6, 5, Gravel, spline([]Vec3{V(150, 0, 0), V(300, -100, 0), V(550, -300, 0)}, false, 10)...)
	m.rivers = append(m.rivers, river{pts: []Vec3{V(-780, 250, 0), V(-300, 200, 0), V(200, 300, 0), V(780, 250, 0)}, width: 16, depth: 0.6})
	m.build()
	m.rocks(500, 0, 0, 750, 1.4)
	m.rocks(120, -100, -150, 80, 2.0) // rock garden in the canyon
	m.trees(600, func(x, y float64) float64 { return 0.15 })
	return m.finish(Spawn{"trailhead", V(-690, -640, 0), 0.9}, m.spawnOnRoad("canyon", 1, 0.05), Spawn{"dunes", V(500, -450, 0), 0},
		Spawn{"mud_flats", V(-350, 300, 0), 0})
}
