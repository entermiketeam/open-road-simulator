package env

import (
	"math"

	. "openroad/sim/mathx"
)

// --- districts ---------------------------------------------------------------
// Districts add roads/pads before the terrain is built and return a
// decorator that places their props afterwards.

// city lays out a street grid: wide avenues every few blocks, narrow streets
// between, sidewalks, mid-rise buildings, shops, parking lots, a park,
// traffic lights at avenue intersections and street lights.
func (m *mapBuilder) city(cx, cy float64, nx, ny int, block float64) func() {
	avenue, street := 14.0, 7.0
	w := float64(nx) * block
	h := float64(ny) * block
	m.addPad(cx, cy, w/2+20, h/2+20, 60, Concrete)
	var xs, ys []float64
	for i := 0; i <= nx; i++ {
		xs = append(xs, cx-w/2+float64(i)*block)
	}
	for j := 0; j <= ny; j++ {
		ys = append(ys, cy-h/2+float64(j)*block)
	}
	width := func(i int) float64 {
		if i%3 == 0 {
			return avenue
		}
		return street
	}
	kind := func(i int) string {
		if i%3 == 0 {
			return KindAvenue
		}
		return KindStreet
	}
	for i, x := range xs {
		m.addRoadK(kind(i), 0, width(i), Asphalt, V(x, cy-h/2-20, 0), V(x, cy+h/2+20, 0))
	}
	for j, y := range ys {
		m.addRoadK(kind(j), 0, width(j), Asphalt, V(cx-w/2-20, y, 0), V(cx+w/2+20, y, 0))
	}
	return func() {
		park := [2]int{nx / 2, ny / 2}
		lot := [2]int{1, ny - 2}
		for i := 0; i < nx; i++ {
			for j := 0; j < ny; j++ {
				x0, x1 := xs[i]+width(i)/2, xs[i+1]-width(i+1)/2
				y0, y1 := ys[j]+width(j)/2, ys[j+1]-width(j+1)/2
				bx, by := (x0+x1)/2, (y0+y1)/2
				hx, hy := (x1-x0)/2-3, (y1-y0)/2-3
				g := m.hf.Height(bx, by)
				if [2]int{i, j} == m.alleyBlock {
					m.alleyCourse(bx, by, hx, hy, g)
					continue
				}
				// Sidewalk kerbs around the block.
				for _, s := range []float64{-1, 1} {
					m.e.AddBox(V(bx, by+s*(hy+1.5), g+0.07), V(hx+1.5, 1.5, 0.08), QuatIdent, Concrete, KindCurb)
					m.e.AddBox(V(bx+s*(hx+1.5), by, g+0.07), V(1.5, hy, 0.08), QuatIdent, Concrete, KindCurb)
				}
				switch [2]int{i, j} {
				case park: // park with trees and a fountain
					for k := 0; k < 14; k++ {
						px, py := bx+(m.rand()-0.5)*hx*1.6, by+(m.rand()-0.5)*hy*1.6
						m.e.AddCylinder(V(px, py, g-0.2), 0.3, 9+m.rand()*5, KindTree)
					}
					m.e.AddCylinder(V(bx, by, g), 3, 0.8, KindPole)
				case lot: // open parking lot with parking blocks
					for r := 0; r < 4; r++ {
						for k := 0; k < 6; k++ {
							m.e.AddBox(V(bx-hx*0.8+float64(k)*hx*0.32, by-hy*0.7+float64(r)*hy*0.45, g+0.07),
								V(0.9, 0.12, 0.07), QuatIdent, Concrete, KindCurb)
						}
					}
				default:
					// Two to four buildings per block, mixed heights; ground-floor
					// shops along the avenues are low and wide.
					split := 1 + int(m.rand()*2)
					for k := 0; k < split; k++ {
						sx := x0 + 3 + (float64(k)+0.5)*(x1-x0-6)/float64(split)
						bw := (x1-x0-6)/float64(split)/2 - 1.5
						height := 8 + m.rand()*28
						if i%3 == 0 || j%3 == 0 {
							height = 6 + m.rand()*10
						}
						m.building(sx, by+hy*0.35, bw, hy*0.55, height, 0, KindBuilding)
						m.building(sx, by-hy*0.55, bw, hy*0.35, 5+m.rand()*6, 0, KindBuilding)
					}
				}
			}
		}
		// Traffic lights at avenue crossings, street lights everywhere.
		for i, x := range xs {
			for j, y := range ys {
				if i%3 == 0 && j%3 == 0 {
					for _, c := range [][2]float64{{1, 1}, {-1, -1}} {
						px, py := x+c[0]*(width(i)/2+1.2), y+c[1]*(width(j)/2+1.2)
						if m.pole(px, py, 5.5) {
							m.e.AddBox(V(px, py, m.hf.Height(px, py)+5.2), V(0.25, 0.25, 0.6), QuatIdent, Concrete, KindBarrier)
						}
					}
				} else if (i+j)%2 == 0 {
					m.pole(x+width(i)/2+1, y+width(j)/2+1, 7)
				}
			}
		}
	}
}

// village adds a small traditional village: a dirt main street, houses
// with pitched roofs, barns, a church tower, fences and fields.
func (m *mapBuilder) village(cx, cy float64, yaw float64) func() {
	dir := V(math.Cos(yaw), math.Sin(yaw), 0)
	side := V(-dir.Y, dir.X, 0)
	at := func(a, b float64) Vec3 { return V(cx, cy, 0).Add(dir.Scale(a)).Add(side.Scale(b)) }
	m.addPad(cx, cy, 120, 120, 50, Grass)
	m.addRoad(7, Dirt, at(-160, 0), at(160, 0))
	m.addRoad(5, Dirt, at(0, -150), at(0, 150))
	return func() {
		for k := -4; k <= 4; k++ {
			if k == 0 {
				continue
			}
			for _, s := range []float64{-1, 1} {
				p := at(float64(k)*28, s*17)
				m.house(p.X, p.Y, 5+m.rand()*2, 4+m.rand(), 3.2, yaw, false)
			}
		}
		// Barns at the edges, a church tower near the square.
		for _, b := range [][2]float64{{-110, 45}, {110, -50}, {-60, -70}} {
			p := at(b[0], b[1])
			m.house(p.X, p.Y, 11, 7, 5, yaw+0.1, true)
		}
		ch := at(18, 30)
		m.building(ch.X, ch.Y, 3, 3, 18, yaw, KindBuilding)
		m.house(ch.X+dir.X*9, ch.Y+dir.Y*9, 7, 5, 6, yaw, false)
		// Fences around the fields and a few hay bales.
		for _, f := range [][2]float64{{-90, 80}, {90, 80}, {-90, -90}, {90, -95}} {
			p := at(f[0], f[1])
			for _, s := range []float64{-1, 1} {
				q := p.Add(side.Scale(s * 25))
				// In 10 m panels, leaving a gap wherever a road runs through.
				for k := -2.5; k <= 2.5; k++ {
					c := q.Add(dir.Scale(k * 10))
					if m.onRoad(c.X, c.Y, 3) || m.onRoad(c.X+dir.X*5, c.Y+dir.Y*5, 3) || m.onRoad(c.X-dir.X*5, c.Y-dir.Y*5, 3) {
						continue
					}
					m.e.AddBox(V(c.X, c.Y, m.hf.Height(c.X, c.Y)+0.5), V(5, 0.06, 0.5), QuatFromYaw(yaw), Concrete, KindRail)
				}
			}
			for k := 0; k < 5; k++ {
				h := p.Add(dir.Scale((m.rand() - 0.5) * 40)).Add(side.Scale((m.rand() - 0.5) * 30))
				if m.onRoad(h.X, h.Y, 2) {
					continue // not on a road
				}
				m.e.AddCylinder(V(h.X, h.Y, m.hf.Height(h.X, h.Y)), 0.8, 1.2, KindRock)
			}
		}
	}
}

// alleyCourse turns a city block into a tight back-alley course for small
// vehicles: a narrow alley with dumpsters to weave around, a ramp up onto
// a garage roof, a right-angle turn on the roof, a plank bridge across a
// gap to the next roof and a ramp back down to the street. Its gates are
// stored as the place "alley_course" (start, checkpoints..., finish).
func (m *mapBuilder) alleyCourse(bx, by, hx, hy, g float64) {
	L := func(x, y float64) Vec3 { return V(bx+x, by+y, 0) }
	box := func(x0, y0, x1, y1, z0, z1 float64, k PropKind) {
		m.e.AddBox(V(bx+(x0+x1)/2, by+(y0+y1)/2, g+(z0+z1)/2), V((x1-x0)/2, (y1-y0)/2, (z1-z0)/2), QuatIdent, Concrete, k)
	}
	// Sidewalk kerbs with an entrance gap (west) and an exit gap (east).
	kerb := func(x0, y0, x1, y1 float64) { box(x0, y0, x1, y1, -0.01, 0.15, KindCurb) }
	kerb(-hx-3, hy, hx+3, hy+3)
	kerb(-hx-3, -hy-3, hx+3, -hy)
	kerb(-hx-3, -hy, -hx, -24.5)
	kerb(-hx-3, -19.5, -hx, hy)
	kerb(hx, -hy, hx+3, -17)
	kerb(hx, -11, hx+3, hy)

	const roof = 2.3                        // garage roof height
	const ramp = 12.0                       // ramp angle (deg)
	rl := roof / math.Sin(ramp*math.Pi/180) // ramp length
	// 1. The alley: 3.2 m between two buildings, two dumpsters to weave.
	box(-hx, -hy, -9, -23.6, 0, 7, KindBuilding)
	box(-hx, -20.4, -9, -12, 0, 9, KindBuilding)
	box(-24, -23.6, -21.8, -22.6, 0, 1.3, KindContainer) // 2.2 m to squeeze past
	box(-16, -21.4, -13.8, -20.4, 0, 1.3, KindContainer)
	// 2. Yard and ramp up (heading north) onto garage roof A.
	m.e.addRamp(bx+2, by-4-rl*math.Cos(ramp*math.Pi/180), g, math.Pi/2, rl, 3.4, ramp)
	// 3. Roofs: A (north), B (east along the top), bridge, C.
	box(-0.5, -4, 4.5, 12, 0, roof, KindPlatform)
	box(4.5, 7, 15, 12, 0, roof, KindPlatform)
	box(15, 8.4, 22, 10.6, roof-0.2, roof, KindBridge) // 2.2 m plank, no rails
	box(22, 3, 30, 14, 0, roof, KindPlatform)
	// 4. Ramp down (south) to the yard and out to the east street.
	m.e.addRamp(bx+26, by+3-rl*math.Cos(ramp*math.Pi/180), g, math.Pi/2, rl, 3.4, ramp)
	// Walls that keep the yard an enclosed back lot.
	box(-9, -hy, hx, -hy+0.4, 0, 2.5, KindWall)
	box(5, -11, 21, -10.6, 0, 2.5, KindWall)
	box(-9, -12, -8.6, hy, 0, 2.5, KindWall)
	box(-8.6, hy-0.4, hx, hy, 0, 2.5, KindWall)
	box(hx-0.4, -10.6, hx, hy-0.4, 0, 2.5, KindWall)

	gz := func(x, y, z float64) Vec3 { p := L(x, y); p.Z = g + z; return p }
	m.places["alley_course"] = []Vec3{
		gz(-hx-4, -22, 0),   // start: on the side street at the alley mouth
		gz(-10, -22, 0),     // end of the alley
		gz(2, -4-rl*0.9, 0), // foot of the ramp
		gz(2, 6, roof),      // roof A
		gz(13, 9.5, roof),   // roof B, before the plank
		gz(26, 9.5, roof),   // roof C, across the gap
		gz(26, -7.5, 0),     // bottom of the ramp down
		gz(hx+4, -14, 0),    // finish: out on the east street
	}
}

// industrial adds a concrete estate: warehouses, container stacks, tanks,
// a loading dock with ramp, pipe racks and fences.
func (m *mapBuilder) industrial(cx, cy, hx, hy float64) func() {
	m.addPad(cx, cy, hx, hy, 40, Concrete)
	m.addRoad(10, Asphalt, V(cx-hx-30, cy, 0), V(cx+hx+30, cy, 0))
	return func() {
		g := m.hf.Height(cx, cy)
		for k := 0; k < 4; k++ {
			x := cx - hx*0.7 + float64(k)*hx*0.45
			m.building(x, cy+hy*0.55, hx*0.18, hy*0.3, 10+float64(k%2)*4, 0, KindBuilding)
		}
		for row := 0; row < 5; row++ {
			for col := 0; col < 4; col++ {
				for lvl := 0; lvl < 1+(row*3+col)%3; lvl++ {
					m.e.AddBox(V(cx-hx*0.7+float64(col)*14, cy-hy*0.35-float64(row)*6, g+1.3+float64(lvl)*2.6),
						V(6, 1.22, 1.3), QuatIdent, Concrete, KindContainer)
				}
			}
		}
		for k := 0; k < 3; k++ {
			m.e.AddCylinder(V(cx+hx*0.5+float64(k)*14, cy-hy*0.5, g), 5, 12, KindBuilding)
		}
		m.e.AddBox(V(cx+hx*0.4, cy+hy*0.1, g+0.6), V(14, 6, 0.6), QuatIdent, Concrete, KindPlatform)
		m.e.addRamp(cx+hx*0.4-27.8, cy+hy*0.1, g, 0, 13.8, 6, 5)
		for k := 0; k < 8; k++ { // pipe rack
			x := cx - hx*0.2 + float64(k)*8
			m.e.AddCylinder(V(x, cy+hy*0.2, g), 0.2, 5, KindPole)
		}
		m.e.AddBox(V(cx+hx*0.08, cy+hy*0.2, g+5), V(30, 0.6, 0.3), QuatIdent, Concrete, KindWall)
		for _, s := range []float64{-1, 1} { // perimeter fence
			m.e.AddBox(V(cx, cy+s*hy, g+1), V(hx, 0.1, 1), QuatIdent, Concrete, KindRail)
		}
	}
}

// stuntPark is a hidden clearing full of ramps.
func (m *mapBuilder) stuntPark(cx, cy float64) func() {
	m.addPad(cx, cy, 45, 45, 25, Dirt)
	return func() {
		g := m.hf.Height(cx, cy)
		m.e.addRamp(cx-30, cy, g, 0, 9, 5, 14)
		m.e.AddBox(V(cx-15.6, cy, g+1.1), V(5, 2.5, 1.1), QuatIdent, Concrete, KindPlatform)
		m.e.addRamp(cx+3.3, cy, g, math.Pi, 9, 5, 14)
		m.e.addRamp(cx, cy+25, g, -math.Pi/2, 7, 4, 20)
		for k := 0; k < 8; k++ {
			m.e.addBump(cx-30+float64(k)*8, cy-25, g, 0, 6, 0.3)
		}
	}
}

// --- maps --------------------------------------------------------------------

// City is a dense downtown with avenues, side streets and suburbs.
func City() *Environment {
	m := newBuilder("city", "Downtown street grid: avenues, narrow side streets, intersections, parking lots and a park.", 900, 4242)
	m.base = func(x, y float64) float64 { return 4 * FBM(x/300, y/300, 3, 7) }
	deco := m.city(0, 0, 8, 7, 70)
	m.addRoadK(KindBoulevard, 0, 10, Asphalt, V(-400, -330, 0), V(0, -300, 0), V(400, -330, 0)) // ring boulevard
	m.build()
	deco()
	m.roadside(len(m.roads)-1, 30)
	m.trees(250, func(x, y float64) float64 { return Smoothstep(320, 380, math.Max(math.Abs(x), math.Abs(y))) })
	return m.finish(Spawn{"downtown", V(-280+7, -245+20, 0), math.Pi / 2}, Spawn{"boulevard", V(-200, -312, 0), 0},
		Spawn{"parking_lot", V(-245, 175, 0), 0})
}

// Forest is hilly woodland with dirt trails, a lake and a logging camp.
func Forest() *Environment {
	m := newBuilder("forest", "Dense hilly forest: dirt and gravel trails, a lake, a logging camp and a hidden stunt clearing.", 1000, 9001)
	m.base = func(x, y float64) float64 { return 30 * FBM(x/220, y/220, 5, 3) }
	m.ground = func(x, y, h, slope float64) SurfaceType {
		if FBM(x/30, y/30, 2, 9) > 0.35 {
			return Dirt
		}
		return Grass
	}
	m.addRoad(6, Gravel, V(-450, -300, 0), V(-200, -150, 0), V(0, -180, 0), V(150, 50, 0), V(380, 200, 0), V(450, 420, 0))
	m.addRoad(4, Dirt, V(-350, 380, 0), V(-150, 200, 0), V(-60, 60, 0), V(0, -180, 0))
	m.addRoad(3.5, Dirt, V(150, 50, 0), V(250, -150, 0), V(150, -350, 0), V(-100, -400, 0))
	m.ponds = append(m.ponds, pond{x: -200, y: 100, r: 50, depth: 2.5})
	m.addPad(300, -200, 30, 25, 20, Dirt) // logging camp
	stunt := m.stuntPark(-320, -380)
	m.build()
	stunt()
	g := m.hf.Height(300, -200)
	for k := 0; k < 6; k++ { // log piles
		m.e.AddBox(V(285+float64(k%3)*8, -210+float64(k/3)*12, g+0.6), V(3.5, 1.5, 0.6), QuatIdent, Dirt, KindRock)
	}
	m.house(320, -185, 5, 4, 3, 0.3, false)
	m.trees(5000, func(x, y float64) float64 { return 0.95 })
	return m.finish(m.spawnOnRoad("gravel_trail", 0, 0.1), m.spawnOnRoad("dirt_trail", 1, 0.3), Spawn{"logging_camp", V(280, -190, 0), 0})
}

// Mountain has a big massif and a serpentine asphalt pass road.
func Mountain() *Environment {
	m := newBuilder("mountain", "Mountain pass: a serpentine asphalt road with hairpins and guard rails climbing to a summit viewpoint.", 1200, 777)
	m.maxGrade = 0.11
	m.base = func(x, y float64) float64 {
		r := math.Hypot(x, y)
		return 190*math.Exp(-r*r/(2*260*260)) + 20*FBM(x/150, y/150, 5, 5)
	}
	m.ground = func(x, y, h, slope float64) SurfaceType {
		switch {
		case slope > 0.6:
			return Gravel
		case h > 120:
			return Dirt
		}
		return Grass
	}
	// Serpentine: spiral in towards the summit with switchbacks.
	var pts []Vec3
	for i := 0; i <= 140; i++ {
		t := float64(i) / 140
		r := 540 - 470*t
		a := t*5.2*math.Pi + 0.25*math.Sin(t*60)
		pts = append(pts, V(r*math.Cos(a), r*math.Sin(a), 0))
	}
	m.addRoadK(KindMountain, 0, 7.5, Asphalt, pts...)
	m.addRoad(5, Gravel, V(-560, -560, 0), V(-300, -380, 0), V(pts[20].X, pts[20].Y, 0))
	m.addPad(pts[140].X, pts[140].Y, 25, 20, 30, Asphalt) // summit viewpoint
	m.build()
	m.guardRails(0)
	m.rocks(160, 0, 0, 500, 1.2)
	m.trees(1600, func(x, y float64) float64 { return 1 - Smoothstep(80, 140, m.hf.Height(x, y)) })
	return m.finish(m.spawnOnRoad("valley_start", 0, 0.01), m.spawnOnRoad("halfway", 0, 0.5),
		Spawn{"summit", V(pts[139].X, pts[139].Y, 0), math.Atan2(pts[140].Y-pts[139].Y, pts[140].X-pts[139].X)})
}

// Village is countryside with a traditional village, fields and a river.
func Village() *Environment {
	m := newBuilder("village", "Countryside village: farm houses, barns, a church, fields, dirt roads, a river with a bridge and a pond.", 800, 2024)
	m.base = func(x, y float64) float64 { return 9 * FBM(x/250, y/250, 4, 13) }
	m.ground = func(x, y, h, slope float64) SurfaceType {
		if math.Mod(math.Abs(x+y*0.3), 40) < 16 && math.Abs(y) > 140 { // ploughed fields
			return Dirt
		}
		return Grass
	}
	deco := m.village(0, 0, 0.15)
	m.addRoad(6.5, Asphalt, V(-380, -260, 0), V(-150, -200, 0), V(150, -230, 0), V(380, -150, 0))
	m.rivers = append(m.rivers, river{pts: []Vec3{V(-390, 330, 0), V(-120, 260, 0), V(220, 120, 0), V(300, -100, 0), V(250, -380, 0)}, width: 12, depth: 1.8})
	m.ponds = append(m.ponds, pond{x: -230, y: -60, r: 30, depth: 2})
	m.build()
	deco()
	m.trees(900, func(x, y float64) float64 { return 0.35 * (1 - Smoothstep(100, 160, math.Hypot(x, y))*0.5) })
	return m.finish(Spawn{"village_square", V(-20, -3, 0), 0.15}, m.spawnOnRoad("country_road", 2, 0.1), Spawn{"pond", V(-190, -60, 0), math.Pi})
}

// Offroad is a rough testing ground: mud pits, dunes, rock crawling,
// hill climbs, a water crossing and jumps.
func Offroad() *Environment {
	m := newBuilder("offroad", "Off-road park: mud pits, sand dunes, rock crawl, steep hill climbs, a water crossing and jumps.", 800, 31337)
	m.base = func(x, y float64) float64 {
		h := 14*FBM(x/120, y/120, 5, 21) + 3*FBM(x/15, y/15, 2, 22)
		h += 35 * math.Exp(-((x-220)*(x-220)+(y-200)*(y-200))/(2*70*70)) // hill climb
		if x < -150 && y > 100 {
			h += 3 * math.Sin(x/9) * math.Sin(y/11) // dunes
		}
		return h
	}
	m.ground = func(x, y, h, slope float64) SurfaceType {
		switch {
		case x < -150 && y > 100:
			return Sand
		case math.Hypot(x+120, y+150) < 50 || math.Hypot(x-60, y-20) < 25:
			return Mud
		case slope > 0.45:
			return Gravel
		}
		return Dirt
	}
	m.addRoad(5, Dirt, V(-350, -320, 0), V(-100, -200, 0), V(100, -250, 0), V(300, -100, 0), V(200, 120, 0), V(-50, 250, 0), V(-300, 300, 0))
	m.rivers = append(m.rivers, river{pts: []Vec3{V(-380, 0, 0), V(-100, 40, 0), V(150, -10, 0), V(380, 30, 0)}, width: 14, depth: 0.7})
	stunt := m.stuntPark(250, -280)
	m.build()
	stunt()
	m.rocks(90, -20, -60, 45, 1.0) // rock crawl
	for k := 0; k < 10; k++ {      // log obstacles
		x, y := -60+float64(k)*12, 160.0
		m.e.AddBox(V(x, y, m.hf.Height(x, y)+0.2), V(0.25, 3, 0.25), QuatFromYaw(0.3*float64(k%2)), Dirt, KindRock)
	}
	m.trees(500, func(x, y float64) float64 { return 0.3 })
	return m.finish(Spawn{"base_camp", V(-340, -315, 0), 0.4}, Spawn{"rock_crawl", V(-20, -120, 0), math.Pi / 2},
		Spawn{"hill_climb", V(120, 200, 0), 0}, Spawn{"dunes", V(-250, 200, 0), 0})
}

// Industrial is a large port/industrial zone.
func Industrial() *Environment {
	m := newBuilder("industrial", "Industrial zone: warehouses, container yards, tanks, loading docks, pipe racks and wide service roads.", 800, 555)
	m.base = func(x, y float64) float64 { return 3 * FBM(x/200, y/200, 3, 17) }
	deco1 := m.industrial(-150, 120, 200, 110)
	deco2 := m.industrial(170, -170, 170, 120)
	m.addRoad(12, Asphalt, V(-380, -20, 0), V(380, -20, 0))
	m.addRoad(9, Asphalt, V(0, -380, 0), V(0, 380, 0))
	m.build()
	deco1()
	deco2()
	m.roadside(2, 25)
	m.trees(150, func(x, y float64) float64 { return 0.2 })
	return m.finish(Spawn{"main_gate", V(-360, -20, 0), 0}, Spawn{"container_yard", V(-160, 40, 0), 0}, Spawn{"docks", V(150, -100, 0), math.Pi})
}

// OpenWorld is the main free-roam map: a connected 2 km region with a city,
// forest, village, river with bridges, pond, hills, countryside, an
// abandoned airstrip and hidden places.
func OpenWorld() *Environment {
	m := newBuilder("open_world", "The big free-roam world: city, suburbs, forest, village, rivers and bridges, hills, an airstrip and hidden spots.", 2048, 1234567)
	m.base = func(x, y float64) float64 {
		h := 12 * FBM(x/400, y/400, 5, 41)
		h += 70 * Smoothstep(500, 950, y) * (0.6 + 0.4*FBM(x/180, y/180, 4, 42)) // northern hills
		h += 45 * math.Exp(-((x+600)*(x+600)+(y-500)*(y-500))/(2*180*180))       // forest ridge
		return h
	}
	m.ground = func(x, y, h, slope float64) SurfaceType {
		switch {
		case slope > 0.55:
			return Gravel
		case y < -300 && x < -200 && math.Mod(math.Abs(x*0.7+y), 50) < 20:
			return Dirt // fields
		}
		return Grass
	}
	m.alleyBlock = [2]int{4, 0} // the back-alley course, south edge of downtown
	cityDeco := m.city(450, -150, 7, 6, 75)
	villageDeco := m.village(-550, -550, 0.3)
	indDeco := m.industrial(450, -720, 220, 110)
	stunt := m.stuntPark(-780, 420)            // hidden in the forest
	m.addPad(-245, -900, 325, 30, 50, Asphalt) // abandoned airstrip (650 m, ending short of the river)
	m.addPad(115, -900, 40, 30, 15, Grass)     // the overrun: kept clear of trees up to the river bank
	// Main roads tying the regions together.
	m.addRoad(11, Asphalt, V(-980, -200, 0), V(-500, -260, 0), V(-100, -150, 0), V(180, -160, 0)) // highway west
	m.roads[len(m.roads)-1].name = "highway_west"
	m.addRoad(9, Asphalt, V(450, 120, 0), V(400, 400, 0), V(150, 700, 0), V(-100, 950, 0)) // north road to the hills
	m.addRoad(8, Asphalt, V(-100, -150, 0), V(-300, -450, 0), V(-480, -540, 0))            // to the village
	m.addRoad(8, Asphalt, V(450, -380, 0), V(450, -610, 0))                                // city to industry
	m.addRoad(7, Asphalt, V(-480, -560, 0), V(-300, -870, 0))                              // village to airstrip
	// The depot road: straight from the village to the industrial depot,
	// over the river on its own bridge (the Sparrow's way to the depot).
	m.addRoad(7, Asphalt, V(-480, -575, 0), V(-260, -635, 0), V(-40, -660, 0), V(120, -680, 0), V(203, -718, 0))
	m.roads[len(m.roads)-1].name = "depot_road"
	m.addRoad(5, Dirt, V(-100, -150, 0), V(-350, 150, 0), V(-600, 300, 0), V(-760, 420, 0)) // forest track
	m.addRoad(4, Dirt, V(-350, 150, 0), V(-500, 600, 0), V(-300, 850, 0), V(-100, 950, 0))  // ridge trail
	m.addRoad(4.5, Gravel, V(150, 700, 0), V(500, 820, 0), V(820, 900, 0))                  // hill gravel road
	m.rivers = append(m.rivers, river{pts: []Vec3{V(-200, 1010, 0), V(-180, 600, 0), V(0, 250, 0), V(80, -100, 0),
		V(-50, -450, 0), V(100, -800, 0), V(250, -1010, 0)}, width: 16, depth: 2.2})
	m.ponds = append(m.ponds, pond{x: -350, y: -350, r: 45, depth: 2.5}, pond{x: 750, y: 600, r: 35, depth: 2})
	m.build()
	cityDeco()
	villageDeco()
	indDeco()
	stunt()
	// Hidden places: hilltop ruins, a junkyard, a lighthouse by the pond.
	for k := 0; k < 8; k++ {
		a := float64(k) / 8 * 2 * math.Pi
		x, y := 600+14*math.Cos(a), 880+14*math.Sin(a)
		m.e.AddBox(V(x, y, m.hf.Height(x, y)+1.5), V(1.5, 1.5, 1.5+float64(k%3)), QuatFromYaw(a), Concrete, KindWall)
	}
	for k := 0; k < 16; k++ {
		x, y := 800+float64(k%4)*7, -450+float64(k/4)*6
		m.e.AddBox(V(x, y, m.hf.Height(x, y)+0.7+float64(k%2)*1.4), V(2.2, 0.9, 0.7), QuatFromYaw(m.rand()), Concrete, KindContainer)
	}
	m.e.AddCylinder(V(-300, -300, m.hf.Height(-300, -300)), 2, 16, KindBuilding)
	// The far corner of the industrial estate, behind the last warehouse,
	// and a back-street address in the north of downtown.
	m.places["courier_contact"] = []Vec3{V(655, -640, 0)}
	m.places["courier_drop"] = []Vec3{V(337.5, 37.5, 0)}
	for _, p := range [][2]float64{{-350, -900}, {-50, -900}, {250, -900}} { // airstrip hangars
		m.building(p[0], p[1]+55, 18, 14, 9, 0, KindBuilding)
	}
	m.roadside(0, 35)
	m.roadside(1, 35)
	m.trees(14000, func(x, y float64) float64 {
		forest := 1 - Smoothstep(250, 450, math.Hypot(x+600, y-450))
		return math.Max(forest*0.95, 0.06)
	})
	return m.finish(
		Spawn{"city_centre", V(450-262, -150, 0), math.Pi / 2},
		m.spawnOnRoad("highway", 0, 0.05),
		Spawn{"village", V(-550, -545, 0), 0.3},
		Spawn{"forest_track", V(-350, 150, 0), math.Pi * 0.8},
		Spawn{"airstrip", V(-500, -900, 0), 0},
		Spawn{"industrial", V(260, -720, 0), 0},
		m.spawnOnRoad("hills", 7, 0.2),
	)
}

// ForgottenForest is the "Forest of the Forgotten" mode map: an old,
// overgrown forest under permanent night and fog, narrow dirt trails, and
// five clearings where cars were abandoned long ago. The ghost-car spots
// are the place "ghost_car" (one point per clearing).
func ForgottenForest() *Environment {
	m := newBuilder("forgotten_forest", "Forest of the Forgotten: endless night, fog, and old cars nobody came back for.", 900, 6661)
	m.base = func(x, y float64) float64 { return 22*FBM(x/180, y/180, 5, 66) + 6*FBM(x/40, y/40, 3, 67) }
	m.ground = func(x, y, h, slope float64) SurfaceType {
		if slope > 0.5 {
			return Gravel
		}
		if FBM(x/25, y/25, 2, 68) > 0.2 {
			return Dirt
		}
		return Grass
	}
	clearings := [][2]float64{{-260, 210}, {230, 260}, {300, -150}, {-30, -300}, {-330, -170}}
	m.addRoad(4, Dirt, V(-380, -380, 0), V(-330, -170, 0), V(-180, -40, 0), V(0, 20, 0), V(230, 260, 0)) // old logging road
	m.addRoad(3.5, Dirt, V(0, 20, 0), V(-120, 120, 0), V(-260, 210, 0))
	m.addRoad(3.5, Dirt, V(0, 20, 0), V(160, -40, 0), V(300, -150, 0))
	m.addRoad(3, Dirt, V(160, -40, 0), V(90, -200, 0), V(-30, -300, 0))
	for _, c := range clearings {
		m.addPad(c[0], c[1], 16, 14, 18, Dirt)
	}
	m.build()
	for i, c := range clearings {
		x, y := c[0], c[1]
		g := m.hf.Height(x, y)
		// What is left around each car: a broken fence, rocks, and at two of
		// them a collapsed shed.
		for k := 0; k < 5; k++ {
			if k == 2 {
				continue // the gap in the fence
			}
			fx := x - 10 + float64(k)*5
			m.e.AddBox(V(fx, y+11, g+0.5), V(2.2, 0.06, 0.5), QuatFromYaw(0.05*float64(k%2)), Dirt, KindRail)
		}
		m.rocks(5, x, y, 13, 0.8)
		if i%2 == 0 {
			m.e.AddBox(V(x+9, y-8, g+1.0), V(2.5, 2, 1.0), QuatFromYaw(0.3), Dirt, KindBuilding)
			m.e.AddBox(V(x+9.5, y-8, g+2.1), V(2.8, 2.3, 0.1), QuatFromYaw(0.3).Mul(QuatFromAxisAngle(V(1, 0, 0), 0.35)), Dirt, KindRoof)
		}
		m.occupy(x, y, 15, 13)
		m.places["ghost_car"] = append(m.places["ghost_car"], V(x, y, 0))
	}
	m.trees(9000, func(x, y float64) float64 { return 0.97 })
	return m.finish(Spawn{"crossroads", V(4, 18, 0), 0.3}, m.spawnOnRoad("trailhead", 0, 0.03))
}
