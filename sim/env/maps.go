package env

import (
	"fmt"
	"math"

	. "openroad/sim/mathx"
)

// MapNames lists the available maps.
var MapNames = []string{"proving_ground", "open_world", "valley", "city", "forest", "mountain", "village", "offroad", "industrial", "forgotten_forest",
	"metro_city", "highway", "drag_strip", "drift_park", "rally_stages", "circuit", "badlands"}

// MapCategories groups maps in menus.
var MapCategories = map[string]string{
	"proving_ground": "Testing", "open_world": "Free roam", "valley": "Countryside", "city": "City driving",
	"forest": "Off-road", "mountain": "Mountain road", "village": "Countryside", "offroad": "Off-road",
	"industrial": "City driving", "forgotten_forest": "Special", "metro_city": "City driving", "highway": "Highway",
	"drag_strip": "Drag racing", "drift_park": "Drift", "rally_stages": "Rally", "circuit": "Circuit racing", "badlands": "Off-road",
}

// MapDescriptions summarises each map for menus.
var MapDescriptions = map[string]string{
	"proving_ground":   "Original testing map: jumps, bumps, crash walls, every surface. (No achievements here.)",
	"open_world":       "The big 2 km free-roam world: city, forest, village, rivers and bridges, hills, airstrip, hidden spots.",
	"valley":           "Rolling hills around the proving ground: ring road, forest, industrial estate, small town.",
	"city":             "Downtown street grid: avenues, side streets, intersections, parking lots, a park.",
	"forest":           "Hilly forest: dirt and gravel trails, a lake, a logging camp, a hidden stunt clearing.",
	"mountain":         "Mountain pass: serpentine asphalt road with hairpins and guard rails up to a summit.",
	"village":          "Countryside village: houses, barns, a church, fields, a river with a bridge, a pond.",
	"offroad":          "Off-road park: mud pits, sand dunes, rock crawl, hill climbs, water crossing, jumps.",
	"industrial":       "Industrial zone: warehouses, container yards, tanks, loading docks, pipe racks.",
	"forgotten_forest": "Forest of the Forgotten: endless night and fog. Leave the Ridgeback, walk, and find the cars nobody came back for.",
	"metro_city":       "Metro City: tall downtown, midtown, leafy suburbs, an industrial district, boulevards and an expressway.",
	"highway":          "Highway: 9 km three-lane motorway loop through forest, fields, a town and a hill cutting, with slip roads and a service area.",
	"drag_strip":       "Drag strip: quarter-mile lanes, Christmas tree, timing boards, long shutdown and a return road.",
	"drift_park":       "Drift park: huge skid pad, a twisty 2 km drift loop with tyre walls, a figure-eight and clipping points.",
	"rally_stages":     "Rally stages: gravel, tarmac, forest dirt and mud stages with hairpins and crests; service park.",
	"circuit":          "Racing circuit: 4 km lap, hairpin, esses, chicane; pit lane, garages, starting grid, kerbs and grandstands.",
	"badlands":         "Badlands: dirt trails over rocky hills, a canyon run, mud flats, dunes and a river ford.",
}

// Build constructs a map by name.
func Build(name string) (*Environment, error) {
	switch name {
	case "proving_ground", "":
		return ProvingGround(), nil
	case "valley":
		return Valley(), nil
	case "open_world":
		return OpenWorld(), nil
	case "city":
		return City(), nil
	case "forest":
		return Forest(), nil
	case "mountain":
		return Mountain(), nil
	case "village":
		return Village(), nil
	case "offroad":
		return Offroad(), nil
	case "industrial":
		return Industrial(), nil
	case "forgotten_forest":
		return ForgottenForest(), nil
	case "metro_city":
		return MetroCity(), nil
	case "highway":
		return Highway(), nil
	case "drag_strip":
		return DragStrip(), nil
	case "drift_park":
		return DriftPark(), nil
	case "rally_stages":
		return RallyStages(), nil
	case "circuit":
		return Circuit(), nil
	case "badlands":
		return Badlands(), nil
	}
	return nil, fmt.Errorf("unknown map %q", name)
}

// --- prop helpers ----------------------------------------------------------

// addRamp adds a ramp of length l, width w, rising at angle deg towards
// heading yaw, whose low edge sits at ground height z0 around point (x, y)
// (the low edge centre).
func (e *Environment) addRamp(x, y, z0, yaw, l, w, deg float64) {
	th := deg * math.Pi / 180
	const t = 0.25 // half thickness
	rot := QuatFromYaw(yaw).Mul(QuatFromAxisAngle(V(0, 1, 0), -th))
	// Centre of the box relative to the low edge centre, in ramp space.
	local := V(l/2*math.Cos(th)+t*math.Sin(th), 0, l/2*math.Sin(th)-t*math.Cos(th))
	c := V(x, y, z0).Add(QuatFromYaw(yaw).Rotate(local))
	e.AddBox(c, V(l/2, w/2, t), rot, Concrete, KindRamp)
}

// addBump adds a smooth-ish speed bump (stacked boxes) across heading yaw.
func (e *Environment) addBump(x, y, z0, yaw, width, height float64) {
	q := QuatFromYaw(yaw)
	layers := []struct{ len, h float64 }{{0.9, height * 0.45}, {0.6, height * 0.8}, {0.3, height}}
	for _, ly := range layers {
		e.AddBox(V(x, y, z0+ly.h/2), V(ly.len/2, width/2, ly.h/2), q, Asphalt, KindBump)
	}
}

// --- terrain shaping -------------------------------------------------------

// zone is a flattened rectangular pad.
type zone struct {
	cx, cy, hx, hy, z, blend float64
	surface                  SurfaceType
}

// road is a polyline whose terrain is flattened and resurfaced.
type road struct {
	pts     []Vec3 // z filled with smoothed profile
	width   float64
	surface SurfaceType
	name    string
	kind    string
	limit   float64
}

func segDist(px, py float64, a, b Vec3) (float64, float64) {
	dx, dy := b.X-a.X, b.Y-a.Y
	l2 := dx*dx + dy*dy
	t := 0.0
	if l2 > 0 {
		t = Clamp(((px-a.X)*dx+(py-a.Y)*dy)/l2, 0, 1)
	}
	qx, qy := a.X+dx*t, a.Y+dy*t
	return math.Hypot(px-qx, py-qy), t
}

// nearest returns the distance to the road and the road height there.
func (r *road) nearest(x, y float64) (float64, float64) {
	best, hz := math.Inf(1), 0.0
	for i := 0; i+1 < len(r.pts); i++ {
		d, t := segDist(x, y, r.pts[i], r.pts[i+1])
		if d < best {
			best, hz = d, Lerp(r.pts[i].Z, r.pts[i+1].Z, t)
		}
	}
	return best, hz
}

// resample densifies a polyline to ~step metre spacing and fills Z from base,
// smoothed over a window so grades stay drivable.
func resample(ctrl []Vec3, step float64, base func(x, y float64) float64, window int) []Vec3 {
	var pts []Vec3
	for i := 0; i+1 < len(ctrl); i++ {
		a, b := ctrl[i], ctrl[i+1]
		n := int(math.Ceil(math.Hypot(b.X-a.X, b.Y-a.Y) / step))
		for k := 0; k < n; k++ {
			p := a.Lerp(b, float64(k)/float64(n))
			pts = append(pts, p)
		}
	}
	pts = append(pts, ctrl[len(ctrl)-1])
	raw := make([]float64, len(pts))
	for i, p := range pts {
		raw[i] = base(p.X, p.Y)
	}
	for i := range pts {
		sum, n := 0.0, 0.0
		for k := i - window; k <= i+window; k++ {
			if k >= 0 && k < len(pts) {
				sum += raw[k]
				n++
			}
		}
		pts[i].Z = sum / n
	}
	return pts
}

// limitGrade clamps the slope between consecutive points to maxGrade by
// alternating forward/backward passes. Pinned points keep their height.
// Closed loops (last point == first point) are processed cyclically.
func limitGrade(pts []Vec3, maxGrade float64, closed bool, pinned []bool) {
	n := len(pts)
	m := n
	if closed {
		m = n - 1 // last point duplicates the first
	}
	lim := func(i, j int) { // constrain j relative to i
		i, j = i%m, j%m
		if pinned[j] {
			return
		}
		d := math.Hypot(pts[j].X-pts[i].X, pts[j].Y-pts[i].Y) * maxGrade
		pts[j].Z = Clamp(pts[j].Z, pts[i].Z-d, pts[i].Z+d)
	}
	span := m
	if closed {
		span = 2 * m
	}
	for pass := 0; pass < 6; pass++ {
		for i := 1; i < span; i++ {
			lim(i-1, i)
		}
		for i := span - 1; i > 0; i-- {
			lim(i+m, i-1+m) // offset keeps indices non-negative
		}
	}
	if closed {
		pts[n-1].Z = pts[0].Z
	}
}

// --- proving ground (prototype test map) -----------------------------------

// testArea places the standard test features around a pad centre (cx, cy)
// at height z0. The pad must be at least 240 x 180 m.
func (e *Environment) testArea(cx, cy, z0 float64) {
	// Table-top jump along +X lane (y = +60): kicker, flat table, then a
	// down-ramp; short jumps land on the table, long ones on the slope.
	th := 11 * math.Pi / 180
	top := 9 * math.Sin(th)
	kEnd := 20 + 9*math.Cos(th)
	e.addRamp(cx+20, cy+60, z0, 0, 9, 5, 11)
	e.AddBox(V(cx+kEnd+5.6, cy+60, z0+top/2), V(5.6, 2.5, top/2), QuatIdent, Concrete, KindPlatform)
	land := math.Asin(top / 14)
	e.addRamp(cx+kEnd+11.2+14*math.Cos(land), cy+60, z0, math.Pi, 14, 5, land*180/math.Pi)
	// Steep kicker with a free drop to the ground.
	e.addRamp(cx-60, cy+60, z0, 0, 6, 4, 18)

	// Platform with ramps up and down (hill climb / suspension drop).
	e.AddBox(V(cx+5, cy-75, z0+1), V(8, 4, 1), QuatIdent, Concrete, KindPlatform)
	e.addRamp(cx-14.7, cy-75, z0, 0, 11.9, 8, 9.7)
	e.addRamp(cx+24.7, cy-75, z0, math.Pi, 11.9, 8, 9.7)

	// Speed bumps lane (y = +30).
	for i := 0; i < 5; i++ {
		e.addBump(cx-40+float64(i)*18, cy+30, z0, 0, 6, 0.1)
	}
	// Washboard lane (y = 0, x from -100 to -60).
	for i := 0; i < 50; i++ {
		e.AddBox(V(cx-100+float64(i)*0.8, cy, z0+0.025), V(0.15, 3, 0.025), QuatIdent, Asphalt, KindBump)
	}
	// Articulation course: staggered left/right blocks (y = -30).
	for i := 0; i < 8; i++ {
		side := 1.0
		if i%2 == 1 {
			side = -1
		}
		e.AddBox(V(cx-60+float64(i)*5, cy-30+side*0.9, z0+0.15), V(1.2, 0.9, 0.15), QuatIdent, Concrete, KindBump)
	}
	// Curbs (sharp edge impacts) at y = -50.
	e.AddBox(V(cx-20, cy-50, z0+0.075), V(0.15, 8, 0.075), QuatIdent, Concrete, KindCurb)
	e.AddBox(V(cx-5, cy-50, z0+0.12), V(0.15, 8, 0.12), QuatIdent, Concrete, KindCurb)

	// Crash test zone (x = +100): solid wall, offset barrier, pole.
	e.AddBox(V(cx+110, cy+20, z0+1.5), V(1, 8, 1.5), QuatIdent, Concrete, KindWall)
	e.AddBox(V(cx+110, cy-5, z0+0.6), V(0.6, 1.5, 0.6), QuatIdent, Concrete, KindBarrier)
	e.AddBox(V(cx+110, cy-12, z0+0.6), V(0.6, 1.5, 0.6), QuatIdent, Concrete, KindBarrier)
	e.AddCylinder(V(cx+110, cy-30, z0), 0.15, 4, KindPole)
	// Angled wall for glancing impacts.
	e.AddBox(V(cx+100, cy+70, z0+1), V(15, 0.6, 1), QuatFromYaw(0.4), Concrete, KindWall)

	e.Spawns = append(e.Spawns,
		Spawn{"test_area", V(cx-90, cy-60, z0), 0},
		Spawn{"crash_lane", V(cx+40, cy+20, z0), 0},
		Spawn{"jump_lane", V(cx-30, cy+60, z0), 0},
		Spawn{"suspension_lane", V(cx-130, cy, z0), 0},
	)
}

// ProvingGround is a compact flat test map: asphalt test pad with jumps,
// bumps, crash walls, and strips of every surface type.
func ProvingGround() *Environment {
	const size, cell = 400.0, 2.0
	n := int(size/cell) + 1
	hf := NewHeightfield(n, n, cell, -size/2, -size/2)
	hf.Fill(func(x, y float64) float64 {
		// Gentle berm at the edge to keep cars in.
		r := math.Max(math.Abs(x), math.Abs(y))
		return 6 * Smoothstep(165, 195, r)
	}, func(x, y float64) SurfaceType {
		switch {
		case x > -140 && x < 140 && y > -100 && y < 100:
			return Asphalt
		case y >= 100 && y < 140 && x > -140 && x < 140:
			// Surface comparison strips, 40 m wide each, running north.
			switch int((x + 140) / 40) {
			case 0:
				return Concrete
			case 1:
				return Dirt
			case 2:
				return Gravel
			case 3:
				return Grass
			case 4:
				return Mud
			case 5:
				return Sand
			default:
				return Asphalt
			}
		}
		return Grass
	})
	e := &Environment{Name: "proving_ground", Terrain: hf}
	e.Spawns = append(e.Spawns, Spawn{"start", V(-120, -85, 0), 0})
	e.testArea(0, 0, 0)
	e.Spawns = append(e.Spawns, Spawn{"surfaces", V(-120, 90, 0), math.Pi / 2})
	e.Description = "The original testing map: jumps, bumps, crash walls and every surface type."
	e.Achievements = false // the secret achievement is deliberately disabled here
	e.AddBoundary(6)
	e.Finalize()
	e.addFuelStations()
	return e
}

// --- valley (open world) ---------------------------------------------------

// Valley is the open-world map: rolling hills, a forest, an industrial
// estate with a parking lot, a small town, an asphalt ring road, dirt and
// gravel tracks, and the proving ground at its centre.
func Valley() *Environment {
	const size, cell = 1024.0, 2.0
	const half = size / 2
	n := int(size/cell) + 1
	hf := NewHeightfield(n, n, cell, -half, -half)

	base := func(x, y float64) float64 {
		r := math.Hypot(x, y)
		amp := 5 + 38*Smoothstep(160, 470, r)
		h := FBM(x/260, y/260, 5, 11) * amp
		// A big ridge in the north-east for the hill climb.
		h += 55 * math.Exp(-((x-330)*(x-330)+(y-300)*(y-300))/(2*110*110))
		// Shallow basin west of centre (muddy lowland near the forest).
		h -= 6 * math.Exp(-((x+250)*(x+250)+(y+40)*(y+40))/(2*60*60))
		return h
	}

	zones := []zone{
		{0, 0, 130, 100, 0, 40, Asphalt},                    // proving ground
		{270, -260, 110, 80, base(270, -260), 35, Concrete}, // industrial estate
		{140, -300, 40, 30, base(270, -260), 25, Asphalt},   // parking lot
		{-300, -280, 70, 45, base(-300, -280), 30, Asphalt}, // town square
	}

	// Road network (control points, z filled in later).
	ring := []Vec3{}
	for i := 0; i <= 48; i++ {
		a := float64(i) / 48 * 2 * math.Pi
		r := 340 + 25*math.Sin(3*a) + 15*math.Cos(5*a)
		ring = append(ring, V(r*math.Cos(a), r*math.Sin(a), 0))
	}
	roads := []road{
		{pts: ring, width: 9, surface: Asphalt},
		{pts: []Vec3{V(130, -20, 0), V(200, -60, 0), V(260, -170, 0), V(270, -180, 0)}, width: 8, surface: Asphalt},                                     // to industrial
		{pts: []Vec3{V(-130, -40, 0), V(-200, -120, 0), V(-280, -220, 0), V(-300, -235, 0)}, width: 8, surface: Asphalt},                                // to town
		{pts: []Vec3{V(200, 280, 0), V(250, 330, 0), V(300, 270, 0), V(350, 330, 0), V(320, 380, 0), V(400, 420, 0)}, width: 5, surface: Dirt},          // hill track
		{pts: []Vec3{V(-60, 100, 0), V(-120, 180, 0), V(-200, 210, 0), V(-260, 300, 0), V(-330, 330, 0), V(-300, 360, 0)}, width: 5.5, surface: Gravel}, // forest track
		{pts: []Vec3{V(0, -100, 0), V(20, -200, 0), V(-10, -330, 0)}, width: 4.5, surface: Dirt},
	}
	// Ring road and links: smoothed profiles from the natural terrain, with
	// pads clamped to their own heights.
	shaped := func(x, y float64) float64 {
		h := base(x, y)
		for _, z := range zones {
			dx := math.Max(math.Abs(x-z.cx)-z.hx, 0)
			dy := math.Max(math.Abs(y-z.cy)-z.hy, 0)
			w := 1 - Smoothstep(0, z.blend, math.Hypot(dx, dy))
			h = Lerp(h, z.z, w)
		}
		return h
	}
	for i := range roads {
		r := &roads[i]
		r.pts = resample(r.pts, 4, shaped, 12)
		// Junctions and crossings: points that meet an earlier road take
		// its height so the surfaces join without a step.
		pinned := make([]bool, len(r.pts))
		for pi := range r.pts {
			p := &r.pts[pi]
			for k := 0; k < i; k++ {
				if d, z := roads[k].nearest(p.X, p.Y); d < roads[k].width/2+6 {
					p.Z, pinned[pi] = z, true
					break
				}
			}
		}
		first, last := r.pts[0], r.pts[len(r.pts)-1]
		closed := math.Hypot(first.X-last.X, first.Y-last.Y) < 1
		limitGrade(r.pts, 0.10, closed, pinned)
	}

	// Rasterise roads into a per-vertex distance field (nearest road only).
	nv := n * n
	rDist := make([]float64, nv)
	rZ := make([]float64, nv)
	rIdx := make([]int, nv)
	for i := range rDist {
		rDist[i] = math.Inf(1)
	}
	for k := range roads {
		r := &roads[k]
		m := r.width/2 + 12
		for s := 0; s+1 < len(r.pts); s++ {
			a, b := r.pts[s], r.pts[s+1]
			i0 := int((math.Min(a.X, b.X) - m + half) / cell)
			i1 := int((math.Max(a.X, b.X)+m+half)/cell) + 1
			j0 := int((math.Min(a.Y, b.Y) - m + half) / cell)
			j1 := int((math.Max(a.Y, b.Y)+m+half)/cell) + 1
			for j := max(j0, 0); j <= min(j1, n-1); j++ {
				for i := max(i0, 0); i <= min(i1, n-1); i++ {
					x, y := hf.VertexPos(i, j)
					d, t := segDist(x, y, a, b)
					if d < rDist[j*n+i] {
						rDist[j*n+i], rZ[j*n+i], rIdx[j*n+i] = d, Lerp(a.Z, b.Z, t), k
					}
				}
			}
		}
	}
	for j := 0; j < n; j++ {
		for i := 0; i < n; i++ {
			x, y := hf.VertexPos(i, j)
			h := shaped(x, y)
			if d := rDist[j*n+i]; !math.IsInf(d, 1) {
				r := &roads[rIdx[j*n+i]]
				w := 1 - Smoothstep(r.width/2+0.5, r.width/2+12, d)
				h = Lerp(h, rZ[j*n+i], w)
			}
			hf.H[j*n+i] = float32(h)
		}
	}
	for j := 0; j < n-1; j++ {
		for i := 0; i < n-1; i++ {
			x, y := hf.VertexPos(i, j)
			x, y = x+cell/2, y+cell/2
			// Road if the cell centre (mean of corner distances) is on it.
			v := [4]int{j*n + i, j*n + i + 1, (j+1)*n + i, (j+1)*n + i + 1}
			d := (rDist[v[0]] + rDist[v[1]] + rDist[v[2]] + rDist[v[3]]) / 4
			s := Grass
			switch {
			case d < roads[rIdx[v[0]]].width/2:
				s = roads[rIdx[v[0]]].surface
			default:
				s = Grass
				inZone := false
				for _, z := range zones {
					if math.Abs(x-z.cx) < z.hx && math.Abs(y-z.cy) < z.hy {
						s, inZone = z.surface, true
						break
					}
				}
				if !inZone {
					switch {
					case math.Hypot(x+250, y+40) < 45:
						s = Mud // western lowland
					case math.Hypot(x-200, y+60) < 25:
						s = Sand
					case FBM(x/40, y/40, 2, 5) > 0.45:
						s = Dirt
					}
				}
			}
			hf.S[j*(n-1)+i] = uint8(s)
		}
	}

	e := &Environment{Name: "valley", Terrain: hf, Achievements: true,
		Description: "Rolling hills around the proving ground: ring road, forest, industrial estate and a small town."}
	e.Spawns = append(e.Spawns, Spawn{"proving_ground", V(-110, -85, 0), 0})
	e.testArea(0, 0, 0)

	// Industrial estate: warehouses, container stacks, loading dock, pipes.
	iz := zones[1]
	for _, w := range []struct{ x, y, hx, hy, h float64 }{
		{-60, 40, 25, 15, 9}, {10, 45, 20, 18, 12}, {65, 35, 22, 14, 8},
	} {
		e.AddBox(V(iz.cx+w.x, iz.cy+w.y, iz.z+w.h/2), V(w.hx, w.hy, w.h/2), QuatIdent, Concrete, KindBuilding)
	}
	for row := 0; row < 4; row++ {
		for col := 0; col < 3; col++ {
			for lvl := 0; lvl < 1+(row+col)%3; lvl++ {
				e.AddBox(V(iz.cx-70+float64(col)*14, iz.cy-40+float64(row)*6, iz.z+1.3+float64(lvl)*2.6),
					V(6, 1.22, 1.3), QuatIdent, Concrete, KindContainer)
			}
		}
	}
	// Loading dock: raised platform with a ramp.
	e.AddBox(V(iz.cx+40, iz.cy-40, iz.z+0.6), V(14, 6, 0.6), QuatIdent, Concrete, KindPlatform)
	e.addRamp(iz.cx+12.2, iz.cy-40, iz.z, 0, 13.8, 6, 5)
	for i := 0; i < 10; i++ {
		e.AddCylinder(V(iz.cx-90+float64(i)*18, iz.cy-75, iz.z), 0.2, 7, KindPole)
	}

	// Parking lot: curbs (parking blocks) and light poles.
	pz := zones[2]
	for row := 0; row < 3; row++ {
		for k := 0; k < 12; k++ {
			e.AddBox(V(pz.cx-30+float64(k)*5.2, pz.cy-18+float64(row)*14, pz.z+0.07), V(0.9, 0.12, 0.07), QuatIdent, Concrete, KindCurb)
		}
	}
	for _, p := range [][2]float64{{-35, -25}, {35, -25}, {-35, 25}, {35, 25}} {
		e.AddCylinder(V(pz.cx+p[0], pz.cy+p[1], pz.z), 0.15, 8, KindPole)
	}

	// Town: buildings around the square.
	tz := zones[3]
	for k := 0; k < 7; k++ {
		x := tz.cx - 60 + float64(k)*20
		h := 6 + float64((k*7)%4)*3
		e.AddBox(V(x, tz.cy+38, tz.z+h/2), V(8, 6, h/2), QuatIdent, Concrete, KindBuilding)
		e.AddBox(V(x, tz.cy-38, tz.z+h/2+1), V(8, 6, h/2+1), QuatIdent, Concrete, KindBuilding)
	}

	// Forest: trees scattered in the north-west and south, avoiding roads,
	// pads and steep slopes.
	rng := uint64(12345)
	next := func() float64 {
		rng ^= rng << 13
		rng ^= rng >> 7
		rng ^= rng << 17
		return float64(rng%1_000_000) / 1_000_000
	}
	forest := func(x, y float64) float64 {
		d := 0.0
		d = math.Max(d, 1-Smoothstep(80, 200, math.Hypot(x+260, y+260-500))) // NW
		d = math.Max(d, 1-Smoothstep(60, 160, math.Hypot(x-60, y+420)))      // S
		d = math.Max(d, 0.25*(1-Smoothstep(100, 160, math.Hypot(x+380, y))))
		return d
	}
	for i := 0; i < 9000 && len(e.Cylinders) < 2600; i++ {
		x := -half + 20 + next()*(size-40)
		y := -half + 20 + next()*(size-40)
		if next() > forest(x, y) {
			continue
		}
		clear := true
		for k := range roads {
			if d, _ := roads[k].nearest(x, y); d < roads[k].width/2+4 {
				clear = false
				break
			}
		}
		for _, z := range zones {
			if math.Abs(x-z.cx) < z.hx+10 && math.Abs(y-z.cy) < z.hy+10 {
				clear = false
			}
		}
		if !clear {
			continue
		}
		r := 0.22 + next()*0.25
		e.AddCylinder(V(x, y, hf.Height(x, y)-0.3), r, 8+next()*8, KindTree)
	}
	// A few boulders along the hill track.
	for i := 0; i < 25; i++ {
		x, y := 220+next()*200, 260+next()*180
		s := 0.6 + next()*1.2
		e.AddBox(V(x, y, hf.Height(x, y)+s*0.4), V(s, s*0.8, s*0.7), QuatFromYaw(next()*3), Gravel, KindRock)
	}

	sp := func(name string, x, y, yaw float64) {
		e.Spawns = append(e.Spawns, Spawn{name, V(x, y, hf.Height(x, y)), yaw})
	}
	sp("industrial", iz.cx-20, iz.cy-10, math.Pi)
	sp("parking_lot", pz.cx, pz.cy-25, 0)
	sp("town", tz.cx, tz.cy, 0)
	sp("ring_road", roads[0].pts[2].X, roads[0].pts[2].Y, math.Pi/2)
	sp("hill_track", roads[3].pts[0].X, roads[3].pts[0].Y, math.Atan2(roads[3].pts[3].Y-roads[3].pts[0].Y, roads[3].pts[3].X-roads[3].pts[0].X))
	sp("forest_track", roads[4].pts[0].X, roads[4].pts[0].Y, math.Atan2(roads[4].pts[3].Y-roads[4].pts[0].Y, roads[4].pts[3].X-roads[4].pts[0].X))
	e.AddBoundary(6)

	for _, r := range roads { // the ring road and links, for traffic
		e.Roads = append(e.Roads, Road{Pts: r.pts, Width: r.width, Surface: r.surface,
			Main: r.surface == Asphalt && r.width >= MainRoadWidth, Kind: r.kind, Limit: r.limit})
	}
	e.Finalize()
	e.addFuelStations()
	return e
}
