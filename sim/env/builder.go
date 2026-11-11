package env

import (
	"math"

	. "openroad/sim/mathx"
)

// mapBuilder is a reusable procedural map generator: a base terrain
// function, flattened pads, grade-limited roads, rivers (with automatic
// bridges where roads cross) and ponds (with water), then props.
type mapBuilder struct {
	name, desc string
	size, cell float64
	maxGrade   float64
	base       func(x, y float64) float64
	ground     func(x, y, h, slope float64) SurfaceType
	pads       []zone
	roads      []road
	rivers     []river
	alleyBlock [2]int // city block turned into the back-alley course (-1: none)
	places     map[string][]Vec3
	ponds      []pond
	marks      []Marking // painted lines the map adds (z filled at finish)

	e        *Environment
	hf       *Heightfield
	n        int
	half     float64
	rDist    []float64 // per vertex: distance to nearest road
	rIdx     []int
	occupied []bool // per vertex: no trees / scatter here
	rng      uint64
}

type river struct {
	pts   []Vec3 // z = water level after building
	width float64
	depth float64
}

type pond struct {
	x, y, r, depth float64
	level          float64
}

func newBuilder(name, desc string, size float64, seed uint64) *mapBuilder {
	return &mapBuilder{name: name, desc: desc, size: size, cell: 2, maxGrade: 0.10, rng: seed | 1,
		alleyBlock: [2]int{-1, -1}, places: map[string][]Vec3{},
		ground: func(x, y, h, slope float64) SurfaceType { return Grass }}
}

func (m *mapBuilder) rand() float64 {
	m.rng ^= m.rng << 13
	m.rng ^= m.rng >> 7
	m.rng ^= m.rng << 17
	return float64(m.rng%1_000_000) / 1_000_000
}

func (m *mapBuilder) addRoad(width float64, s SurfaceType, pts ...Vec3) {
	m.roads = append(m.roads, road{pts: pts, width: width, surface: s})
}

// addRoadK adds a road of a known kind (see network.go); limit 0 uses the
// kind's speed limit.
func (m *mapBuilder) addRoadK(kind string, limit, width float64, s SurfaceType, pts ...Vec3) {
	m.roads = append(m.roads, road{pts: pts, width: width, surface: s, kind: kind, limit: limit})
}

func (m *mapBuilder) addPad(cx, cy, hx, hy, blend float64, s SurfaceType) {
	m.pads = append(m.pads, zone{cx: cx, cy: cy, hx: hx, hy: hy, z: math.NaN(), blend: blend, surface: s})
}

// build generates the terrain, water and road network.
func (m *mapBuilder) build() {
	m.half = m.size / 2
	m.n = int(m.size/m.cell) + 1
	n := m.n
	hf := NewHeightfield(n, n, m.cell, -m.half, -m.half)
	m.hf = hf
	m.e = &Environment{Name: m.name, Description: m.desc, Terrain: hf, Achievements: true}
	for i := range m.pads {
		if math.IsNaN(m.pads[i].z) {
			m.pads[i].z = m.base(m.pads[i].cx, m.pads[i].cy)
		}
	}
	shaped := func(x, y float64) float64 {
		h := m.base(x, y)
		for _, z := range m.pads {
			dx := math.Max(math.Abs(x-z.cx)-z.hx, 0)
			dy := math.Max(math.Abs(y-z.cy)-z.hy, 0)
			h = Lerp(h, z.z, 1-Smoothstep(0, z.blend, math.Hypot(dx, dy)))
		}
		return h
	}
	// Roads: smoothed profiles, junctions pinned, grades limited.
	for i := range m.roads {
		r := &m.roads[i]
		r.pts = resample(r.pts, 4, shaped, 10)
		pinned := make([]bool, len(r.pts))
		for pi := range r.pts {
			p := &r.pts[pi]
			for k := 0; k < i; k++ {
				if d, z := m.roads[k].nearest(p.X, p.Y); d < m.roads[k].width/2+6 {
					p.Z, pinned[pi] = z, true
					break
				}
			}
		}
		first, last := r.pts[0], r.pts[len(r.pts)-1]
		limitGrade(r.pts, m.maxGrade, math.Hypot(first.X-last.X, first.Y-last.Y) < 1, pinned)
	}
	// Rasterise roads.
	nv := n * n
	m.rDist = make([]float64, nv)
	m.rIdx = make([]int, nv)
	rZ := make([]float64, nv)
	for i := range m.rDist {
		m.rDist[i] = math.Inf(1)
	}
	for k := range m.roads {
		r := &m.roads[k]
		mg := r.width/2 + 12
		for s := 0; s+1 < len(r.pts); s++ {
			a, b := r.pts[s], r.pts[s+1]
			i0, i1 := m.idx(math.Min(a.X, b.X)-mg), m.idx(math.Max(a.X, b.X)+mg)+1
			j0, j1 := m.idx(math.Min(a.Y, b.Y)-mg), m.idx(math.Max(a.Y, b.Y)+mg)+1
			for j := max(j0, 0); j <= min(j1, n-1); j++ {
				for i := max(i0, 0); i <= min(i1, n-1); i++ {
					x, y := hf.VertexPos(i, j)
					d, t := segDist(x, y, a, b)
					if d < m.rDist[j*n+i] {
						m.rDist[j*n+i], rZ[j*n+i], m.rIdx[j*n+i] = d, Lerp(a.Z, b.Z, t), k
					}
				}
			}
		}
	}
	for j := 0; j < n; j++ {
		for i := 0; i < n; i++ {
			x, y := hf.VertexPos(i, j)
			h := shaped(x, y)
			if d := m.rDist[j*n+i]; !math.IsInf(d, 1) {
				r := &m.roads[m.rIdx[j*n+i]]
				h = Lerp(h, rZ[j*n+i], 1-Smoothstep(r.width/2+0.5, r.width/2+12, d))
			}
			hf.H[j*n+i] = float32(h)
		}
	}
	// Water.
	cells := (n - 1) * (n - 1)
	water := make([]float32, cells)
	nan := float32(math.NaN())
	for i := range water {
		water[i] = nan
	}
	hasWater := false
	for ri := range m.rivers {
		rv := &m.rivers[ri]
		rv.pts = resample(rv.pts, 4, func(x, y float64) float64 { return hf.Height(x, y) }, 6)
		// Water level falls monotonically downstream, below the banks.
		for i := range rv.pts {
			rv.pts[i].Z -= 0.6
			if i > 0 && rv.pts[i].Z > rv.pts[i-1].Z {
				rv.pts[i].Z = rv.pts[i-1].Z
			}
		}
		hw := rv.width / 2
		for s := 0; s+1 < len(rv.pts); s++ {
			a, b := rv.pts[s], rv.pts[s+1]
			mg := hw * 2.5
			i0, i1 := m.idx(math.Min(a.X, b.X)-mg), m.idx(math.Max(a.X, b.X)+mg)+1
			j0, j1 := m.idx(math.Min(a.Y, b.Y)-mg), m.idx(math.Max(a.Y, b.Y)+mg)+1
			for j := max(j0, 0); j <= min(j1, n-1); j++ {
				for i := max(i0, 0); i <= min(i1, n-1); i++ {
					x, y := hf.VertexPos(i, j)
					d, t := segDist(x, y, a, b)
					level := Lerp(a.Z, b.Z, t)
					h := float64(hf.H[j*n+i])
					if d < hw {
						h = math.Min(h, level-rv.depth*(1-(d/hw)*(d/hw))-0.1)
					} else {
						h = math.Min(h, Lerp(level+0.15, h, Smoothstep(hw, hw*2.5, d)))
					}
					hf.H[j*n+i] = float32(h)
					if d < hw*1.15 && i < n-1 && j < n-1 {
						water[j*(n-1)+i] = float32(level)
						hasWater = true
					}
				}
			}
		}
	}
	for pi := range m.ponds {
		p := &m.ponds[pi]
		p.level = hf.Height(p.x, p.y) - 0.3
		for j := m.idx(p.y - p.r*1.6); j <= m.idx(p.y+p.r*1.6); j++ {
			for i := m.idx(p.x - p.r*1.6); i <= m.idx(p.x+p.r*1.6); i++ {
				if i < 0 || j < 0 || i >= n || j >= n {
					continue
				}
				x, y := hf.VertexPos(i, j)
				d := math.Hypot(x-p.x, y-p.y)
				h := float64(hf.H[j*n+i])
				if d < p.r {
					h = math.Min(h, p.level-p.depth*(1-(d/p.r)*(d/p.r))-0.1)
				} else {
					h = math.Min(h, Lerp(p.level+0.2, h, Smoothstep(p.r, p.r*1.6, d)))
				}
				hf.H[j*n+i] = float32(h)
				if d < p.r*1.1 && i < n-1 && j < n-1 {
					water[j*(n-1)+i] = float32(p.level)
					hasWater = true
				}
			}
		}
	}
	// Water only where the bed is actually below the surface.
	maxW := math.Inf(-1)
	for j := 0; j < n-1; j++ {
		for i := 0; i < n-1; i++ {
			w := water[j*(n-1)+i]
			if w != w {
				continue
			}
			lo := math.Min(math.Min(float64(hf.H[j*n+i]), float64(hf.H[j*n+i+1])), math.Min(float64(hf.H[(j+1)*n+i]), float64(hf.H[(j+1)*n+i+1])))
			if lo >= float64(w) {
				water[j*(n-1)+i] = nan
				continue
			}
			maxW = math.Max(maxW, float64(w))
		}
	}
	if hasWater {
		m.e.Water, m.e.WaterMax = water, maxW
	}
	// Surfaces.
	for j := 0; j < n-1; j++ {
		for i := 0; i < n-1; i++ {
			x, y := hf.VertexPos(i, j)
			x, y = x+m.cell/2, y+m.cell/2
			v := j*n + i
			d := (m.rDist[v] + m.rDist[v+1] + m.rDist[v+n] + m.rDist[v+n+1]) / 4
			var s SurfaceType
			switch {
			case d < m.roads[max(m.rIdx[v], 0)].width/2 && !math.IsInf(d, 1):
				s = m.roads[m.rIdx[v]].surface
			case water[j*(n-1)+i] == water[j*(n-1)+i]:
				s = Mud
			default:
				s = 255
				for _, z := range m.pads {
					if math.Abs(x-z.cx) < z.hx && math.Abs(y-z.cy) < z.hy {
						s = z.surface
						break
					}
				}
				if s == 255 {
					h, nrm := hf.HeightNormal(x, y)
					s = m.ground(x, y, h, math.Sqrt(1-nrm.Z*nrm.Z)/nrm.Z)
				}
			}
			hf.S[j*(n-1)+i] = uint8(s)
		}
	}
	// Occupancy: roads, water and pads are off limits to scatter.
	m.occupied = make([]bool, nv)
	for v := range m.occupied {
		if !math.IsInf(m.rDist[v], 1) && m.rDist[v] < m.roads[m.rIdx[v]].width/2+3 {
			m.occupied[v] = true
		}
	}
	for j := 0; j < n-1; j++ {
		for i := 0; i < n-1; i++ {
			if w := water[j*(n-1)+i]; w == w {
				m.occupied[j*n+i] = true
			}
		}
	}
	for _, z := range m.pads {
		m.occupy(z.cx, z.cy, z.hx+2, z.hy+2)
	}
	m.bridges()
}

func (m *mapBuilder) idx(v float64) int { return int((v + m.half) / m.cell) }

func (m *mapBuilder) occupy(cx, cy, hx, hy float64) {
	for j := max(m.idx(cy-hy), 0); j <= min(m.idx(cy+hy), m.n-1); j++ {
		for i := max(m.idx(cx-hx), 0); i <= min(m.idx(cx+hx), m.n-1); i++ {
			m.occupied[j*m.n+i] = true
		}
	}
}

func (m *mapBuilder) free(x, y float64) bool {
	i, j := m.idx(x), m.idx(y)
	if i < 0 || j < 0 || i >= m.n || j >= m.n {
		return false
	}
	return !m.occupied[j*m.n+i]
}

// Bridges. Where a road crosses a river, the river's channel and its
// sloping banks are carved out of the terrain, so the road would drop into
// a ditch (on high ground, into a canyon). A bridge carries the road over
// the whole carved stretch: its deck follows the road's own path and
// smoothed height profile from the last point where the road still lies on
// untouched ground to the first one after the river, so it meets the road
// flush at both ends; it is raised into a gentle arch only where the road
// would pass too close to the water. A short approach ramp at each end
// lies flush with the road and covers any seam. Railings run along the
// deck, and along a ramp where the ground falls away beside it.

// Bridge geometry.
const (
	bridgeDeck      = 0.25 // deck half-thickness (m)
	bridgeRamp      = 5.0  // approach ramp length (m)
	bridgeClear     = 0.8  // deck at least this far above the water (m)
	bridgeRailH     = 1.0  // railing height (m)
	bridgeLiftGrade = 0.04 // extra grade where the deck rises clear of the water
	bridgeOverlap   = 0.3  // deck pieces overlap at bends (no gaps)
	bridgePierGap   = 9.0  // spacing of the piers under a deck (m)
)

// slab adds a box whose top face's centre line runs from a to b (both on
// the top surface), width w and half-thickness t, extended by ext beyond
// both ends: it pitches with the grade from a to b.
func (e *Environment) slab(a, b Vec3, w, t, ext float64, s SurfaceType, k PropKind) {
	d := b.Sub(a)
	h := math.Hypot(d.X, d.Y)
	if h < 1e-3 {
		return
	}
	yaw, pitch := math.Atan2(d.Y, d.X), math.Atan2(d.Z, h)
	rot := QuatFromYaw(yaw).Mul(QuatFromAxisAngle(V(0, 1, 0), -pitch))
	up := rot.Rotate(V(0, 0, 1))
	c := a.Add(b).Scale(0.5).Sub(up.Scale(t))
	e.AddBox(c, V(d.Len()/2+ext, w/2, t), rot, s, k)
}

// bridges spans every road/river crossing (see above).
func (m *mapBuilder) bridges() {
	e := m.e
	for _, rv := range m.rivers {
		hw := rv.width / 2
		dist := func(p Vec3) float64 {
			d := math.Inf(1)
			for s := 0; s+1 < len(rv.pts); s++ {
				dd, _ := segDist(p.X, p.Y, rv.pts[s], rv.pts[s+1])
				d = math.Min(d, dd)
			}
			return d
		}
		for ri := range m.roads {
			r := &m.roads[ri]
			pts := r.pts
			// carved: the road's ground has been cut away (or it is over water).
			carved := func(i int) bool {
				p := pts[i]
				return dist(p) < hw*2.5+1 || math.Abs(e.Terrain.Height(p.X, p.Y)-p.Z) > 0.04
			}
			for i := 0; i < len(pts); i++ {
				if dist(pts[i]) >= hw*1.3+2 {
					continue
				}
				j := i
				for j+1 < len(pts) && dist(pts[j+1]) < hw*1.3+2 {
					j++
				}
				i0, i1 := i, j
				for n := 0; i0 > 0 && carved(i0) && n < 40; n++ {
					i0--
				}
				for n := 0; i1 < len(pts)-1 && carved(i1) && n < 40; n++ {
					i1++
				}
				// Room for the deck to rise clear of the water and come back
				// down to the road gently.
				lift := 0.0
				for k := i0; k <= i1; k++ {
					if lv, ok := e.WaterLevel(pts[k].X, pts[k].Y); ok {
						lift = math.Max(lift, lv+bridgeClear-pts[k].Z)
					}
				}
				for d := 0.0; i0 > 0 && d < lift/bridgeLiftGrade; i0-- {
					d += math.Hypot(pts[i0].X-pts[i0-1].X, pts[i0].Y-pts[i0-1].Y)
				}
				for d := 0.0; i1 < len(pts)-1 && d < lift/bridgeLiftGrade; i1++ {
					d += math.Hypot(pts[i1+1].X-pts[i1].X, pts[i1+1].Y-pts[i1].Y)
				}
				m.bridge(ri, r, pts[i0:i1+1])
				i = i1
			}
		}
	}
}

// bridge builds one bridge along a stretch of road (its points, the first
// and last on solid ground).
func (m *mapBuilder) bridge(ri int, r *road, pts []Vec3) {
	e := m.e
	if len(pts) < 2 {
		return
	}
	n := len(pts)
	w := math.Max(r.width+3, 7) // room to line up with the deck
	// Deck heights: the road's own profile, plus a lift clear of the water
	// where needed that grows and fades at no more than bridgeLiftGrade, so
	// the deck still meets the road at both ends.
	lift := make([]float64, n)
	at := make([]float64, n) // distance along the deck
	for i, p := range pts {
		if lv, ok := e.WaterLevel(p.X, p.Y); ok {
			lift[i] = math.Max(0, lv+bridgeClear-p.Z)
		}
		if i > 0 {
			at[i] = at[i-1] + math.Hypot(p.X-pts[i-1].X, p.Y-pts[i-1].Y)
		}
	}
	lift[0], lift[n-1] = 0, 0
	for i := 1; i < n; i++ {
		lift[i] = math.Max(lift[i], lift[i-1]-bridgeLiftGrade*(at[i]-at[i-1]))
	}
	for i := n - 2; i >= 0; i-- {
		lift[i] = math.Max(lift[i], lift[i+1]-bridgeLiftGrade*(at[i+1]-at[i]))
	}
	for pass := 0; pass < 2; pass++ { // ends pinned to the road: fade in from both ends
		lift[0], lift[n-1] = 0, 0
		for i := 1; i < n; i++ {
			lift[i] = math.Min(lift[i], lift[i-1]+bridgeLiftGrade*(at[i]-at[i-1]))
		}
		for i := n - 2; i >= 0; i-- {
			lift[i] = math.Min(lift[i], lift[i+1]+bridgeLiftGrade*(at[i+1]-at[i]))
		}
	}
	// Where the road's smoothed profile and the ground part a little at the
	// ends, ease the deck onto the ground over the last few metres.
	z := make([]float64, n)
	ease := func(p Vec3) float64 { // only where that ground is the road, not a carved bank
		if c := e.Terrain.Height(p.X, p.Y) - p.Z; math.Abs(c) < 0.15 {
			return c
		}
		return 0
	}
	c0, c1 := ease(pts[0]), ease(pts[n-1])
	for i, p := range pts {
		k0 := math.Max(0, 1-at[i]/10)
		k1 := math.Max(0, 1-(at[n-1]-at[i])/10)
		z[i] = p.Z + lift[i] + c0*k0 + c1*k1
	}
	deck := make([]Vec3, n)
	for i, p := range pts {
		deck[i] = V(p.X, p.Y, z[i])
	}
	side := func(a, b Vec3) Vec3 {
		d := V(b.X-a.X, b.Y-a.Y, 0).Norm()
		return V(-d.Y, d.X, 0)
	}
	rail := func(a, b Vec3) {
		sd := side(a, b)
		for _, s := range []float64{1, -1} {
			off := sd.Scale(s * (w/2 + 0.12)).Add(V(0, 0, bridgeRailH))
			e.slab(a.Add(off), b.Add(off), 0.24, bridgeRailH/2, 0.12, Concrete, KindRail)
		}
	}
	for i := 0; i+1 < n; i++ {
		e.slab(deck[i], deck[i+1], w, bridgeDeck, bridgeOverlap, Concrete, KindBridge)
		rail(deck[i], deck[i+1])
	}
	m.clearUnder(deck, w) // before the ramps: their feet sit on the final ground
	m.piers(deck, w)
	// Approach ramps, flush with the road at their outer end.
	path := append([]Vec3(nil), deck...)
	for k, end := range [][2]Vec3{{deck[0], deck[1]}, {deck[n-1], deck[n-2]}} {
		p, in := end[0], end[1]
		out := V(p.X-in.X, p.Y-in.Y, 0).Norm()
		q := p.Add(out.Scale(bridgeRamp))
		q.Z = e.Terrain.Height(q.X, q.Y) - 0.05 // the foot is buried: no lip to catch a low nose
		e.slab(q, p, w, bridgeDeck, 0, Concrete, KindBridge)
		if k == 0 {
			path = append([]Vec3{q}, path...)
		} else {
			path = append(path, q)
		}
		sd := side(q, p)
		for _, s := range []float64{1, -1} {
			edge := p.Add(out.Scale(bridgeRamp / 2)).Add(sd.Scale(s * (w/2 + 1.5)))
			if (p.Z+q.Z)/2-e.Terrain.Height(edge.X, edge.Y) > 0.5 { // a drop beside the ramp
				off := sd.Scale(s * (w/2 + 0.12)).Add(V(0, 0, bridgeRailH))
				e.slab(q.Add(off), p.Add(off), 0.24, bridgeRailH/2, 0, Concrete, KindRail)
			}
		}
	}
	e.Bridges = append(e.Bridges, Bridge{Road: ri, Path: path, Width: w})
}

// railway lays a single-track railway beside road ri, offset metres to
// its left (negative: right), from its start to its end: a smooth line at
// rail-top height that follows the ground in long gentle grades (an
// embankment where the ground dips, a shallow cutting where it rises), and
// clears the props and trees standing on the track bed. Call after the
// map's buildings and trees are placed, before finish.
func (m *mapBuilder) railway(ri int, offset float64) {
	e := m.e
	pts := m.roads[ri].pts
	n := len(pts)
	var line []Vec3
	for i := range pts {
		a, b := pts[max(i-2, 0)], pts[min(i+2, n-1)]
		d := V(b.X-a.X, b.Y-a.Y, 0).Norm()
		left := V(-d.Y, d.X, 0)
		p := pts[i].Add(left.Scale(offset))
		p.Z = e.Terrain.Height(p.X, p.Y)
		line = append(line, p)
	}
	// Long, gentle grades: a wide moving average of the ground.
	z := make([]float64, len(line))
	for i := range line {
		s, c := 0.0, 0.0
		for k := max(i-12, 0); k <= min(i+12, len(line)-1); k++ {
			s += line[k].Z
			c++
		}
		z[i] = s / c
	}
	for i := range line {
		line[i].Z = z[i] + 0.55 // ballast, sleepers and rail
	}
	// Clear the track bed.
	near := func(c Vec3, r float64) bool {
		for i := 0; i+1 < len(line); i++ {
			if d, _ := segDist(c.X, c.Y, line[i], line[i+1]); d < r+4 {
				return true
			}
		}
		return false
	}
	boxes := e.Boxes[:0]
	for _, b := range e.Boxes {
		if !near(b.Center, math.Max(b.Half.X, b.Half.Y)) {
			boxes = append(boxes, b)
		}
	}
	e.Boxes = boxes
	cyls := e.Cylinders[:0]
	for _, c := range e.Cylinders {
		if !near(c.Base, c.Radius) {
			cyls = append(cyls, c)
		}
	}
	e.Cylinders = cyls
	e.Rail = line
}

// piers stands the deck on concrete piers wherever it is well clear of the
// ground (over the river and its carved banks): a pair of round columns
// every bridgePierGap metres, under a cross beam.
func (m *mapBuilder) piers(deck []Vec3, w float64) {
	e := m.e
	next := bridgePierGap / 2
	at := 0.0
	for i := 0; i+1 < len(deck); i++ {
		a, b := deck[i], deck[i+1]
		l := math.Hypot(b.X-a.X, b.Y-a.Y)
		if l < 1e-6 {
			continue
		}
		d := V(b.X-a.X, b.Y-a.Y, 0).Scale(1 / l)
		sd := V(-d.Y, d.X, 0)
		for ; next <= at+l; next += bridgePierGap {
			p := a.Add(b.Sub(a).Scale((next - at) / l))
			under := p.Z - bridgeDeck // the deck's underside
			lowest := math.Inf(1)
			for _, s := range []float64{-1, 1} {
				q := p.Add(sd.Scale(s * (w/2 - 0.7)))
				lowest = math.Min(lowest, e.Terrain.Height(q.X, q.Y))
			}
			if under-lowest < 1.5 {
				continue
			}
			for _, s := range []float64{-1, 1} {
				q := p.Add(sd.Scale(s * (w/2 - 0.7)))
				g := e.Terrain.Height(q.X, q.Y) - 0.3
				e.AddCylinder(V(q.X, q.Y, g), 0.45, under-0.35-g, KindBridge)
			}
			e.AddBox(V(p.X, p.Y, under-0.2), V(0.35, w/2-0.2, 0.2), QuatFromYaw(math.Atan2(d.Y, d.X)), Concrete, KindBridge)
		}
		at += l
	}
}

// clearUnder lowers any terrain that would poke up through a bridge (a bank
// or a cut hillside beside a road is wider than the road itself): under the
// whole width of the deck and ramps the ground stays just below the surface.
func (m *mapBuilder) clearUnder(path []Vec3, w float64) {
	hf := m.hf
	reach := w/2 + 0.6
	for s := 0; s+1 < len(path); s++ {
		a, b := path[s], path[s+1]
		i0, i1 := m.idx(math.Min(a.X, b.X)-reach), m.idx(math.Max(a.X, b.X)+reach)+1
		j0, j1 := m.idx(math.Min(a.Y, b.Y)-reach), m.idx(math.Max(a.Y, b.Y)+reach)+1
		for j := max(j0, 0); j <= min(j1, m.n-1); j++ {
			for i := max(i0, 0); i <= min(i1, m.n-1); i++ {
				x, y := hf.VertexPos(i, j)
				d, t := segDist(x, y, a, b)
				if d > reach || (s == 0 && t == 0) || (s == len(path)-2 && t == 1) {
					continue // beside the deck only: the ramps take over past its ends
				}
				top := Lerp(a.Z, b.Z, t) - 0.06
				if h := float64(hf.H[j*m.n+i]); h > top {
					hf.H[j*m.n+i] = float32(top)
				}
			}
		}
	}
}

// --- prop helpers ----------------------------------------------------------

// groundMin is the lowest terrain height under a rectangle (props sit on it).
func (m *mapBuilder) groundMin(x, y, hx, hy float64) float64 {
	h := math.Inf(1)
	for _, p := range [][2]float64{{-1, -1}, {1, -1}, {-1, 1}, {1, 1}, {0, 0}} {
		h = math.Min(h, m.hf.Height(x+p[0]*hx, y+p[1]*hy))
	}
	return h
}

// building adds a box building sitting on the terrain.
func (m *mapBuilder) building(x, y, hx, hy, height, yaw float64, kind PropKind) {
	g := m.groundMin(x, y, hx, hy) - 0.5
	m.e.AddBox(V(x, y, g+(height+0.5)/2), V(hx, hy, (height+0.5)/2), QuatFromYaw(yaw), Concrete, kind)
	m.occupy(x, y, math.Max(hx, hy)+3, math.Max(hx, hy)+3)
}

// house adds walls plus a pitched roof (two tilted slabs).
func (m *mapBuilder) house(x, y, hx, hy, wall, yaw float64, barn bool) {
	m.building(x, y, hx, hy, wall, yaw, KindBuilding)
	g := m.groundMin(x, y, hx, hy) - 0.5 + wall + 0.5
	pitch := 0.6
	if barn {
		pitch = 0.75
	}
	rise := hy * math.Tan(pitch)
	q := QuatFromYaw(yaw)
	for _, s := range []float64{1, -1} {
		local := V(0, s*hy/2, rise/2)
		c := V(x, y, g).Add(q.Rotate(local))
		// Each slab falls from the ridge (y = 0) to its eave (y = ±hy):
		// the +y slab tilts its +y edge down, the -y slab its -y edge.
		// (This was the other way round: every pitched roof stood upside
		// down, a V with the eaves above the ridge.)
		slab := q.Mul(QuatFromAxisAngle(V(1, 0, 0), -s*pitch))
		m.e.AddBox(c, V(hx+0.3, hy/math.Cos(pitch)/2+0.3, 0.12), slab, Concrete, KindRoof)
	}
}

// trees scatters trees with the given density function (0..1).
func (m *mapBuilder) trees(count int, density func(x, y float64) float64) {
	for i := 0; i < count*14 && count > 0; i++ {
		x := -m.half + 10 + m.rand()*(m.size-20)
		y := -m.half + 10 + m.rand()*(m.size-20)
		if m.rand() > density(x, y) || !m.free(x, y) {
			continue
		}
		_, nrm := m.hf.HeightNormal(x, y)
		if nrm.Z < 0.8 {
			continue
		}
		r := 0.2 + m.rand()*0.25
		m.e.AddCylinder(V(x, y, m.hf.Height(x, y)-0.3), r, 7+m.rand()*9, KindTree)
		m.occupy(x, y, 1, 1)
		count--
	}
}

func (m *mapBuilder) rocks(count int, cx, cy, radius, size float64) {
	for i := 0; i < count; i++ {
		a, d := m.rand()*2*math.Pi, math.Sqrt(m.rand())*radius
		x, y := cx+d*math.Cos(a), cy+d*math.Sin(a)
		if !m.free(x, y) {
			continue
		}
		s := size * (0.5 + m.rand())
		m.e.AddBox(V(x, y, m.hf.Height(x, y)+s*0.3), V(s, s*0.8, s*0.6),
			QuatFromYaw(m.rand()*3).Mul(QuatFromAxisAngle(V(1, 0, 0), (m.rand()-0.5)*0.5)), Gravel, KindRock)
	}
}

// pole adds a lamp or signal post, unless the spot is on a road (where
// another road joins, the corner may be its carriageway): it reports
// whether the post was placed.
func (m *mapBuilder) pole(x, y, h float64) bool {
	if m.onRoad(x, y, 0.8) {
		return false
	}
	m.e.AddCylinder(V(x, y, m.hf.Height(x, y)), 0.12, h, KindPole)
	return true
}

// onRoad reports whether (x, y) is on any road's surface or within margin
// of its edge.
func (m *mapBuilder) onRoad(x, y, margin float64) bool {
	for _, r := range m.roads {
		for s := 0; s+1 < len(r.pts); s++ {
			if d, _ := segDist(x, y, r.pts[s], r.pts[s+1]); d < r.width/2+margin {
				return true
			}
		}
	}
	return false
}

// roadside places street lights along a road every spacing metres.
func (m *mapBuilder) roadside(ri int, spacing float64) {
	r := &m.roads[ri]
	acc := 0.0
	for i := 0; i+1 < len(r.pts); i++ {
		a, b := r.pts[i], r.pts[i+1]
		seg := math.Hypot(b.X-a.X, b.Y-a.Y)
		acc += seg
		if acc < spacing {
			continue
		}
		acc = 0
		d := V(b.X-a.X, b.Y-a.Y, 0).Scale(1 / seg)
		p := V(a.X, a.Y, 0).Add(V(-d.Y, d.X, 0).Scale(r.width/2 + 1.5))
		m.pole(p.X, p.Y, 7)
	}
}

// guardRails lines the outside of a road's bends with rails.
func (m *mapBuilder) guardRails(ri int) {
	r := &m.roads[ri]
	for i := 1; i+1 < len(r.pts); i += 2 {
		a, b, c := r.pts[i-1], r.pts[i], r.pts[i+1]
		d1 := V(b.X-a.X, b.Y-a.Y, 0).Norm()
		d2 := V(c.X-b.X, c.Y-b.Y, 0).Norm()
		turn := d1.X*d2.Y - d1.Y*d2.X
		if math.Abs(turn) < 0.04 {
			continue
		}
		out := V(d1.Y, -d1.X, 0).Scale(Sign(turn)) // outside of the bend
		p := V(b.X, b.Y, 0).Add(out.Scale(r.width/2 + 0.8))
		yaw := math.Atan2(d1.Y+d2.Y, d1.X+d2.X)
		z := m.hf.Height(p.X, p.Y)
		m.e.AddBox(V(p.X, p.Y, z+0.45), V(4.2, 0.1, 0.2), QuatFromYaw(yaw), Concrete, KindRail)
		m.e.AddCylinder(V(p.X, p.Y, z-0.2), 0.08, 0.75, KindPole)
	}
}

// finish adds spawns, the boundary and the broadphase.
func (m *mapBuilder) finish(spawns ...Spawn) *Environment {
	m.e.AddBoundary(6)
	m.e.Finalize()
	m.e.Places = map[string][]Vec3{}
	for name, pts := range m.places {
		for _, p := range pts {
			if p.Z == 0 { // ground level: snap to the drivable surface
				p.Z = m.e.Ground(V(p.X, p.Y, 1e4)).Point.Z
			}
			m.e.Places[name] = append(m.e.Places[name], p)
		}
	}
	for _, r := range m.roads {
		m.e.Roads = append(m.e.Roads, Road{Name: r.name, Pts: r.pts, Width: r.width, Surface: r.surface,
			Main: r.surface == Asphalt && r.width >= MainRoadWidth, Kind: r.kind, Limit: r.limit})
	}
	for _, mk := range m.marks {
		for _, p := range []*Vec3{&mk.A, &mk.B} {
			p.Z = m.e.Ground(V(p.X, p.Y, 1e4)).Point.Z + 0.035
		}
		m.e.Marks = append(m.e.Marks, mk)
	}
	for _, s := range spawns {
		s.Pos.Z = m.e.Ground(V(s.Pos.X, s.Pos.Y, 1e4)).Point.Z
		m.e.Spawns = append(m.e.Spawns, s)
	}
	m.e.addFuelStations()
	return m.e
}

// spawnOnRoad makes a spawn at a road point heading along the road.
func (m *mapBuilder) spawnOnRoad(name string, ri int, at float64) Spawn {
	r := &m.roads[ri]
	i := int(at * float64(len(r.pts)-2))
	a, b := r.pts[i], r.pts[i+1]
	return Spawn{Name: name, Pos: V(a.X, a.Y, 0), Yaw: math.Atan2(b.Y-a.Y, b.X-a.X)}
}
