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

// bridges spans every road/river crossing with a deck and railings at road
// level (the river channel is carved underneath).
func (m *mapBuilder) bridges() {
	for _, rv := range m.rivers {
		for ri := range m.roads {
			r := &m.roads[ri]
			var span []Vec3
			flush := func() {
				if len(span) == 0 {
					return
				}
				a, b := span[0], span[len(span)-1]
				dir := b.Sub(a)
				dir.Z = 0
				l := dir.Len()
				if l < 1e-3 {
					span = nil
					return
				}
				dir = dir.Scale(1 / l)
				a, b = a.Sub(dir.Scale(5)), b.Add(dir.Scale(5))
				l += 10
				yaw := math.Atan2(dir.Y, dir.X)
				q := QuatFromYaw(yaw)
				c := a.Add(b).Scale(0.5)
				z := (a.Z + b.Z) / 2
				m.e.AddBox(V(c.X, c.Y, z-0.25), V(l/2, r.width/2+0.5, 0.25), q, Concrete, KindBridge)
				side := V(-dir.Y, dir.X, 0)
				for _, s := range []float64{1, -1} {
					p := c.Add(side.Scale(s * (r.width/2 + 0.4)))
					m.e.AddBox(V(p.X, p.Y, z+0.5), V(l/2, 0.12, 0.5), q, Concrete, KindRail)
				}
				span = nil
			}
			for _, p := range r.pts {
				d := math.Inf(1)
				for s := 0; s+1 < len(rv.pts); s++ {
					dd, _ := segDist(p.X, p.Y, rv.pts[s], rv.pts[s+1])
					d = math.Min(d, dd)
				}
				if d < rv.width/2*1.3+2 {
					span = append(span, p)
				} else {
					flush()
				}
			}
			flush()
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
		slab := q.Mul(QuatFromAxisAngle(V(1, 0, 0), s*pitch))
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

func (m *mapBuilder) pole(x, y, h float64) {
	m.e.AddCylinder(V(x, y, m.hf.Height(x, y)), 0.12, h, KindPole)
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
