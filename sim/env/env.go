package env

import (
	"encoding/json"
	"math"
	"sync"

	. "openroad/sim/mathx"
	"openroad/sim/softbody"
)

// PropKind classifies static props for renderers.
type PropKind uint8

const (
	KindWall PropKind = iota
	KindBuilding
	KindRamp
	KindContainer
	KindCurb
	KindBump
	KindPlatform
	KindBarrier
	KindTree
	KindPole
	KindRock
	KindBoundary // invisible end-of-the-world barrier
	KindRoof     // pitched roofs, bridge decks and other walkable slabs
	KindRail     // guard rails, fences, railings
	KindBridge
)

var kindNames = [...]string{"wall", "building", "ramp", "container", "curb", "bump",
	"platform", "barrier", "tree", "pole", "rock", "boundary", "roof", "rail", "bridge"}

// TagBoundary marks contacts with the world boundary barrier.
const TagBoundary uint8 = 1

func (k PropKind) String() string { return kindNames[k] }

// Box is a static oriented box.
type Box struct {
	Center  Vec3
	Half    Vec3
	Rot     Quat
	Surface SurfaceType
	Kind    PropKind
	Tag     uint8
	inv     Quat
}

// Cylinder is a static vertical cylinder (trees, poles).
type Cylinder struct {
	Base   Vec3
	Radius float64
	Height float64
	Kind   PropKind
}

// Bridge is a road bridge: its road (index into Roads) and the centre line
// of its surface from one approach ramp's foot to the other's.
type Bridge struct {
	Road  int
	Path  []Vec3
	Width float64
}

// Spawn is a named spawn point.
type Spawn struct {
	Name string
	Pos  Vec3
	Yaw  float64
}

// Environment is the complete static world.
type Environment struct {
	Name      string
	Terrain   *Heightfield
	Boxes     []Box
	Cylinders []Cylinder
	Spawns    []Spawn
	Roads     []Road
	// Bridges are the road bridges over rivers (builder.go).
	Bridges []Bridge
	// Rail is a railway line's centre (rail-top height), every few metres;
	// nil on maps without one (builder.go: railway).
	Rail []Vec3
	// Places are named points and paths used by gameplay (missions):
	// e.g. a course's gates in order. Z is the drivable surface height.
	Places map[string][]Vec3

	// Achievements reports whether achievements (the world-boundary secret)
	// can be earned on this map. Off on the testing map.
	Achievements bool
	Description  string

	// Water level per terrain cell (NaN = dry) and its maximum.
	Water    []float32
	WaterMax float64

	// Marks are painted markings a map adds itself (start lines, grids,
	// kerbs); lane lines and crossings come from the road network.
	Marks []Marking

	net     *Network
	netOnce sync.Once

	gridCell float64
	gridNX   int
	gridNY   int
	gridMinX float64
	gridMinY float64
	grid     [][]int32 // >=0 box index, <0 cylinder -(i+1)
}

// AddBox adds an oriented box.
func (e *Environment) AddBox(center, half Vec3, rot Quat, s SurfaceType, k PropKind) {
	e.Boxes = append(e.Boxes, Box{Center: center, Half: half, Rot: rot, Surface: s, Kind: k})
}

// AddCylinder adds a vertical cylinder standing on base.
func (e *Environment) AddCylinder(base Vec3, r, h float64, k PropKind) {
	e.Cylinders = append(e.Cylinders, Cylinder{Base: base, Radius: r, Height: h, Kind: k})
}

// Finalize builds the broadphase grid; call after all props are added.
func (e *Environment) Finalize() {
	for i := range e.Boxes {
		e.Boxes[i].inv = e.Boxes[i].Rot.Conj()
	}
	minX, minY, maxX, maxY := e.Terrain.Bounds()
	e.gridCell = 16
	e.gridMinX, e.gridMinY = minX-50, minY-50
	e.gridNX = int((maxX-minX+100)/e.gridCell) + 1
	e.gridNY = int((maxY-minY+100)/e.gridCell) + 1
	e.grid = make([][]int32, e.gridNX*e.gridNY)
	insert := func(id int32, lo, hi Vec3) {
		i0, j0 := e.cellOf(lo.X-1, lo.Y-1)
		i1, j1 := e.cellOf(hi.X+1, hi.Y+1)
		for j := j0; j <= j1; j++ {
			for i := i0; i <= i1; i++ {
				e.grid[j*e.gridNX+i] = append(e.grid[j*e.gridNX+i], id)
			}
		}
	}
	for i := range e.Boxes {
		b := &e.Boxes[i]
		r := b.Half.Len()
		insert(int32(i), b.Center.Sub(V(r, r, r)), b.Center.Add(V(r, r, r)))
	}
	for i := range e.Cylinders {
		c := &e.Cylinders[i]
		insert(-int32(i)-1, c.Base.Sub(V(c.Radius, c.Radius, 0)), c.Base.Add(V(c.Radius, c.Radius, 0)))
	}
}

func (e *Environment) cellOf(x, y float64) (int, int) {
	i := int((x - e.gridMinX) / e.gridCell)
	j := int((y - e.gridMinY) / e.gridCell)
	if i < 0 {
		i = 0
	}
	if j < 0 {
		j = 0
	}
	if i >= e.gridNX {
		i = e.gridNX - 1
	}
	if j >= e.gridNY {
		j = e.gridNY - 1
	}
	return i, j
}

func (e *Environment) cellProps(x, y float64) []int32 {
	i, j := e.cellOf(x, y)
	return e.grid[j*e.gridNX+i]
}

// GroundHit is the result of a ground probe.
type GroundHit struct {
	Point   Vec3
	Normal  Vec3
	Surface SurfaceType
}

// Ground returns the highest drivable surface below (or slightly above)
// point p: terrain or the top of a box (ramps, platforms, curbs). Includes
// the small-scale roughness of loose surfaces, which tires feel.
func (e *Environment) Ground(p Vec3) GroundHit {
	z, n := e.Terrain.HeightNormal(p.X, p.Y)
	s := e.Terrain.SurfaceAt(p.X, p.Y)
	z += roughness(s, p.X, p.Y)
	best := GroundHit{Point: V(p.X, p.Y, z), Normal: n, Surface: s}

	// Vertical ray down from above p against boxes. Starting 1.2 m up lets
	// a wheel that has sunk into a ramp or curb still find its top surface.
	origin := p.Add(V(0, 0, 1.2))
	for _, id := range e.cellProps(p.X, p.Y) {
		if id < 0 {
			continue
		}
		b := &e.Boxes[id]
		if hz, hn, ok := b.rayDown(origin); ok && hz > best.Point.Z {
			best = GroundHit{Point: V(p.X, p.Y, hz), Normal: hn, Surface: b.Surface}
		}
	}
	return best
}

// rayDown intersects a downward vertical ray with the box (slab method).
func (b *Box) rayDown(o Vec3) (float64, Vec3, bool) {
	lo := b.inv.Rotate(o.Sub(b.Center))
	ld := b.inv.Rotate(V(0, 0, -1))
	tmin, tmax := -math.MaxFloat64, math.MaxFloat64
	axis, sign := -1, 0.0
	h := [3]float64{b.Half.X, b.Half.Y, b.Half.Z}
	po := [3]float64{lo.X, lo.Y, lo.Z}
	pd := [3]float64{ld.X, ld.Y, ld.Z}
	for k := 0; k < 3; k++ {
		if math.Abs(pd[k]) < 1e-12 {
			if po[k] < -h[k] || po[k] > h[k] {
				return 0, Vec3{}, false
			}
			continue
		}
		t1 := (-h[k] - po[k]) / pd[k]
		t2 := (h[k] - po[k]) / pd[k]
		s := -1.0 // entering through the -h face
		if t1 > t2 {
			t1, t2 = t2, t1
			s = 1
		}
		if t1 > tmin {
			tmin, axis, sign = t1, k, s
		}
		tmax = math.Min(tmax, t2)
	}
	if tmin > tmax || tmin < 0 || axis < 0 {
		return 0, Vec3{}, false // miss, or origin inside box
	}
	var ln Vec3
	switch axis {
	case 0:
		ln = V(sign, 0, 0)
	case 1:
		ln = V(0, sign, 0)
	default:
		ln = V(0, 0, sign)
	}
	n := b.Rot.Rotate(ln)
	if n.Z < 0.3 { // only roughly horizontal faces are drivable
		return 0, Vec3{}, false
	}
	return o.Z - tmin, n, true
}

// SphereContacts implements softbody.StaticCollider.
func (e *Environment) SphereContacts(p Vec3, r float64, dst []softbody.Contact) []softbody.Contact {
	z, n := e.Terrain.HeightNormal(p.X, p.Y)
	if d := (p.Z - z) * n.Z; d < r {
		s := e.Terrain.SurfaceAt(p.X, p.Y)
		dst = append(dst, softbody.Contact{Depth: r - d, Normal: n,
			Friction: Surfaces[s].BodyFriction, Surface: uint8(s)})
	}
	for _, id := range e.cellProps(p.X, p.Y) {
		if id >= 0 {
			if c, ok := e.Boxes[id].sphere(p, r); ok {
				dst = append(dst, c)
			}
		} else if c, ok := e.Cylinders[-id-1].sphere(p, r); ok {
			dst = append(dst, c)
		}
	}
	return dst
}

// SideContacts returns only non-ground contacts (walls, trees, box sides);
// used for wheel hubs, whose ground contact is handled by the tire model.
func (e *Environment) SideContacts(p Vec3, r float64, dst []softbody.Contact) []softbody.Contact {
	for _, id := range e.cellProps(p.X, p.Y) {
		var c softbody.Contact
		var ok bool
		if id >= 0 {
			c, ok = e.Boxes[id].sphere(p, r)
		} else {
			c, ok = e.Cylinders[-id-1].sphere(p, r)
		}
		if ok && c.Normal.Z < 0.6 {
			dst = append(dst, c)
		}
	}
	return dst
}

func (b *Box) sphere(p Vec3, r float64) (softbody.Contact, bool) {
	l := b.inv.Rotate(p.Sub(b.Center))
	h := b.Half
	if math.Abs(l.X) > h.X+r || math.Abs(l.Y) > h.Y+r || math.Abs(l.Z) > h.Z+r {
		return softbody.Contact{}, false
	}
	cl := V(Clamp(l.X, -h.X, h.X), Clamp(l.Y, -h.Y, h.Y), Clamp(l.Z, -h.Z, h.Z))
	diff := l.Sub(cl)
	fr := Surfaces[b.Surface].BodyFriction
	if d := diff.Len(); d > 1e-9 {
		if d >= r {
			return softbody.Contact{}, false
		}
		return softbody.Contact{Depth: r - d, Normal: b.Rot.Rotate(diff.Scale(1 / d)),
			Friction: fr, Surface: uint8(b.Surface), Tag: b.Tag}, true
	}
	// Centre inside the box: exit through the nearest face.
	px, py, pz := h.X-math.Abs(l.X), h.Y-math.Abs(l.Y), h.Z-math.Abs(l.Z)
	var ln Vec3
	depth := px
	ln = V(Sign(l.X), 0, 0)
	if py < depth {
		depth, ln = py, V(0, Sign(l.Y), 0)
	}
	if pz < depth {
		depth, ln = pz, V(0, 0, Sign(l.Z))
	}
	return softbody.Contact{Depth: depth + r, Normal: b.Rot.Rotate(ln), Friction: fr,
		Surface: uint8(b.Surface), Tag: b.Tag}, true
}

// AddBoundary surrounds the map with tall barrier walls inset from the
// terrain edge. Contacts with them carry TagBoundary.
func (e *Environment) AddBoundary(inset float64) {
	minX, minY, maxX, maxY := e.Terrain.Bounds()
	cx, cy := (minX+maxX)/2, (minY+maxY)/2
	hx, hy := (maxX-minX)/2-inset, (maxY-minY)/2-inset
	const t, h = 2.0, 150.0
	walls := []struct{ c, half Vec3 }{
		{V(cx+hx+t, cy, 50), V(t, hy+2*t, h)}, {V(cx-hx-t, cy, 50), V(t, hy+2*t, h)},
		{V(cx, cy+hy+t, 50), V(hx+2*t, t, h)}, {V(cx, cy-hy-t, 50), V(hx+2*t, t, h)},
	}
	for _, w := range walls {
		e.Boxes = append(e.Boxes, Box{Center: w.c, Half: w.half, Rot: QuatIdent, Surface: Concrete,
			Kind: KindBoundary, Tag: TagBoundary})
	}
}

// WaterLevel returns the water surface height at (x, y), if any.
func (e *Environment) WaterLevel(x, y float64) (float64, bool) {
	if e.Water == nil {
		return 0, false
	}
	t := e.Terrain
	i, j, _, _ := t.cellCoords(x, y)
	w := e.Water[j*(t.NX-1)+i]
	if w != w { // NaN
		return 0, false
	}
	return float64(w), true
}

func (c *Cylinder) sphere(p Vec3, r float64) (softbody.Contact, bool) {
	if p.Z < c.Base.Z-r || p.Z > c.Base.Z+c.Height+r {
		return softbody.Contact{}, false
	}
	dx, dy := p.X-c.Base.X, p.Y-c.Base.Y
	d := math.Hypot(dx, dy)
	if d >= c.Radius+r {
		return softbody.Contact{}, false
	}
	top := c.Base.Z + c.Height
	if p.Z > top && d < c.Radius {
		return softbody.Contact{Depth: top + r - p.Z, Normal: V(0, 0, 1), Friction: 0.5}, true
	}
	n := V(1, 0, 0)
	if d > 1e-9 {
		n = V(dx/d, dy/d, 0)
	}
	return softbody.Contact{Depth: c.Radius + r - d, Normal: n, Friction: 0.5}, true
}

// PropsJSON serialises static props for renderers.
func (e *Environment) PropsJSON() []byte {
	type jbox struct {
		C    [3]float64 `json:"c"`
		H    [3]float64 `json:"h"`
		Q    [4]float64 `json:"q"` // w x y z
		S    string     `json:"surface"`
		Kind string     `json:"kind"`
	}
	type jcyl struct {
		B    [3]float64 `json:"base"`
		R    float64    `json:"r"`
		H    float64    `json:"h"`
		Kind string     `json:"kind"`
	}
	type jspawn struct {
		Name string     `json:"name"`
		P    [3]float64 `json:"pos"`
		Yaw  float64    `json:"yaw"`
	}
	out := struct {
		Name         string   `json:"name"`
		Description  string   `json:"description"`
		Achievements bool     `json:"achievements"`
		Boxes        []jbox   `json:"boxes"`
		Cylinders    []jcyl   `json:"cylinders"`
		Spawns       []jspawn `json:"spawns"`
		// Markings: flat painted strips, 8 numbers each:
		// ax, ay, az, bx, by, bz, width, colour (0 white, 1 yellow, 2 red, 3 blue).
		Markings []float32 `json:"markings"`
		Rail     []float32 `json:"rail,omitempty"` // the railway's centre line (x, y, z per point)
	}{Name: e.Name, Description: e.Description, Achievements: e.Achievements}
	for _, p := range e.Rail {
		out.Rail = append(out.Rail, float32(p.X), float32(p.Y), float32(p.Z))
	}
	for _, m := range e.Net().Markings() {
		out.Markings = append(out.Markings, float32(m.A.X), float32(m.A.Y), float32(m.A.Z), float32(m.B.X), float32(m.B.Y), float32(m.B.Z), float32(m.Width), float32(m.Color))
	}
	for _, b := range e.Boxes {
		out.Boxes = append(out.Boxes, jbox{
			[3]float64{b.Center.X, b.Center.Y, b.Center.Z}, [3]float64{b.Half.X, b.Half.Y, b.Half.Z},
			[4]float64{b.Rot.W, b.Rot.X, b.Rot.Y, b.Rot.Z}, Surfaces[b.Surface].Name, b.Kind.String()})
	}
	for _, c := range e.Cylinders {
		out.Cylinders = append(out.Cylinders, jcyl{[3]float64{c.Base.X, c.Base.Y, c.Base.Z}, c.Radius, c.Height, c.Kind.String()})
	}
	for _, s := range e.Spawns {
		out.Spawns = append(out.Spawns, jspawn{s.Name, [3]float64{s.Pos.X, s.Pos.Y, s.Pos.Z}, s.Yaw})
	}
	data, _ := json.Marshal(out)
	return data
}

// SpawnByName returns a spawn point (the first one if name is unknown).
func (e *Environment) SpawnByName(name string) Spawn {
	for _, s := range e.Spawns {
		if s.Name == name {
			return s
		}
	}
	return e.Spawns[0]
}

// TrianglePush implements softbody.TriCollider for vertical cylinders
// (poles, tree trunks): it finds the triangle point closest to the
// cylinder axis and reports how far it lies inside the cylinder.
func (e *Environment) TrianglePush(a, b, c Vec3) (Vec3, float64, [3]float64, float64, bool) {
	minX, maxX := math.Min(a.X, math.Min(b.X, c.X)), math.Max(a.X, math.Max(b.X, c.X))
	minY, maxY := math.Min(a.Y, math.Min(b.Y, c.Y)), math.Max(a.Y, math.Max(b.Y, c.Y))
	cx, cy := (minX+maxX)/2, (minY+maxY)/2
	for _, id := range e.cellProps(cx, cy) {
		if id >= 0 {
			continue
		}
		cyl := &e.Cylinders[-id-1]
		r := cyl.Radius
		if cyl.Base.X < minX-r || cyl.Base.X > maxX+r || cyl.Base.Y < minY-r || cyl.Base.Y > maxY+r {
			continue
		}
		p, w := closestOnTri2D(V(cyl.Base.X, cyl.Base.Y, 0), a, b, c)
		z := a.Z*w[0] + b.Z*w[1] + c.Z*w[2]
		if z < cyl.Base.Z || z > cyl.Base.Z+cyl.Height {
			continue
		}
		dx, dy := p.X-cyl.Base.X, p.Y-cyl.Base.Y
		d := math.Hypot(dx, dy)
		if d >= r || d < 1e-6 {
			continue
		}
		return V(dx/d, dy/d, 0), r - d, w, 0.5, true
	}
	return Vec3{}, 0, [3]float64{}, 0, false
}

// closestOnTri2D returns the point of triangle abc (projected onto XY)
// closest to p, and its barycentric weights.
func closestOnTri2D(p, a, b, c Vec3) (Vec3, [3]float64) {
	a2, b2, c2 := V(a.X, a.Y, 0), V(b.X, b.Y, 0), V(c.X, c.Y, 0)
	ab, ac, ap := b2.Sub(a2), c2.Sub(a2), p.Sub(a2)
	d1, d2 := ab.Dot(ap), ac.Dot(ap)
	if d1 <= 0 && d2 <= 0 {
		return a2, [3]float64{1, 0, 0}
	}
	bp := p.Sub(b2)
	d3, d4 := ab.Dot(bp), ac.Dot(bp)
	if d3 >= 0 && d4 <= d3 {
		return b2, [3]float64{0, 1, 0}
	}
	vc := d1*d4 - d3*d2
	if vc <= 0 && d1 >= 0 && d3 <= 0 {
		v := d1 / (d1 - d3)
		return a2.Add(ab.Scale(v)), [3]float64{1 - v, v, 0}
	}
	cp := p.Sub(c2)
	d5, d6 := ab.Dot(cp), ac.Dot(cp)
	if d6 >= 0 && d5 <= d6 {
		return c2, [3]float64{0, 0, 1}
	}
	vb := d5*d2 - d1*d6
	if vb <= 0 && d2 >= 0 && d6 <= 0 {
		w := d2 / (d2 - d6)
		return a2.Add(ac.Scale(w)), [3]float64{1 - w, 0, w}
	}
	va := d3*d6 - d5*d4
	if va <= 0 && (d4-d3) >= 0 && (d5-d6) >= 0 {
		w := (d4 - d3) / ((d4 - d3) + (d5 - d6))
		return b2.Add(c2.Sub(b2).Scale(w)), [3]float64{0, 1 - w, w}
	}
	den := 1 / (va + vb + vc)
	v, w := vb*den, vc*den
	return a2.Add(ab.Scale(v)).Add(ac.Scale(w)), [3]float64{1 - v - w, v, w}
}
