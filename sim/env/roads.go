package env

import (
	"math"

	. "openroad/sim/mathx"
)

// Road is a finished road centreline (z follows the built road surface).
type Road struct {
	Name    string // set for roads gameplay refers to; usually empty
	Pts     []Vec3
	Width   float64
	Surface SurfaceType
	// Main marks the main road network: asphalt roads at least
	// MainRoadWidth wide (highways, avenues, links between regions). Side
	// streets, back roads and tracks are not main roads.
	Main bool
	// Kind and Limit (m/s) classify the road for traffic; empty / zero:
	// guessed from width and surface (see network.go).
	Kind  string
	Limit float64
}

// MainRoadWidth is the minimum width of a main road (m).
const MainRoadWidth = 8

// RoadAt returns the road whose surface contains (x, y) — the nearest
// one if several overlap — and the distance to its centreline. It returns
// -1 when (x, y) is not on any road.
func (e *Environment) RoadAt(x, y float64) (int, float64) {
	best, bestD := -1, math.Inf(1)
	for i := range e.Roads {
		r := &e.Roads[i]
		half := r.Width / 2
		for s := 0; s+1 < len(r.Pts); s++ {
			a, b := r.Pts[s], r.Pts[s+1]
			if x < math.Min(a.X, b.X)-half || x > math.Max(a.X, b.X)+half ||
				y < math.Min(a.Y, b.Y)-half || y > math.Max(a.Y, b.Y)+half {
				continue
			}
			if d, _ := segDist(x, y, a, b); d <= half && d < bestD {
				best, bestD = i, d
			}
		}
	}
	return best, bestD
}

// OnMainRoad reports whether (x, y) is on a main road.
func (e *Environment) OnMainRoad(x, y float64) bool {
	i, _ := e.RoadAt(x, y)
	return i >= 0 && e.Roads[i].Main
}

// RoadPoint returns the point at fraction t (0..1 of its length) along
// road i and the unit direction of travel there.
func (e *Environment) RoadPoint(i int, t float64) (Vec3, Vec3) {
	pts := e.Roads[i].Pts
	total := 0.0
	for s := 0; s+1 < len(pts); s++ {
		total += pts[s].Dist(pts[s+1])
	}
	want := Clamp(t, 0, 1) * total
	for s := 0; s+1 < len(pts); s++ {
		l := pts[s].Dist(pts[s+1])
		if want <= l || s+2 == len(pts) {
			k := Clamp(want/math.Max(l, 1e-9), 0, 1)
			return pts[s].Add(pts[s+1].Sub(pts[s]).Scale(k)), pts[s+1].Sub(pts[s]).Norm()
		}
		want -= l
	}
	return pts[0], V(1, 0, 0)
}

// RoadByName returns the index of the named road, or -1.
func (e *Environment) RoadByName(name string) int {
	for i := range e.Roads {
		if e.Roads[i].Name == name {
			return i
		}
	}
	return -1
}

// Place returns the first point of a named place and whether it exists.
func (e *Environment) Place(name string) (Vec3, bool) {
	if p := e.Places[name]; len(p) > 0 {
		return p[0], true
	}
	return Vec3{}, false
}
