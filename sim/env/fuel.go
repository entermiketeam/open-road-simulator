package env

import (
	"math"

	. "openroad/sim/mathx"
)

// Petrol stations: a canopy on four posts over two pumps, beside a road,
// with a small shop behind. They are placed automatically on flat, clear
// ground next to the longest roads (at most one per ~2.5 km of road, up to
// four per map); maps without roads get one near a spawn point. The pumps
// are the place "fuel": a vehicle stopped close to one can be refuelled.

// FuelReach is how close (m) a vehicle's centre must be to a pump.
const FuelReach = 7.0

// addFuelStations places the stations (call after the props are built;
// it re-finalizes the broadphase).
func (e *Environment) addFuelStations() {
	if e.Name == "forgotten_forest" {
		return
	}
	if e.Places == nil {
		e.Places = map[string][]Vec3{}
	}
	type cand struct {
		p, t Vec3 // road point, along the road
		half float64
	}
	var cands []cand
	total := 0.0
	order := make([]int, len(e.Roads))
	for i := range order {
		order[i] = i
	}
	length := func(r *Road) float64 {
		l := 0.0
		for k := 1; k < len(r.Pts); k++ {
			l += r.Pts[k].Dist(r.Pts[k-1])
		}
		return l
	}
	for i := range e.Roads {
		total += length(&e.Roads[i])
	}
	for a := 0; a < len(order); a++ { // longest roads first
		for b := a + 1; b < len(order); b++ {
			if length(&e.Roads[order[b]]) > length(&e.Roads[order[a]]) {
				order[a], order[b] = order[b], order[a]
			}
		}
	}
	for _, ri := range order {
		r := &e.Roads[ri]
		if r.Width < 3.5 {
			continue
		}
		for _, f := range []float64{0.3, 0.7, 0.5, 0.15, 0.85, 0.4, 0.6, 0.25, 0.75, 0.1, 0.9, 0.35, 0.65, 0.05, 0.95, 0.2, 0.8, 0.45, 0.55} {
			p, t := e.RoadPoint(ri, f)
			cands = append(cands, cand{p, t, r.Width / 2})
		}
	}
	for _, s := range e.Spawns { // maps without suitable roads: around the spawns
		for k := 0; k < 8; k++ {
			a := s.Yaw + float64(k)*math.Pi/4
			for _, r := range []float64{30, 55} {
				cands = append(cands, cand{s.Pos.Add(V(math.Cos(a), math.Sin(a), 0).Scale(r)), V(math.Cos(s.Yaw), math.Sin(s.Yaw), 0), 4})
			}
		}
	}
	want := max(1, min(4, int(total/2500)+1))
	placed := 0
	for _, c := range cands {
		if placed >= want {
			break
		}
		t := V(c.t.X, c.t.Y, 0).Norm()
		for _, side := range []float64{-1, 1} { // right-hand side first
			n := V(t.Y, -t.X, 0).Scale(-side)
			ctr := c.p.Add(n.Scale(c.half + 8))
			if !e.stationFits(ctr, t, n) {
				continue
			}
			e.buildStation(ctr, t, n)
			placed++
			break
		}
	}
	e.Finalize()
}

// stationFits checks the ground under a station: on land, fairly flat,
// clear of props, roads (other than the one it serves) and other stations.
func (e *Environment) stationFits(c, t, n Vec3) bool {
	minX, minY, maxX, maxY := e.Terrain.Bounds()
	h0 := e.Terrain.Height(c.X, c.Y)
	for _, p := range e.Places["fuel"] {
		if math.Hypot(p.X-c.X, p.Y-c.Y) < 150 {
			return false
		}
	}
	for a := -9.0; a <= 9; a += 3 {
		for b := -5.0; b <= 13; b += 3 {
			p := c.Add(t.Scale(a)).Add(n.Scale(b))
			if p.X < minX+30 || p.Y < minY+30 || p.X > maxX-30 || p.Y > maxY-30 {
				return false
			}
			h := e.Terrain.Height(p.X, p.Y)
			if math.Abs(h-h0) > 1.8 {
				return false
			}
			if _, wet := e.WaterLevel(p.X, p.Y); wet {
				return false
			}
			if len(e.SideContacts(V(p.X, p.Y, h+1.2), 2.2, nil)) > 0 {
				return false
			}
			if b > -4 {
				if ri, _ := e.RoadAt(p.X, p.Y); ri >= 0 {
					return false
				}
			}
		}
	}
	return true
}

// buildStation adds the canopy, posts, pumps and shop around c.
func (e *Environment) buildStation(c, t, n Vec3) {
	g := func(p Vec3) float64 { return e.Terrain.Height(p.X, p.Y) }
	yaw := math.Atan2(t.Y, t.X)
	q := QuatFromYaw(yaw)
	z := g(c)
	e.AddBox(V(c.X, c.Y, z+5.2), V(7, 4.5, 0.3), q, Concrete, KindRoof)
	for _, a := range []float64{-5.5, 5.5} {
		for _, b := range []float64{-3, 3} {
			p := c.Add(t.Scale(a)).Add(n.Scale(b))
			e.AddCylinder(V(p.X, p.Y, g(p)), 0.2, 5.0, KindPole)
		}
	}
	for _, a := range []float64{-2.5, 2.5} {
		p := c.Add(t.Scale(a))
		e.AddBox(V(p.X, p.Y, g(p)+0.8), V(0.45, 0.35, 0.8), q, Concrete, KindBarrier)
		e.Places["fuel"] = append(e.Places["fuel"], V(p.X, p.Y, g(p)))
	}
	s := c.Add(n.Scale(10))
	e.AddBox(V(s.X, s.Y, g(s)+1.8), V(5, 3.5, 1.8), q, Concrete, KindBuilding)
}

// NearestFuel returns the nearest pump to p and the plan distance to it
// (ok false if the map has none).
func (e *Environment) NearestFuel(p Vec3) (Vec3, float64, bool) {
	best, bd := Vec3{}, math.Inf(1)
	for _, f := range e.Places["fuel"] {
		if d := math.Hypot(f.X-p.X, f.Y-p.Y); d < bd {
			best, bd = f, d
		}
	}
	return best, bd, !math.IsInf(bd, 1)
}
