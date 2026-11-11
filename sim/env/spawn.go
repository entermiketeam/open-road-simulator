package env

import (
	"math"

	. "openroad/sim/mathx"
)

// Safe spawning. A map's named spawn points are where the player is put;
// on rough maps some sit on a steep bank, in mud or nose-first into a rock,
// where an ordinary car can't get going. SafeSpawn keeps a spawn that is
// already good and otherwise moves it to the nearest good place: level
// over a car's footprint, firm, dry, clear of props all round and with
// room to drive off ahead.

// Spawn acceptance limits.
const (
	spawnMaxPitch = 5.0  // deg along the car
	spawnMaxRoll  = 4.0  // deg across it
	spawnMaxStep  = 0.3  // m: height spread under the footprint (kerbs, ruts)
	spawnSearch   = 45.0 // m: how far from the nominal point to look
)

// SafeSpawn returns s, or the nearest good place near it (see above). If
// there is no firm ground within reach (a field of dunes), level sand or
// mud will do.
func (e *Environment) SafeSpawn(s Spawn) Spawn {
	if ok, _ := e.spawnCost(s.Pos, s.Yaw, s.Pos.Z, false); ok {
		return e.grounded(s)
	}
	for _, pass := range []struct {
		reach float64
		soft  bool
	}{{spawnSearch, false}, {150, false}, {spawnSearch, true}} {
		if best, ok := e.searchSpawn(s, pass.reach, pass.soft); ok {
			return e.grounded(best)
		}
	}
	return e.grounded(s)
}

// searchSpawn looks outwards from s for the best acceptable place.
func (e *Environment) searchSpawn(s Spawn, reach float64, soft bool) (Spawn, bool) {
	best, bestCost := s, math.Inf(1)
	yaws := []float64{s.Yaw, s.Yaw + math.Pi/2, s.Yaw - math.Pi/2, s.Yaw + math.Pi}
	for r := 2.0; r <= reach; r += 2 {
		n := int(math.Max(8, 2*math.Pi*r/2.5))
		for k := 0; k < n; k++ {
			a := 2 * math.Pi * float64(k) / float64(n)
			p := s.Pos.Add(V(r*math.Cos(a), r*math.Sin(a), 0))
			for yi, yaw := range yaws {
				ok, c := e.spawnCost(p, yaw, s.Pos.Z, soft)
				if !ok {
					continue
				}
				c += r + 4*float64(yi>>1+yi&1) // nearer and facing the intended way is better
				if c < bestCost {
					best, bestCost = Spawn{Name: s.Name, Pos: p, Yaw: yaw}, c
				}
			}
		}
		if bestCost < r+2 { // nothing further out can beat this
			break
		}
	}
	return best, !math.IsInf(bestCost, 1)
}

// grounded puts a spawn on the drivable surface below it.
func (e *Environment) grounded(s Spawn) Spawn {
	s.Pos.Z = e.Ground(s.Pos.Add(V(0, 0, 3))).Point.Z
	return s
}

// spawnCost reports whether a car can start at p facing yaw (soft: sand
// and mud allowed), and how good the place is (lower is better). ref is
// the nominal spawn height: the ground probe starts above it, so spawns on
// decks and docks work.
func (e *Environment) spawnCost(p Vec3, yaw, ref float64, soft bool) (bool, float64) {
	if x0, y0, x1, y1 := e.Terrain.Bounds(); p.X < x0+20 || p.X > x1-20 || p.Y < y0+20 || p.Y > y1-20 {
		return false, 0
	}
	f := V(math.Cos(yaw), math.Sin(yaw), 0)
	l := V(-f.Y, f.X, 0)
	top := math.Max(ref, e.Terrain.Height(p.X, p.Y)) + 3
	ground := func(q Vec3) GroundHit { return e.Ground(V(q.X, q.Y, top)) }
	c := ground(p)
	if (c.Surface == Mud || c.Surface == Sand) && !soft {
		return false, 0
	}
	if w, wet := e.WaterLevel(p.X, p.Y); wet && w > c.Point.Z-0.1 {
		return false, 0
	}
	// Level under the footprint (a 5 m x 2 m car).
	var zs [3][3]float64
	lo, hi := math.Inf(1), math.Inf(-1)
	for i, a := range []float64{-2.5, 0, 2.5} {
		for j, b := range []float64{-1, 0, 1} {
			z := ground(p.Add(f.Scale(a)).Add(l.Scale(b))).Point.Z
			zs[i][j] = z
			lo, hi = math.Min(lo, z), math.Max(hi, z)
		}
	}
	pitch := math.Atan(math.Abs(zs[2][1]-zs[0][1])/5) * 180 / math.Pi
	roll := math.Atan(math.Abs(zs[1][2]-zs[1][0])/2) * 180 / math.Pi
	if pitch > spawnMaxPitch || roll > spawnMaxRoll || hi-lo > spawnMaxStep {
		return false, 0
	}
	// Clear of props around the car and for a few car lengths ahead, with
	// no wall of terrain in the way.
	clear := func(q Vec3, r float64) bool {
		z := ground(q).Point.Z
		return len(e.SideContacts(V(q.X, q.Y, z+0.9), r, nil)) == 0
	}
	for _, a := range []float64{-3, 0, 3} {
		for _, b := range []float64{-1.5, 1.5} {
			if !clear(p.Add(f.Scale(a)).Add(l.Scale(b)), 0.9) {
				return false, 0
			}
		}
	}
	cost := pitch + roll
	for _, a := range []float64{6, 10, 14} {
		q := p.Add(f.Scale(a))
		if !clear(q, 1.2) {
			return false, 0
		}
		if dz := ground(q).Point.Z - c.Point.Z; math.Abs(dz) > 0.15*a {
			return false, 0 // a bank steeper than ~8° right ahead
		}
	}
	switch c.Surface {
	case Asphalt, Concrete:
	case Gravel, Dirt:
		cost += 1
	default: // grass
		cost += 3
	}
	return true, cost
}
