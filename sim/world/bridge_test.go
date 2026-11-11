package world

import (
	"math"
	"testing"

	"openroad/sim/env"
	. "openroad/sim/mathx"
	"openroad/sim/vehicle"
)

// roadAround is the stretch of a bridge's road from `margin` m before the
// bridge to `margin` m after it.
func roadAround(e *env.Environment, b env.Bridge, margin float64) []Vec3 {
	pts := e.Roads[b.Road].Pts
	nearest := func(p Vec3) int {
		bi, bd := 0, math.Inf(1)
		for i, q := range pts {
			if d := math.Hypot(q.X-p.X, q.Y-p.Y); d < bd {
				bi, bd = i, d
			}
		}
		return bi
	}
	i0, i1 := nearest(b.Path[0]), nearest(b.Path[len(b.Path)-1])
	if i0 > i1 {
		i0, i1 = i1, i0
	}
	for d := 0.0; i0 > 0 && d < margin; i0-- {
		d += math.Hypot(pts[i0].X-pts[i0-1].X, pts[i0].Y-pts[i0-1].Y)
	}
	for d := 0.0; i1 < len(pts)-1 && d < margin; i1++ {
		d += math.Hypot(pts[i1+1].X-pts[i1].X, pts[i1+1].Y-pts[i1].Y)
	}
	return pts[i0 : i1+1]
}

// Every bridge on every map can be driven over at 30 km/h, both ways, by
// an ordinary saloon, a low sports car and the three-wheeled Sparrow: from
// 8 m before the bridge to 8 m after it, no getting stuck at the ramps, no
// launch off a step, no heavy lean, no damage.
func TestBridgesAreDrivable(t *testing.T) {
	n := 0
	for _, mapName := range env.MapNames {
		e, _ := env.Build(mapName)
		for bi, b := range e.Bridges {
			path := roadAround(e, b, 30)
			for dir := 0; dir < 2; dir++ {
				if dir == 1 {
					rev := make([]Vec3, len(path))
					for i, p := range path {
						rev[len(path)-1-i] = p
					}
					path = rev
				}
				// The bridge zone: from 8 m before one ramp's foot to 8 m past the other's.
				near := func(c Vec3) bool {
					for _, p := range b.Path {
						if math.Hypot(p.X-c.X, p.Y-c.Y) < 8+b.Width/2 {
							return true
						}
					}
					return false
				}
				far := b.Path[len(b.Path)-1]
				if dir == 1 {
					far = b.Path[0]
				}
				for _, car := range []string{"sedan", "sports", "sparrow"} {
					n++
					w, _ := New(mapName)
					d0 := path[1].Sub(path[0])
					id, _ := w.SpawnAt(car, path[0], math.Atan2(d0.Y, d0.X))
					w.Step(1)
					ok, entered, minUp, dmg0, dmg := false, false, 1.0, -1.0, 0.0
					for tm := 0.0; tm < 50; tm += 0.02 {
						w.With(id, func(v *vehicle.Vehicle) {
							c := v.Frame.C
							// Pure pursuit along the road, 7 m ahead.
							k := 0
							for i := range path {
								if math.Hypot(path[i].X-c.X, path[i].Y-c.Y) < math.Hypot(path[k].X-c.X, path[k].Y-c.Y) {
									k = i
								}
							}
							tg := path[len(path)-1]
							for i := k; i < len(path); i++ {
								if math.Hypot(path[i].X-c.X, path[i].Y-c.Y) > 7 {
									tg = path[i]
									break
								}
							}
							f := v.Frame.Dir(V(1, 0, 0))
							ang := math.Remainder(math.Atan2(tg.Y-c.Y, tg.X-c.X)-math.Atan2(f.Y, f.X), 2*math.Pi)
							v.Input = vehicle.Input{Throttle: Clamp((8.3-v.ForwardSpeed())*0.4, 0, 1), Steer: Clamp(ang*2.5, -1, 1)}
							if v.ForwardSpeed() > 9.5 {
								v.Input.Brake = 0.3
							}
							if near(c) {
								if !entered {
									entered, dmg0 = true, v.Damage.Overall
								}
								minUp = math.Min(minUp, v.Frame.Dir(V(0, 0, 1)).Z)
								dmg = v.Damage.Overall - dmg0
							}
							ok = entered && math.Hypot(far.X-c.X, far.Y-c.Y) > 10+b.Width && !near(c)
						})
						if ok {
							break
						}
						w.Step(0.02)
					}
					if !ok || minUp < 0.9 || dmg > 0.02 {
						t.Errorf("%s bridge %d (%s, direction %d): across %v, min up %.2f, damage on the bridge %.3f", mapName, bi, car, dir, ok, minUp, dmg)
					}
				}
			}
		}
	}
	if n == 0 {
		t.Fatal("no bridges found")
	}
	t.Logf("%d bridge crossings driven", n)
}
