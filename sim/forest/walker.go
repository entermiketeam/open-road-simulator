// Package forest is the "Forest of the Forgotten" mode: the player can
// leave the Ridgeback and walk, and abandoned ghost cars wait in the
// clearings. Approached on foot they are only old wrecks that creak and
// flicker. Sit inside one and, rarely, it starts by itself; a car that has
// started once can be repaired, and once repaired enough it answers to the
// player as an alternative vehicle — one that never quite feels right.
package forest

import (
	"math"

	"openroad/sim/env"
	. "openroad/sim/mathx"
)

// Walking.
const (
	EyeHeight  = 1.65
	WalkSpeed  = 1.6 // m/s
	RunSpeed   = 3.8
	bodyRadius = 0.3
	// DoorReach is how close (m) to a vehicle's side the player must be
	// to climb in.
	DoorReach = 1.3
)

// Walker is the player on foot: a kinematic capsule that follows the
// ground and is pushed out of trees, buildings and vehicles.
type Walker struct {
	Pos Vec3    // feet
	Yaw float64 // facing (rad)
}

// Footprint is a vehicle's plan-view box for walker collision.
type Footprint struct {
	ID       int32
	C        Vec3
	Fwd      Vec3 // unit forward (plan view)
	HalfLen  float64
	HalfWide float64
}

// local returns p in the footprint's plan coordinates.
func (f *Footprint) local(p Vec3) (float64, float64) {
	d := V(p.X-f.C.X, p.Y-f.C.Y, 0)
	fx, fy := f.Fwd.X, f.Fwd.Y
	return d.X*fx + d.Y*fy, -d.X*fy + d.Y*fx
}

// Gap is the plan-view distance from p to the footprint's edge (<0 inside).
func (f *Footprint) Gap(p Vec3) float64 {
	x, y := f.local(p)
	dx, dy := math.Abs(x)-f.HalfLen, math.Abs(y)-f.HalfWide
	if dx < 0 && dy < 0 {
		return math.Max(dx, dy)
	}
	return math.Hypot(math.Max(dx, 0), math.Max(dy, 0))
}

// Step moves the walker. fwd/side are -1..1 (forward, left), run sprints,
// yaw is the look direction the movement is relative to.
func (wk *Walker) Step(e *env.Environment, cars []Footprint, fwd, side float64, run bool, yaw, dt float64) {
	wk.Yaw = yaw
	dir := V(math.Cos(yaw)*fwd-math.Sin(yaw)*side, math.Sin(yaw)*fwd+math.Cos(yaw)*side, 0)
	if l := dir.Len(); l > 1 {
		dir = dir.Scale(1 / l)
	}
	speed := WalkSpeed
	if run {
		speed = RunSpeed
	}
	// Uphill is slower; too steep is a wall.
	next := wk.Pos.Add(dir.Scale(speed * dt))
	rise := e.Terrain.Height(next.X, next.Y) - e.Terrain.Height(wk.Pos.X, wk.Pos.Y)
	if step := speed * dt; step > 0 && rise/step > 0.9 {
		next = wk.Pos
	}
	wk.Pos = next
	wk.resolve(e, cars)
	wk.Pos.Z = e.Terrain.Height(wk.Pos.X, wk.Pos.Y)
}

// resolve pushes the walker out of props and vehicles.
func (wk *Walker) resolve(e *env.Environment, cars []Footprint) {
	for it := 0; it < 3; it++ {
		moved := false
		for _, h := range []float64{0.5, 1.3} {
			p := V(wk.Pos.X, wk.Pos.Y, e.Terrain.Height(wk.Pos.X, wk.Pos.Y)+h)
			for _, c := range e.SideContacts(p, bodyRadius, nil) {
				n := V(c.Normal.X, c.Normal.Y, 0)
				if l := n.Len(); l > 1e-6 {
					wk.Pos = wk.Pos.Add(n.Scale(c.Depth / l))
					moved = true
				}
			}
		}
		for i := range cars {
			f := &cars[i]
			x, y := f.local(wk.Pos)
			ox, oy := f.HalfLen+bodyRadius-math.Abs(x), f.HalfWide+bodyRadius-math.Abs(y)
			if ox <= 0 || oy <= 0 {
				continue
			}
			// Push out along the shallower axis.
			var push Vec3
			if ox < oy {
				push = f.Fwd.Scale(math.Copysign(ox, x))
			} else {
				push = V(-f.Fwd.Y, f.Fwd.X, 0).Scale(math.Copysign(oy, y))
			}
			wk.Pos = wk.Pos.Add(V(push.X, push.Y, 0))
			moved = true
		}
		if !moved {
			return
		}
	}
}
