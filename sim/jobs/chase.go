package jobs

import (
	"fmt"
	"math"

	. "openroad/sim/mathx"
	"openroad/sim/missions"
	"openroad/sim/vehicle"
)

// The chase (Escape): the pursuer is an ordinary soft-body car (the black
// Vireo V6) driven by a simple but determined driver: it follows the route
// with the speed the bends allow, closes in hard, and, once it is near,
// drives straight at the player. It can be outrun, shaken off on the
// corners, crashed or left stuck. It catches the player by staying right
// on their bumper.

// Chase tuning.
const (
	chaseHold    = 3.0  // s: the pursuer waits this long at the start
	chaseGrip    = 0.62 // lateral g it dares in the bends
	chaseTop     = 44.0 // m/s
	caughtDist   = 6.0  // m: within this ...
	caughtTime   = 3.0  // s: ... for this long, and you are caught
	chaseRam     = 12.0 // m: nearer than this it follows your line, not the road
	chaseStuck   = 5.0  // s without moving and it is put back on the road
	chaseRespawn = 90.0 // m behind the player when put back
)

// progressAlong is how far along the route path a point is (m), searched
// from the path's start.
func progressAlong(path []Vec3, at []float64, p Vec3) float64 {
	k, _ := nearest(path, p)
	return at[k]
}

// chase drives the pursuer one frame and reports whether the player has
// been caught. pos and speed are the player's.
func (m *Manager) chase(c *Ctx, r *run, pos Vec3, speed float64, v *missions.View) bool {
	w := c.World
	path := r.route.Path
	if r.at == nil {
		r.at = make([]float64, len(path))
		for k := 1; k < len(path); k++ {
			r.at[k] = r.at[k-1] + math.Hypot(path[k].X-path[k-1].X, path[k].Y-path[k-1].Y)
		}
	}
	var cp Vec3
	var cs float64
	alive := w.With(r.chaser, func(cv *vehicle.Vehicle) {
		cp, cs = cv.Frame.C, cv.Frame.V.Len()
		if cv.Exploded || cv.PT.Engine.Health <= 0 || cv.Frame.Dir(V(0, 0, 1)).Z < 0.2 {
			r.chaserOut = true
		}
	})
	if !alive || r.chaserOut {
		if !r.chaserOut {
			r.chaserOut = true
		}
		if !r.toldOut {
			r.toldOut = true
			m.emit(missions.Event{Kind: "checkpoint", Mission: r.spec.ID, Text: "The black sedan is out of the race: get to the finish!"})
		}
		v.Status = "The black sedan is out of it"
		return false
	}
	me, him := progressAlong(path, r.at, pos), progressAlong(path, r.at, cp)
	gap := math.Hypot(cp.X-pos.X, cp.Y-pos.Y)
	r.closest = math.Min(r.closest, gap)
	if r.closest == 0 {
		r.closest = gap
	}
	// Caught: right on your bumper for a moment.
	if gap < caughtDist {
		r.caughtT += c.Dt
	} else {
		r.caughtT = math.Max(0, r.caughtT-c.Dt)
	}
	switch {
	case gap < 15:
		v.Warning = "The black sedan is on your bumper!"
	case gap < 40:
		v.Warning = fmt.Sprintf("Black sedan %.0f m behind", gap)
	}
	if v.Status == "" {
		v.Status = fmt.Sprintf("Black sedan: %.0f m behind", math.Max(0, me-him))
	}
	if r.caughtT > caughtTime {
		return true
	}
	// Stuck (in a wall, off the road): put it back on the route behind you.
	if cs < 1 && r.t > chaseHold+2 {
		r.stuckT += c.Dt
	} else {
		r.stuckT = 0
	}
	if r.stuckT > chaseStuck {
		r.stuckT = 0
		d := math.Max(0, me-chaseRespawn)
		k := 0
		for k < len(path)-2 && r.at[k] < d {
			k++
		}
		p := ground(w.Env, path[k])
		dir := path[k+1].Sub(path[k])
		w.Remove(r.chaser)
		if id, err := w.SpawnAt(r.spec.Chaser, p, math.Atan2(dir.Y, dir.X)); err == nil {
			r.chaser = id
			w.With(id, func(cv *vehicle.Vehicle) { cv.Lights.Head = true })
		}
		return false
	}
	w.With(r.chaser, func(cv *vehicle.Vehicle) {
		if r.t < chaseHold {
			cv.Input = vehicle.Input{Handbrake: 1}
			return
		}
		drivePursuer(cv, path, r.at, pos, speed, gap)
	})
	return false
}

// drivePursuer steers the pursuer: along the route (pure pursuit 10 m
// ahead) with a speed set by the bends over the next 200 m, or straight at
// the player once near and ahead of it; when close, it matches the
// player's speed plus a little, to stay on the bumper.
func drivePursuer(cv *vehicle.Vehicle, path []Vec3, at []float64, target Vec3, targetSpeed, gap float64) {
	c := cv.Frame.C
	f := cv.Frame.Dir(V(1, 0, 0))
	k, _ := nearest(path, c)
	tg := path[len(path)-1]
	for i := k; i < len(path); i++ {
		if math.Hypot(path[i].X-c.X, path[i].Y-c.Y) > 10 {
			tg = path[i]
			break
		}
	}
	toT := V(target.X-c.X, target.Y-c.Y, 0)
	ahead := toT.Dot(V(f.X, f.Y, 0)) > 0.5*toT.Len()
	if gap < chaseRam && ahead {
		tg = target
	}
	want := chaseTop
	acc := 0.0
	for i := k + 1; i+1 < len(path) && acc < 200; i++ {
		acc += math.Hypot(path[i].X-path[i-1].X, path[i].Y-path[i-1].Y)
		a, b, d := path[max(i-3, 0)], path[i], path[min(i+3, len(path)-1)]
		ang := math.Abs(math.Remainder(math.Atan2(d.Y-b.Y, d.X-b.X)-math.Atan2(b.Y-a.Y, b.X-a.X), 2*math.Pi))
		if l := math.Hypot(b.X-a.X, b.Y-a.Y) + math.Hypot(d.X-b.X, d.Y-b.Y); ang > 1e-3 {
			vc := math.Sqrt(chaseGrip * 9.81 * l / ang)
			want = math.Min(want, math.Sqrt(vc*vc+2*3.5*acc)) // it brakes for a bend in good time
		}
	}
	if gap < 20 && ahead {
		want = math.Min(want, targetSpeed+2) // on your tail, pushing
	}
	ang := math.Remainder(math.Atan2(tg.Y-c.Y, tg.X-c.X)-math.Atan2(f.Y, f.X), 2*math.Pi)
	sp := cv.ForwardSpeed()
	in := vehicle.Input{Throttle: Clamp((want-sp)*0.4, 0, 1), Steer: Clamp(ang*2.5, -1, 1)}
	if sp > want+1 {
		in = vehicle.Input{Brake: Clamp((sp-want)*0.3, 0, 1), Steer: Clamp(ang*2.5, -1, 1)}
	}
	if sp < -0.5 || (sp < 0.5 && math.Abs(ang) > 2) { // turned round: back up
		in = vehicle.Input{Brake: 0, Throttle: 0.6, Steer: -Clamp(ang*2.5, -1, 1)}
	}
	in.Steer = Clamp(in.Steer, -1, 1)
	cv.Input = in
}
