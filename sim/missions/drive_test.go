package missions

import (
	"math"
	"testing"

	"openroad/sim/env"
	. "openroad/sim/mathx"
	"openroad/sim/progress"
	"openroad/sim/vehicle"
	"openroad/sim/world"
)

// These tests drive the secret missions with a simple autopilot in the
// full physics simulation, proving each one is actually drivable.

// bot follows a path with pure-pursuit steering and a speed controller.
type bot struct {
	path  []Vec3
	speed []float64 // target speed (m/s) towards each path point
	i     int
}

func (b *bot) control(v *vehicle.Vehicle) (done bool) {
	pos := v.Frame.C
	// Advance past waypoints we've reached or passed.
	for b.i < len(b.path) {
		to := b.path[b.i].Sub(pos)
		to.Z = 0
		passed := false
		if b.i > 0 { // beyond the end of the current segment
			seg := b.path[b.i].Sub(b.path[b.i-1])
			passed = to.X*seg.X+to.Y*seg.Y < 0
		}
		if to.Len() < 2.5 || passed {
			b.i++
			continue
		}
		break
	}
	if b.i >= len(b.path) {
		v.Input = vehicle.Input{Brake: 1}
		return true
	}
	speed := v.ForwardSpeed()
	look := Clamp(speed*0.7, 3, 25)
	// Project onto the current segment, then walk the look-ahead distance
	// along the path from there.
	from := pos
	if b.i > 0 {
		a, c := b.path[b.i-1], b.path[b.i]
		ac := c.Sub(a)
		k := Clamp(((pos.X-a.X)*ac.X+(pos.Y-a.Y)*ac.Y)/math.Max(ac.X*ac.X+ac.Y*ac.Y, 1e-9), 0, 1)
		from = a.Add(ac.Scale(k))
	}
	target := b.path[b.i]
	rem := look
	cur := from
	for k := b.i; k < len(b.path); k++ {
		seg := horiz(cur, b.path[k])
		if seg >= rem {
			target = cur.Add(b.path[k].Sub(cur).Scale(rem / seg))
			break
		}
		target, rem, cur = b.path[k], rem-seg, b.path[k]
	}
	local := v.Frame.Q.Conj().Rotate(target.Sub(pos))
	alpha := math.Atan2(local.Y, local.X)
	ld := math.Max(math.Hypot(local.X, local.Y), 1)
	delta := math.Atan(2 * v.Def.Shape.Wheelbase * math.Sin(alpha) / ld)
	want := b.speed[b.i]
	in := vehicle.Input{Steer: Clamp(delta/v.Def.MaxSteer, -1, 1)}
	if speed < want {
		in.Throttle = Clamp((want-speed)*0.6, 0, 1)
	} else {
		in.Brake = Clamp((speed-want)*0.25, 0, 1)
	}
	v.Input = in
	return false
}

type drive struct {
	t     *testing.T
	w     *world.World
	id    int32
	m     *Manager
	prog  *progress.Store
	ach   fakeAch
	ev    []Event
	view  View
	time  float64
	trace bool
	fine  bool
}

func newDrive(t *testing.T, def string, pos Vec3, yaw float64) *drive {
	w, err := world.New(Map)
	if err != nil {
		t.Fatal(err)
	}
	id, err := w.SpawnAt(def, pos, yaw)
	if err != nil {
		t.Fatal(err)
	}
	prog := progress.Open("")
	ach := fakeAch{}
	w.SetHour(23)
	return &drive{t: t, w: w, id: id, m: New(prog, ach), prog: prog, ach: ach}
}

// run steps physics + missions with the bot until done or timeout.
func (d *drive) run(b *bot, timeout float64, stop func() bool) {
	for d.time = 0; d.time < timeout; d.time += 0.01 {
		var p *Player
		var steer float64
		d.w.With(d.id, func(v *vehicle.Vehicle) {
			b.control(v)
			p = PlayerOf(v)
			steer = v.Input.Steer
		})
		d.w.Step(0.01)
		v, ev := d.m.Update(Ctx{Env: d.w.Env, Map: Map, Night: world.IsNight(d.w.Hour()), Dt: 0.01, Player: p})
		d.view = v
		d.ev = append(d.ev, ev...)
		if d.trace && (int(d.time*100)%300 == 0 || d.fine && int(d.time*100)%50 == 0 && p.Pos.Y > -460 && p.Pos.Y < -280) {
			d.t.Logf("t=%5.1f pos %6.1f %6.1f %5.1f speed %5.1f km/h wp %d limit %.1f el %.1f steer %.2f dmg %.2f fwd %.2f %.2f", d.time, p.Pos.X, p.Pos.Y, p.Pos.Z, p.Speed()*3.6, b.i, v.Limit, v.Elapsed, steer, p.Damage, p.Fwd.X, p.Fwd.Y)
		}
		if stop != nil && stop() {
			return
		}
	}
}

func (d *drive) has(kind, id string) bool {
	for _, e := range d.ev {
		if e.Kind == kind && (id == "" || e.Mission == id || e.ID == id) {
			return true
		}
	}
	return false
}

func (d *drive) failure() string {
	for _, e := range d.ev {
		if e.Kind == "failed" {
			return e.Text
		}
	}
	return ""
}

func (d *drive) where() Vec3 {
	var p Vec3
	d.w.With(d.id, func(v *vehicle.Vehicle) { p = v.Frame.C })
	return p
}

// alleyPath is a line through the Sparrow course (block-local x, y, z).
func alleyPath(gates []Vec3) ([]Vec3, []float64) {
	bx, by := gates[1].X+10, gates[1].Y+22 // block centre (gate 1 is at local (-10, -22))
	g0 := gates[0].Z
	type wp struct{ x, y, z, v float64 }
	const R = 2.3
	pts := []wp{
		{-35, -22, 0, 4}, {-29, -22, 0, 4}, {-24, -21.5, 0, 3}, {-21, -21.9, 0, 3}, {-18, -22.4, 0, 3},
		{-14, -22.5, 0, 3}, {-11, -22, 0, 3}, {-6, -21, 0, 3}, {-1, -19.5, 0, 3}, {2, -17, 0, 3},
		{2, -15, 0, 4}, {2, -8, R, 3}, {2, -2, R, 3}, {2, 5, R, 3}, {2.5, 8, R, 2.5}, {5, 9.5, R, 2.5},
		{10, 9.5, R, 3}, {15, 9.5, R, 3}, {22, 9.5, R, 3}, {24.5, 9, R, 2.5}, {26, 7, R, 2.5},
		{26, 3, R, 2.5}, {26, -3, 0, 3}, {26, -9, 0, 3}, {28, -13, 0, 3}, {35, -14, 0, 4}, {40, -14, 0, 3},
	}
	var path []Vec3
	var speed []float64
	for _, p := range pts {
		path = append(path, V(bx+p.x, by+p.y, g0+p.z))
		speed = append(speed, p.v)
	}
	return path, speed
}

func TestDriveSparrowChallenge(t *testing.T) {
	if testing.Short() {
		t.Skip("long physics drive")
	}
	e := world0(t)
	gates := e.Places["alley_course"]
	path, speed := alleyPath(gates)
	for i := range speed {
		speed[i] *= 1.4 // a confident (not reckless) pace
	}
	d := newDrive(t, SparrowDef, path[0].Add(V(-6, 0, 0)), 0)
	d.prog.AddDistance(SparrowDef, SparrowUnlockKm)
	b := &bot{path: path, speed: speed}
	d.run(b, 90, func() bool { return d.has("completed", "") || d.has("failed", "") })
	t.Logf("Sparrow course: %.1f s (limit %.0f s), stage reached %v, at %v, events %+v", d.time, sparrowLimit, b.i, d.where(), d.ev)
	if !d.has("completed", SparrowChallenge) {
		t.Fatalf("the bot could not finish the Sparrow Challenge: %q", d.failure())
	}
	if !d.prog.Has(RewardSparrowTuned) || !d.ach[AchBirdOfPrey] {
		t.Fatal("rewards missing")
	}
}

func TestDriveGhostRide(t *testing.T) {
	if testing.Short() {
		t.Skip("long physics drive")
	}
	e := world0(t)
	hw := e.RoadByName(ghostRoad)
	var path []Vec3
	for f := 0.04; f <= 1.0; f += 0.005 {
		p, _ := e.RoadPoint(hw, f)
		path = append(path, p)
	}
	speed := racingSpeeds(path, 0.85*9.81, 6, 90)
	minR := math.Inf(1)
	for i := 3; i+3 < len(path); i++ {
		minR = math.Min(minR, turnRadius(path[i-3], path[i], path[i+3]))
	}
	t.Logf("highway: tightest bend radius %.0f m", minR)
	start, dir := e.RoadPoint(hw, 0.03)
	d := newDrive(t, "sports", start, math.Atan2(dir.Y, dir.X))
	b := &bot{path: path, speed: speed}
	d.run(b, 80, func() bool { return d.has("completed", "") || d.has("failed", "") })
	t.Logf("Ghost Ride: finished=%v after %.1f s total, events %+v", d.has("completed", GhostRide), d.time, d.ev)
	if !d.has("discovered", GhostRide) || !d.has("started", GhostRide) {
		t.Fatal("the sports car flat out at night should find the ghost gate")
	}
	if !d.has("completed", GhostRide) {
		t.Fatalf("a sports car flat out should beat the ghost: %q", d.failure())
	}
	if !d.ach[AchInvisibleDriver] || !d.prog.Has(RewardSpectralExhaust) {
		t.Fatal("rewards missing")
	}
}

func TestDriveNightCourier(t *testing.T) {
	if testing.Short() {
		t.Skip("long physics drive")
	}
	e := world0(t)
	contact, _ := e.Place("courier_contact")
	d := newDrive(t, "sedan", contact.Add(V(-12, 0, 0)), 0)
	// Pull up next to the contact and wait.
	b := &bot{path: []Vec3{contact.Add(V(-3, 0, 0))}, speed: []float64{3}}
	d.run(b, 15, func() bool { return d.m.Active() == NightCourier })
	if d.m.Active() != NightCourier {
		t.Fatalf("stopping by the contact should start the delivery (at %v)", d.where())
	}
	var path []Vec3
	var speed []float64
	for _, wp := range courierRoute {
		path = append(path, V(wp[0], wp[1], 0))
		speed = append(speed, 13)
	}
	speed[len(speed)-1] = 4
	b = &bot{path: path, speed: speed}
	d.run(b, 200, func() bool { return d.has("completed", "") || d.has("failed", "") })
	t.Logf("Night Courier: %.1f s, at %v, events %+v", d.time, d.where(), d.ev)
	if !d.has("completed", NightCourier) {
		t.Fatalf("the off-main-road route should deliver: %q", d.failure())
	}
}

func world0(t *testing.T) *env.Environment { return owEnv() }

// turnRadius is the radius of the circle through three points (plan view).
func turnRadius(a, b, c Vec3) float64 {
	ab, bc, ca := horiz(a, b), horiz(b, c), horiz(c, a)
	cross := math.Abs((b.X-a.X)*(c.Y-a.Y) - (b.Y-a.Y)*(c.X-a.X))
	if cross < 1e-9 {
		return math.Inf(1)
	}
	return ab * bc * ca / (2 * cross)
}

// racingSpeeds limits speed by curvature (lateral accel aLat) and then by
// braking (aBrake) ahead of each bend.
func racingSpeeds(path []Vec3, aLat, aBrake, vmax float64) []float64 {
	n := len(path)
	v := make([]float64, n)
	for i := range v {
		v[i] = vmax
		if i >= 3 && i+3 < n {
			v[i] = math.Min(vmax, math.Sqrt(aLat*turnRadius(path[i-3], path[i], path[i+3])))
		}
	}
	for i := n - 2; i >= 0; i-- {
		v[i] = math.Min(v[i], math.Sqrt(v[i+1]*v[i+1]+2*aBrake*horiz(path[i], path[i+1])))
	}
	return v
}
