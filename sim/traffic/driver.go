package traffic

import (
	"math"
	"strings"

	"openroad/sim/env"
	. "openroad/sim/mathx"
	"openroad/sim/vehicle"
)

// Car is one AI-driven traffic vehicle and its driver.
type Car struct {
	ID    int32      `json:"id"`
	Def   string     `json:"def"`
	Paint [3]float32 `json:"paint"`
	Tint  bool       `json:"tint"`  // Paint applies (else the factory livery)
	State string     `json:"state"` // drive | wait | crashed | wreck | reverse

	m                *Manager
	road, dir, lane  int
	s                float64
	off              float64 // current lateral offset from the centreline (m)
	laneTo           int
	plan             *turn
	speedK, headway  float64
	latA, decel      float64
	heavy            bool
	thr, brk         float64
	steer            float64
	stuckT, revT     float64
	stuckN           int
	crashT, lostT    float64
	lastDamage, dmgT float64
	laneT            float64 // time since the last lane change
	halfLen, halfW   float64
	// Distant cars are not simulated: they glide along their lane
	// (kinematic) at kspeed, rideH above the road, until they come back
	// within physicsNear of the player.
	kin                 bool
	physOK              bool // within the budget of simulated traffic cars
	kspeed, rideH       float64
	wheelbase, steerMax float64
}

// turn is the exit a driver chose at the next junction.
type turn struct {
	junction  int
	road, dir int
	s         float64
	lane      int
	sharp     bool // a real turn (slow down)
	uturn     bool // dead end: turn round
}

func newCar(m *Manager, id int32, pk pick, road int, s float64, dir, lane int) *Car {
	r := m.rng
	c := &Car{ID: id, Def: pk.def, Tint: pk.paint, State: "drive", m: m, road: road, dir: dir, lane: lane, laneTo: lane, s: s,
		speedK:  Clamp(1+0.08*r.NormFloat64(), 0.82, 1.18),
		headway: 1.2 + r.Float64()*1.0,
		latA:    2.4 + r.Float64()*1.3,
		decel:   3.2 + r.Float64()*1.2,
	}
	c.Paint = palette[r.Intn(len(palette))]
	c.heavy = strings.HasPrefix(pk.def, "truck") || pk.def == "bus"
	if c.heavy {
		c.latA, c.decel, c.speedK = 1.6+r.Float64()*0.5, 2.6, c.speedK*0.88
		c.headway += 0.8
	}
	c.off = m.net.LaneOffset(road, lane)
	m.w.With(id, func(v *vehicle.Vehicle) {
		sh := v.Def.Shape
		c.halfLen = (sh.Wheelbase + sh.FrontOverhang + sh.RearOverhang) / 2
		c.halfW = sh.HalfWidth
		c.wheelbase, c.steerMax = sh.Wheelbase, v.Def.MaxSteer
		c.lastDamage = v.Damage.Overall
	})
	return c
}

// cruise is the driver's preferred speed on a road (m/s).
func (c *Car) cruise(rn *env.RoadNet) float64 {
	return rn.Limit * c.speedK * speedK[c.m.set.Speed]
}

// ------------------------------------------------------------- the path --

// nextJunction returns the next junction ahead on the current road and
// the distance to it (along the road), or -1.
func (c *Car) nextJunction() (int, float64) {
	n := c.m.net
	rn := &n.Roads[c.road]
	best, bd := -1, math.Inf(1)
	for k, js := range rn.JS {
		d := (js - c.s) * float64(c.dir)
		if rn.Closed && d < 0.5 {
			d += rn.Len
		}
		if d > 0.5 && d < bd {
			best, bd = rn.Junc[k], d
		}
	}
	return best, bd
}

// remaining is the distance to the end of a non-loop road ahead.
func (c *Car) remaining() float64 {
	rn := &c.m.net.Roads[c.road]
	if rn.Closed {
		return math.Inf(1)
	}
	if c.dir > 0 {
		return rn.Len - c.s
	}
	return c.s
}

// point returns the driver's path d metres ahead: along its lane, through
// the planned turn onto the next road.
func (c *Car) point(d float64) Vec3 {
	n := c.m.net
	if c.plan != nil {
		_, dj := c.junctionDist(c.plan.junction)
		if d > dj {
			p, _ := n.LanePoint(c.plan.road, c.plan.s+(d-dj)*float64(c.plan.dir), c.plan.dir, c.plan.lane)
			if c.plan.uturn {
				return p
			}
			// Blend through the junction so the car cuts a believable arc.
			q := c.lanePoint(c.s + dj*float64(c.dir))
			k := Smoothstep(0, 8, d-dj)
			return q.Lerp(p, k)
		}
	}
	return c.lanePoint(c.s + d*float64(c.dir))
}

func (c *Car) lanePoint(s float64) Vec3 {
	p, t := c.m.net.Frame(c.road, s)
	t = t.Scale(float64(c.dir))
	return p.Add(V(t.Y, -t.X, 0).Scale(c.off))
}

func (c *Car) junctionDist(j int) (bool, float64) {
	n := c.m.net
	rn := &n.Roads[c.road]
	for k, id := range rn.Junc {
		if id != j {
			continue
		}
		d := (rn.JS[k] - c.s) * float64(c.dir)
		if rn.Closed && d < -n.JunctionWidth(j) {
			d += rn.Len
		}
		return true, d
	}
	return false, math.Inf(1)
}

// choose picks the exit at junction j: straight on is likelier than a
// turn; no U-turns unless it is a dead end.
func (c *Car) choose(j int) *turn {
	n := c.m.net
	e := c.m.w.Env
	jn := &n.Junctions[j]
	_, here := n.Frame(c.road, c.s)
	here = here.Scale(float64(c.dir))
	type opt struct {
		t turn
		w float64
	}
	var opts []opt
	total := 0.0
	for _, ref := range jn.Refs {
		rn := &n.Roads[ref.Road]
		if !drivable(e.Roads[ref.Road]) {
			continue
		}
		for _, d := range []int{1, -1} {
			if ref.Road == c.road && d != c.dir {
				continue // no U-turns
			}
			if !rn.Closed && ((d > 0 && ref.S > rn.Len-15) || (d < 0 && ref.S < 15)) {
				continue // that way is a stub
			}
			_, t := n.Frame(ref.Road, ref.S)
			t = t.Scale(float64(d))
			ang := math.Acos(Clamp(here.Dot(t), -1, 1))
			if ang > 2.6 {
				continue
			}
			w := 1.0
			if ref.Road == c.road {
				w = 3
				if rn.Kind == env.KindHighway || rn.Kind == env.KindCircuit {
					w = 10 // stay on the motorway or track, mostly
				}
			}
			if rn.Kind == env.KindPit {
				w = 0.3
			}
			if c.heavy && (rn.Kind == env.KindStreet || rn.Kind == env.KindTrack) {
				w *= 0.1
			}
			lane := 0
			if rn.Lanes > 1 {
				lane = rn.Lanes - 1 // join in the outside lane
			}
			opts = append(opts, opt{turn{junction: j, road: ref.Road, dir: d, s: ref.S, lane: lane, sharp: ang > 0.35}, w})
			total += w
		}
	}
	if len(opts) == 0 {
		return nil
	}
	r := c.m.rng.Float64() * total
	for _, o := range opts {
		if r -= o.w; r <= 0 {
			t := o.t
			return &t
		}
	}
	t := opts[0].t
	return &t
}

// ------------------------------------------------------------ driving --

// drive runs the driver for one update; true means the car should be
// removed (far away, or a wreck / hopelessly stuck out of sight).
func (m *Manager) drive(c *Car, dt float64, sc *scene, focus Vec3) bool {
	var pos, fwd, vel Vec3
	var speed, damage float64
	var broken bool
	alive := m.w.With(c.ID, func(v *vehicle.Vehicle) {
		pos, fwd, vel = v.Frame.C, v.Frame.Dir(V(1, 0, 0)), v.Frame.V
		speed = v.ForwardSpeed()
		damage = v.Damage.Overall
		for _, w := range v.Wheels {
			broken = broken || w.Broken || w.Detached
		}
		broken = broken || v.PT.Engine.Health < 0.2 || v.Exploded
	})
	if !alive {
		return true
	}
	dist := math.Hypot(pos.X-focus.X, pos.Y-focus.Y)
	if dist > despawnAt {
		return true
	}
	n := m.net
	// Where am I on my road? (A gliding car is exactly where it was put.)
	if !c.kin {
		if s, d := n.ProjectNear(c.road, pos, c.s, 15, 40); d < n.Width(c.road)/2+8 {
			c.s = s
			c.lostT = 0
		} else {
			c.lostT += dt
		}
	}
	// Passed the junction of a planned turn: continue on the new road.
	if c.plan != nil {
		if ok, dj := c.junctionDist(c.plan.junction); !ok || dj < 0.5 {
			p := c.plan
			c.road, c.dir, c.s, c.lane, c.laneTo = p.road, p.dir, p.s, p.lane, p.lane
			c.off = n.LaneOffset(c.road, c.lane)
			if p.uturn {
				c.off = n.LaneOffset(c.road, 0)
			}
			c.plan = nil
		}
	}
	rn := &n.Roads[c.road]

	// Crash: a jump in damage. Stop, then carry on if the car still works.
	if damage > c.lastDamage+0.015 && c.State != "wreck" {
		c.State, c.crashT = "crashed", 0
		c.lastDamage = damage
	}
	if c.dmgT += dt; c.dmgT > 0.5 { // damage builds up over a few frames in a crash
		c.lastDamage, c.dmgT = damage, 0
	}
	switch c.State {
	case "crashed":
		c.crashT += dt
		c.set(0, 1, 0, 0, dt)
		if c.crashT > 4 {
			if damage > 0.35 || broken {
				c.State = "wreck"
			} else {
				c.State = "drive"
			}
		}
		return false
	case "wreck":
		c.set(0, 0, 1, 0, dt)
		return dist > wreckHide && m.set.Respawn
	}
	if c.lostT > 6 && dist > wreckHide {
		return true // ran off somewhere it can't get back from
	}

	// --- Plan the junction ahead.
	j, dj := c.nextJunction()
	if c.plan == nil && j >= 0 && dj < math.Max(30, speed*3) {
		c.plan = c.choose(j)
	}
	if c.plan == nil && c.remaining() < math.Max(25, speed*3) {
		// Dead end: out of sight the car is simply replaced; in view it
		// turns round.
		if dist > wreckHide && speed < 2 && c.remaining() < 12 {
			return true
		}
		if c.remaining() < 10 && speed < 1 {
			c.plan = &turn{junction: -1, road: c.road, dir: -c.dir, s: c.s, uturn: true}
		}
	}
	if c.plan != nil && c.plan.uturn && c.plan.junction < 0 {
		// Turn round where it stands.
		c.dir, c.plan = -c.dir, nil
		c.off = n.LaneOffset(c.road, 0)
		c.lane, c.laneTo = 0, 0
		rn = &n.Roads[c.road]
	}

	// --- Target speed. Cornering and braking limits scale with the grip
	// of the road surface (a mud track is driven far more gently).
	grip := env.Surfaces[m.w.Env.Roads[c.road].Surface].Tire.Grip
	latA, decel := c.latA*grip, c.decel*math.Sqrt(grip)
	target := c.cruise(rn) * math.Sqrt(grip)
	if c.plan != nil {
		target = math.Min(target, c.cruise(&n.Roads[c.plan.road])*1.1)
	}
	// Curves on the path ahead.
	look := math.Max(30, speed*speed/(2*c.decel)+20)
	p0, p1 := c.point(0), c.point(6)
	for d := 12.0; d <= look; d += 6 {
		p2 := c.point(d)
		a, b := p1.Sub(p0), p2.Sub(p1)
		a.Z, b.Z = 0, 0
		if a.Len() > 0.1 && b.Len() > 0.1 {
			ang := math.Acos(Clamp(a.Norm().Dot(b.Norm()), -1, 1))
			if k := ang / 6; k > 1e-4 {
				vc := math.Sqrt(latA / k)
				target = math.Min(target, math.Sqrt(vc*vc+2*decel*math.Max(0, d-12)))
			}
		}
		p0, p1 = p1, p2
	}
	// Turning at the junction.
	if c.plan != nil && c.plan.sharp {
		_, d := c.junctionDist(c.plan.junction)
		vt := 6.5
		if c.heavy {
			vt = 4.5
		}
		target = math.Min(target, math.Sqrt(vt*vt+2*c.decel*math.Max(0, d-6)))
	}
	// Traffic lights and giving way.
	waiting := false
	if j >= 0 {
		jn := &n.Junctions[j]
		box := n.JunctionWidth(j)/2 + 4.5
		stop := dj - box
		if jn.Signal {
			green, amber := n.SignalState(j, c.road, m.w.SimTime())
			// Hold anywhere short of the junction box (a car that overshot
			// the stop line still waits); go only on amber when too close.
			if !green && stop > -3.5 && !(amber && stop < speed*speed/(2*5)-1) {
				target = math.Min(target, math.Sqrt(2*c.decel*math.Max(0, stop-0.5)))
				waiting = true
			}
		} else if stop < 25 && stop > -2 && c.mustYield(jn, j, sc, pos, speed) {
			target = math.Min(target, math.Sqrt(2*c.decel*math.Max(0, stop+1.5)))
			waiting = true
		}
	}
	// Dead end ahead.
	if c.plan == nil && !rn.Closed {
		target = math.Min(target, math.Sqrt(2*c.decel*math.Max(0, c.remaining()-9)))
	}
	// The vehicle (or obstacle) ahead.
	lead, gap, lv := c.leader(sc, pos, fwd, speed)
	if lead {
		minGap := 3.0
		vf := math.Max(0, math.Min(math.Sqrt(2*c.decel*math.Max(0, gap-minGap))+math.Max(lv, 0), (gap-minGap)/c.headway+math.Max(lv, 0)))
		if gap < minGap {
			vf = 0
		}
		target = math.Min(target, vf)
		waiting = waiting || vf < 1
	}
	// Overtaking and keeping right on multi-lane roads.
	c.laneT += dt
	if rn.Lanes > 1 && c.plan == nil && c.laneT > 6 {
		cruise := c.cruise(rn)
		switch {
		case lead && gap < 45 && lv < cruise-3 && c.laneTo > 0 && c.laneClear(c.laneTo-1, sc, pos, fwd):
			c.laneTo--
			c.laneT = 0
		case c.laneTo < rn.Lanes-1 && (!lead || gap > 60) && c.laneClear(c.laneTo+1, sc, pos, fwd):
			c.laneTo++
			c.laneT = 0
		}
	}
	want := n.LaneOffset(c.road, c.laneTo)
	c.off += Clamp(want-c.off, -0.9*dt, 0.9*dt)
	if math.Abs(c.off-want) < 0.05 {
		c.lane = c.laneTo
	}

	// --- Distant cars glide instead of being simulated (see physicsMin):
	// physics where the car could reach the player within physicsLead
	// seconds, or is close anyway.
	closing := 0.0 // how fast the gap to the player is shrinking (m/s)
	if dist > 1 {
		closing = -vel.Sub(m.focusV).Dot(V(pos.X-focus.X, pos.Y-focus.Y, 0).Scale(1 / dist))
	}
	reach := physicsMin + math.Max(0, closing)*physicsLead
	near := dist < reach
	nearH := dist < reach+physicsHyst && (c.physOK || dist < physicsMin*0.6)
	switch {
	case c.kin && near && (c.physOK || dist < physicsMin*0.6):
		c.kin = false
		m.w.SetKinematic(c.ID, false)
		m.w.With(c.ID, func(v *vehicle.Vehicle) { v.Launch(c.kspeed) })
		return false
	case c.kin:
		a := Clamp(target-c.kspeed, -7*dt, 1.5*dt) // brakes as hard as real brakes can
		c.kspeed = math.Max(0, c.kspeed+a)
		c.s += c.kspeed * dt * float64(c.dir)
		if rn.Closed {
			c.s = math.Mod(c.s+rn.Len, rn.Len)
		} else {
			c.s = Clamp(c.s, 0, rn.Len)
		}
		p, q := c.lanePoint(c.s), c.lanePoint(c.s+2*float64(c.dir))
		m.w.With(c.ID, func(v *vehicle.Vehicle) { v.Glide(p.Add(V(0, 0, c.rideH)), q.Sub(p), c.kspeed, dt) })
		c.State = map[bool]string{true: "wait", false: "drive"}[c.kspeed < 0.5]
		return false
	case !nearH && damage < 0.05 && (c.State == "drive" || c.State == "wait") && speed > -0.5:
		c.kin, c.kspeed = true, math.Max(speed, 0)
		c.rideH = pos.Z - c.lanePoint(c.s).Z
		m.w.SetKinematic(c.ID, true)
		return false
	}

	// --- Stuck: pushing but not moving, nothing in the way.
	if c.State == "reverse" {
		c.revT += dt
		c.set(0.45, 0, 0, -c.steer*0.8, dt)
		if c.revT > 2.2 {
			c.State = "drive"
			m.w.With(c.ID, func(v *vehicle.Vehicle) { v.PT.RequestGear(1) })
		}
		return false
	}
	if target > 2 && speed < 0.4 && !waiting && c.thr > 0.3 {
		c.stuckT += dt
	} else {
		c.stuckT = math.Max(0, c.stuckT-dt)
	}
	if c.stuckT > 3 {
		c.stuckT, c.revT = 0, 0
		c.stuckN++
		if c.stuckN > 3 && dist > wreckHide {
			return true
		}
		c.State = "reverse"
		m.w.With(c.ID, func(v *vehicle.Vehicle) { v.PT.RequestGear(-1) })
		return false
	}
	if waiting {
		c.State = "wait"
	} else {
		c.State = "drive"
	}

	// --- Steering: pure pursuit of a point on the path ahead.
	ld := Clamp(4+0.55*math.Abs(speed), 5.5, 26)
	tp := c.point(ld)
	var local Vec3
	m.w.With(c.ID, func(v *vehicle.Vehicle) {
		local = v.Frame.Q.Conj().Rotate(tp.Sub(v.Frame.C))
		if v.PT.Gear < 0 { // after reversing, drive forwards again
			v.PT.RequestGear(1)
		}
	})
	alpha := math.Atan2(local.Y, math.Max(local.X, 0.1))
	delta := math.Atan(2 * c.wheelbase * math.Sin(alpha) / ld)
	steer := Clamp(delta/c.steerMax, -1, 1)

	// --- Throttle and brake.
	err := target - speed
	var thr, brk, hb float64
	switch {
	case target < 0.3 && speed < 0.6:
		hb = 1 // hold: the car may then sleep
	case err > 0:
		k := 0.3
		if c.heavy {
			k = 0.6
		}
		thr = Clamp(err*k+0.05*target/10, 0, 1)
	default:
		brk = Clamp((-err-0.4)*0.28, 0, 1)
	}
	c.set(thr, brk, hb, steer, dt)
	_ = vel
	return false
}

// set eases the controls towards new values and applies them.
func (c *Car) set(thr, brk, hb, steer float64, dt float64) {
	c.thr += Clamp(thr-c.thr, -4*dt, 2.5*dt)
	c.brk += Clamp(brk-c.brk, -4*dt, 4*dt)
	if brk > 0.9 {
		c.brk = brk // emergency
	}
	c.steer += Clamp(steer-c.steer, -3*dt, 3*dt)
	in := vehicle.Input{Throttle: c.thr, Brake: c.brk, Handbrake: hb, Steer: c.steer}
	c.m.w.With(c.ID, func(v *vehicle.Vehicle) { v.Input = in })
}

// leader finds the nearest body on the path ahead: its gap (bumper to
// bumper) and its speed along our heading.
func (c *Car) leader(sc *scene, pos, fwd Vec3, speed float64) (bool, float64, float64) {
	search := math.Max(45, speed*4)
	found, best, lv := false, math.Inf(1), 0.0
	for _, b := range sc.bodies {
		if b.id == c.ID {
			continue
		}
		rel := b.pos.Sub(pos)
		along := rel.Dot(fwd)
		if along <= 0 || along > search {
			continue
		}
		p := c.point(along)
		lat := math.Hypot(b.pos.X-p.X, b.pos.Y-p.Y)
		if lat > b.halfWidth+c.halfW*0.6+0.5 {
			continue
		}
		gap := along - c.halfLen - b.halfLen
		if gap < best {
			found, best, lv = true, gap, b.vel.Dot(fwd)
		}
	}
	return found, best, lv
}

// laneClear checks a lane for room to move into it.
func (c *Car) laneClear(lane int, sc *scene, pos, fwd Vec3) bool {
	off := c.m.net.LaneOffset(c.road, lane)
	for _, b := range sc.bodies {
		if b.id == c.ID {
			continue
		}
		along := b.pos.Sub(pos).Dot(fwd)
		if along < -25 || along > 35 {
			continue
		}
		cp, t := c.m.net.Frame(c.road, c.s+along*float64(c.dir))
		t = t.Scale(float64(c.dir))
		lp := cp.Add(V(t.Y, -t.X, 0).Scale(off))
		if math.Hypot(b.pos.X-lp.X, b.pos.Y-lp.Y) < 2.4 {
			return false
		}
	}
	return true
}

// mustYield: at a junction without lights, give way to a vehicle that will
// get there first (from another direction).
func (c *Car) mustYield(jn *env.Junction, j int, sc *scene, pos Vec3, speed float64) bool {
	myD := math.Hypot(jn.Pos.X-pos.X, jn.Pos.Y-pos.Y)
	myT := myD / math.Max(speed, 2)
	_, here := c.m.net.Frame(c.road, c.s)
	here = here.Scale(float64(c.dir))
	for _, b := range sc.bodies {
		if b.id == c.ID || b.id < 0 {
			continue
		}
		d := math.Hypot(jn.Pos.X-b.pos.X, jn.Pos.Y-b.pos.Y)
		if d > 30 || d < 2 {
			continue
		}
		toJ := jn.Pos.Sub(b.pos)
		toJ.Z = 0
		closing := b.vel.Dot(toJ.Norm())
		if closing < 1 {
			continue // not heading in
		}
		if math.Abs(b.fwd.Dot(here)) > 0.85 {
			continue // same or opposite direction on our road
		}
		if d/closing < myT {
			return true
		}
	}
	return false
}
