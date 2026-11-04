package missions

import (
	"fmt"
	"math"

	. "openroad/sim/mathx"
)

// --- 1. Night Courier -----------------------------------------------------------
//
// At night a contact waits in the far corner of the industrial estate.
// Stop next to them to take a package across the city to a back-street
// address — without driving along main roads, and without damaging it.

const (
	courierLimit     = 300.0 // s
	courierMaxDamage = 0.20  // damage increase that ruins the package
	courierMainGrace = 3.0   // s allowed on a main road (crossing one)
	courierNoDamage  = 0.003 // "no damage" for Night Owl
)

type courier struct{ stopT float64 }

func (*courier) id() string    { return NightCourier }
func (*courier) title() string { return "Night Courier" }
func (*courier) riddle() string {
	return "Someone in the industrial estate only works the night shift."
}

func (q *courier) idle(m *Manager, c *Ctx) ([]Marker, bool, bool) {
	contact, ok := c.Env.Place("courier_contact")
	if !ok || !c.Night {
		q.stopT = 0
		return nil, false, false
	}
	p := c.Player
	d := horiz(p.Pos, contact)
	if d < 6 && p.Speed() < 2 {
		q.stopT += c.Dt
	} else {
		q.stopT = 0
	}
	if d > 400 {
		return nil, false, false
	}
	return []Marker{{Kind: "contact", Pos: contact, Radius: 6, Alpha: 1}}, d < 40, q.stopT > 1.5
}

func (q *courier) begin(m *Manager, c *Ctx, r *run) string {
	q.stopT = 0
	r.limit = courierLimit
	return "\"Take this across the city. Stay off the main roads, and don't you dare scratch it.\""
}

func (q *courier) step(m *Manager, c *Ctx, r *run, v *View) (string, bool) {
	p := c.Player
	drop, _ := c.Env.Place("courier_drop")
	v.Objective = "Deliver the package to the back-street address. Avoid main roads."
	v.Target = vp(drop)
	v.Markers = []Marker{{Kind: "drop", Pos: drop, Radius: 6, Alpha: 1, Next: true}}
	harm := math.Max(0, p.Damage-r.baseDamage)
	v.Status = fmt.Sprintf("Package condition %d%%", int(math.Round(100*(1-harm/courierMaxDamage))))
	switch {
	case harm > courierMaxDamage:
		return "The package was damaged.", false
	case !c.Night:
		return "Dawn broke before you arrived.", false
	case r.t > r.limit:
		return "Too late — the buyer is gone.", false
	}
	if c.Env.OnMainRoad(p.Pos.X, p.Pos.Y) {
		r.offMain += c.Dt
		v.Warning = fmt.Sprintf("You're on a main road! Get off it (%.1f s)", math.Max(0, courierMainGrace-r.offMain))
		if r.offMain > courierMainGrace {
			return "You were spotted on a main road.", false
		}
	} else {
		r.offMain = 0
	}
	return "", horiz(p.Pos, drop) < 6 && p.Speed() < 3
}

func (q *courier) complete(m *Manager, c *Ctx, r *run) {
	m.reward(RewardPaintMidnight, "Paint: Midnight Courier")
	if c.Player.Damage-r.baseDamage < courierNoDamage {
		m.achieve(AchNightOwl)
	}
}

// --- 2. The Sparrow Challenge ---------------------------------------------------
//
// Once the Sparrow has done SparrowUnlockKm, a feather appears at the
// mouth of a downtown back alley — but only to Sparrow drivers. The course
// runs through the alley, up onto the garage roofs, across a plank and
// down again, against a strict clock.

const (
	sparrowLimit    = 34.0 // s: strict — a confident run takes ~30 s
	sparrowGateR    = 2.8  // horizontal gate radius (m)
	sparrowGateZTol = 1.4  // vertical tolerance: rooftop gates need the roof
)

type sparrowCourse struct{}

func (*sparrowCourse) id() string     { return SparrowChallenge }
func (*sparrowCourse) title() string  { return "The Sparrow Challenge" }
func (*sparrowCourse) riddle() string { return "Small wheels, narrow alleys, high roofs." }

func (s *sparrowCourse) available(m *Manager, c *Ctx) bool {
	return c.Player.Def == SparrowDef && m.prog.Distance(SparrowDef) >= SparrowUnlockKm
}

func gatePassed(p, g Vec3, r float64) bool {
	return horiz(p, g) < r && math.Abs(p.Z-g.Z) < sparrowGateZTol+0.8
}

func (s *sparrowCourse) idle(m *Manager, c *Ctx) ([]Marker, bool, bool) {
	gates := c.Env.Places["alley_course"]
	if len(gates) < 2 || !s.available(m, c) {
		return nil, false, false
	}
	p := c.Player
	return []Marker{{Kind: "feather", Pos: gates[0], Radius: sparrowGateR, Alpha: 0.9}},
		horiz(p.Pos, gates[0]) < 30, gatePassed(p.Pos, gates[0], sparrowGateR)
}

func (s *sparrowCourse) begin(m *Manager, c *Ctx, r *run) string {
	r.limit, r.stage = sparrowLimit, 1
	return "Through the alley, over the roofs, back to the street. Sparrows only. Go!"
}

func (s *sparrowCourse) step(m *Manager, c *Ctx, r *run, v *View) (string, bool) {
	gates := c.Env.Places["alley_course"]
	p := c.Player
	if r.t > r.limit {
		return "Too slow — the alleys close in.", false
	}
	if gatePassed(p.Pos, gates[r.stage], sparrowGateR) {
		r.stage++
		if r.stage == len(gates) {
			return "", true
		}
		m.emit(Event{Kind: "checkpoint", Mission: s.id(), Text: fmt.Sprintf("%d / %d", r.stage-1, len(gates)-2)})
	}
	v.Objective = fmt.Sprintf("Checkpoint %d of %d", r.stage, len(gates)-1)
	if r.stage == len(gates)-1 {
		v.Objective = "Finish!"
	}
	v.Target = vp(gates[r.stage])
	for k := r.stage; k < len(gates) && k <= r.stage+1; k++ {
		kind := "gate"
		if k == len(gates)-1 {
			kind = "finish"
		}
		v.Markers = append(v.Markers, Marker{Kind: kind, Pos: gates[k], Radius: sparrowGateR, Alpha: 1, Next: k == r.stage})
	}
	return "", false
}

func (s *sparrowCourse) complete(m *Manager, c *Ctx, r *run) {
	m.reward(RewardSparrowTuned, "Permanent Sparrow upgrade: wide-track rear axle, sticky tyres, sharper steering")
	m.achieve(AchBirdOfPrey)
}

// --- 3. Ghost Ride ----------------------------------------------------------------
//
// At night, a pale gate shows itself on the western highway — only to a
// driver already doing more than ghostSpeed eastbound. Pass it and race a
// ghost to the city with almost no checkpoints.

const (
	ghostRoad     = "highway_west"
	ghostGateAt   = 0.32 // fraction along the highway
	ghostMidAt    = 0.66
	ghostFinishAt = 0.985
	ghostSpeed    = 130 / 3.6 // m/s to reveal the gate
	ghostGateR    = 7.0
	// ghostLimit is the ghost's time from gate to finish: a well-driven
	// sports car makes it with about a second to spare (~22 s); heavier
	// cars fall just short.
	ghostLimit     = 23.5
	ghostRoadSlack = 14.0 // distance from the centreline still "on the highway"
)

type ghostRide struct{}

func (*ghostRide) id() string    { return GhostRide }
func (*ghostRide) title() string { return "Ghost Ride" }
func (*ghostRide) riddle() string {
	return "On the long western highway, the night is faster than you."
}

// roadParam returns the fraction along road i nearest to p, the distance
// from the centreline and the road length.
func roadParam(c *Ctx, i int, p Vec3) (float64, float64, float64) {
	pts := c.Env.Roads[i].Pts
	total, best, bestD, acc := 0.0, 0.0, math.Inf(1), 0.0
	for s := 0; s+1 < len(pts); s++ {
		total += horiz(pts[s], pts[s+1])
	}
	for s := 0; s+1 < len(pts); s++ {
		a, b := pts[s], pts[s+1]
		l := horiz(a, b)
		t := 0.0
		if l > 0 {
			t = Clamp(((p.X-a.X)*(b.X-a.X)+(p.Y-a.Y)*(b.Y-a.Y))/(l*l), 0, 1)
		}
		q := a.Add(b.Sub(a).Scale(t))
		if d := horiz(p, q); d < bestD {
			bestD, best = d, (acc+t*l)/total
		}
		acc += l
	}
	return best, bestD, total
}

func (g *ghostRide) idle(m *Manager, c *Ctx) ([]Marker, bool, bool) {
	ri := c.Env.RoadByName(ghostRoad)
	if ri < 0 || !c.Night {
		return nil, false, false
	}
	p := c.Player
	at, off, _ := roadParam(c, ri, p.Pos)
	gate, dir := c.Env.RoadPoint(ri, ghostGateAt)
	if off > ghostRoadSlack || at > ghostGateAt+0.01 || p.Fwd.Dot(dir) < 0.7 || p.Speed() < ghostSpeed {
		return nil, false, false
	}
	// Barely visible: fades in with speed, never brighter than a wisp.
	alpha := Clamp(0.12+(p.Speed()-ghostSpeed)/40, 0.12, 0.35)
	near := horiz(p.Pos, gate)
	return []Marker{{Kind: "ghost_gate", Pos: gate, Radius: ghostGateR, Alpha: alpha}}, near < 250, near < ghostGateR
}

func (g *ghostRide) begin(m *Manager, c *Ctx, r *run) string {
	_, _, total := roadParam(c, c.Env.RoadByName(ghostRoad), c.Player.Pos)
	r.length = (ghostFinishAt - ghostGateAt) * total
	r.limit = ghostLimit
	r.stage = 0
	return "Something pale races beside you. Beat it to the city."
}

func (g *ghostRide) step(m *Manager, c *Ctx, r *run, v *View) (string, bool) {
	ri := c.Env.RoadByName(ghostRoad)
	p := c.Player
	if r.t > r.limit {
		return "The ghost got there first.", false
	}
	// The ghost keeps an even pace that arrives exactly at the deadline.
	gp, gd := c.Env.RoadPoint(ri, ghostGateAt+(ghostFinishAt-ghostGateAt)*math.Min(r.t/r.limit, 1))
	v.Ghost = &Ghost{Pos: gp, Yaw: math.Atan2(gd.Y, gd.X)}
	// Time gap: when the ghost passed (or will pass) the player's position.
	at, _, _ := roadParam(c, ri, p.Pos)
	ghostThere := (math.Max(at, ghostGateAt) - ghostGateAt) / (ghostFinishAt - ghostGateAt) * r.limit
	switch gap := ghostThere - r.t; {
	case gap > 0.2:
		v.Status = fmt.Sprintf("Ahead of the ghost by %.1f s", gap)
	case gap < -0.2:
		v.Warning = fmt.Sprintf("Behind the ghost by %.1f s", -gap)
	default:
		v.Status = "Neck and neck with the ghost"
	}
	mid, _ := c.Env.RoadPoint(ri, ghostMidAt)
	fin, _ := c.Env.RoadPoint(ri, ghostFinishAt)
	if r.stage == 0 && horiz(p.Pos, mid) < ghostGateR+2 {
		r.stage = 1
	}
	target, kind := mid, "ghost_gate"
	if r.stage == 1 {
		target, kind = fin, "finish"
	}
	v.Objective = "Outrun the ghost to the city."
	v.Target = vp(target)
	v.Markers = []Marker{{Kind: kind, Pos: target, Radius: ghostGateR, Alpha: 0.3, Next: true}}
	return "", r.stage == 1 && horiz(p.Pos, fin) < ghostGateR+2
}

func (g *ghostRide) complete(m *Manager, c *Ctx, r *run) {
	m.reward(RewardSpectralExhaust, "Exhaust effect: Spectral Flames")
	m.achieve(AchInvisibleDriver)
}
