// Package traffic populates a world with AI-driven civilian vehicles.
//
// Traffic cars are ordinary simulated vehicles: the same soft bodies,
// wheels, powertrains and damage as the player's car. An AI driver only
// sets each car's controls (throttle, brake, steering, gear), so cars
// accelerate, brake, slide, collide, deform and shed parts through the
// physics. Drivers follow the map's road network (env.Network): they keep
// to their lane, plan speeds for curves, follow the car ahead at a safe
// gap, stop at red lights, yield at junctions, turn at intersections,
// overtake on multi-lane roads, back out when stuck and stop when they
// crash.
//
// Cost control: cars only exist within a radius of the player; cars beyond
// it, wrecks out of sight and cars stuck for long are removed and (with
// respawning on) replaced near the player, out of view. A car waiting at
// a light holds its handbrake, so the world's vehicle sleeping stops
// simulating it until it moves again.
package traffic

import (
	"math"
	"math/rand"
	"sort"
	"strings"

	"openroad/sim/env"
	. "openroad/sim/mathx"
	"openroad/sim/vehicle"
	"openroad/sim/world"
)

// Settings are the player's traffic options.
type Settings struct {
	Enabled bool   `json:"enabled"`
	Density string `json:"density"` // low | medium | high | very_high
	Max     int    `json:"max"`     // maximum traffic vehicles
	Variety string `json:"variety"` // low | normal | high
	Speed   string `json:"speed"`   // slow | normal | fast
	Respawn bool   `json:"respawn"`
}

// DefaultSettings: off (traffic costs CPU), medium when switched on.
func DefaultSettings() Settings {
	return Settings{Enabled: false, Density: "medium", Max: 10, Variety: "normal", Speed: "normal", Respawn: true}
}

// Normalize clamps settings to valid values.
func (s Settings) Normalize() Settings {
	d := DefaultSettings()
	if _, ok := densityPerKm[s.Density]; !ok {
		s.Density = d.Density
	}
	if _, ok := speedK[s.Speed]; !ok {
		s.Speed = d.Speed
	}
	if s.Variety != "low" && s.Variety != "normal" && s.Variety != "high" {
		s.Variety = d.Variety
	}
	s.Max = max(0, min(s.Max, MaxCars))
	return s
}

// MaxCars is the hard cap on traffic vehicles.
const MaxCars = 24

var (
	densityPerKm = map[string]float64{"low": 1.2, "medium": 2.5, "high": 4.5, "very_high": 7}
	speedK       = map[string]float64{"slow": 0.8, "normal": 1, "fast": 1.2}
)

const (
	spawnMin   = 70.0  // never spawn closer to the player than this (m)
	spawnMax   = 420.0 // or further
	despawnAt  = 560.0 // cars further than this are removed
	wreckHide  = 120.0 // wrecks and stuck cars are removed beyond this
	spawnEvery = 0.35  // s between spawns
	// Physics level of detail. A traffic car runs its full soft-body physics
	// only where it could soon touch the player (or something the player
	// sees up close): nearer than physicsMin, or closing in so fast that it
	// would get there within physicsLead seconds. Everywhere else it glides
	// along its lane (same driver: lanes, lights, gaps, overtaking), which
	// costs next to nothing. physicsHyst keeps a car from flickering
	// between the two.
	physicsMin  = 40.0 // closer than this a car is always simulated
	physicsLead = 3.0  // s of closing speed added to that
	physicsHyst = 20.0 // m of hysteresis before a simulated car glides again
	// MaxSimulated is how many traffic cars nearest the player get full
	// physics beyond physicsMin; the rest glide.
	MaxSimulated = 4
)

// Manager runs the traffic of one world.
type Manager struct {
	w      *world.World
	net    *env.Network
	set    Settings
	cars   []*Car
	rng    *rand.Rand
	spawnT float64
	t      float64
	focusV Vec3 // the player's velocity (for the physics level of detail)
	// Stats for the HUD and tests.
	Spawned, Removed int
}

// New creates a manager for a world (traffic off until settings say so).
func New(w *world.World, seed int64) *Manager {
	return &Manager{w: w, net: w.Env.Net(), set: DefaultSettings(), rng: rand.New(rand.NewSource(seed))}
}

// Settings returns the current settings.
func (m *Manager) Settings() Settings { return m.set }

// Apply changes the settings; disabling removes every traffic car.
func (m *Manager) Apply(s Settings) {
	m.set = s.Normalize()
	if !m.set.Enabled {
		m.Clear()
	}
	for len(m.cars) > m.set.Max { // over the new maximum: drop the furthest
		m.remove(m.cars[len(m.cars)-1])
	}
}

// Clear removes all traffic.
func (m *Manager) Clear() {
	for len(m.cars) > 0 {
		m.remove(m.cars[0])
	}
}

// Cars returns the traffic cars.
func (m *Manager) Cars() []*Car { return m.cars }

// Release hands a traffic car over to the player: the AI lets go and the
// car becomes an ordinary vehicle (it is no longer managed or removed).
func (m *Manager) Release(id int32) bool {
	c := m.IsTraffic(id)
	if c == nil {
		return false
	}
	for i, x := range m.cars {
		if x == c {
			m.cars = append(m.cars[:i], m.cars[i+1:]...)
			break
		}
	}
	m.w.SetKinematic(id, false)
	m.w.With(id, func(v *vehicle.Vehicle) {
		v.Assists.ArcadeReverse, v.Assists.SteerAssist = true, true
		v.FuelScale = 1 // yours now: it uses fuel
		if v.PT.Gear < 0 {
			v.PT.RequestGear(1)
		}
	})
	return true
}

// IsTraffic reports whether a vehicle is a traffic car.
func (m *Manager) IsTraffic(id int32) *Car {
	for _, c := range m.cars {
		if c.ID == id {
			return c
		}
	}
	return nil
}

// Available reports whether the map has roads traffic can use.
func (m *Manager) Available() bool { return m.roadKm() > 0.2 }

func (m *Manager) roadKm() float64 {
	total := 0.0
	for i, r := range m.net.Roads {
		if drivable(m.w.Env.Roads[i]) {
			total += r.Len
		}
	}
	return total / 1000
}

func drivable(r env.Road) bool { return r.Width >= 3 }

// Target is how many cars the settings ask for around the player.
func (m *Manager) Target() int {
	if !m.set.Enabled {
		return 0
	}
	// Road length within reach of the player, roughly: a disc of radius
	// spawnMax holds at most this much of the network.
	km := math.Min(m.roadKm(), 6)
	return min(m.set.Max, int(math.Ceil(km*densityPerKm[m.set.Density])))
}

// Update drives the traffic for dt seconds of simulated time. focus is
// the point traffic gathers around (the player); obstacles are other
// vehicles (all of them, the player's too) and loose parts.
func (m *Manager) Update(dt float64, focus Vec3, player int32) {
	if dt <= 0 {
		return
	}
	m.t += dt
	if !m.set.Enabled {
		return
	}
	scene := m.snapshot(player)
	m.focusV = Vec3{}
	m.w.With(player, func(v *vehicle.Vehicle) { m.focusV = v.Frame.V })
	// The nearest MaxSimulated cars may be simulated; the rest glide when
	// far enough away.
	type cd struct {
		c *Car
		d float64
	}
	var ds []cd
	for _, c := range m.cars {
		var p Vec3
		m.w.With(c.ID, func(v *vehicle.Vehicle) { p = v.Frame.C })
		ds = append(ds, cd{c, math.Hypot(p.X-focus.X, p.Y-focus.Y)})
	}
	sort.Slice(ds, func(i, j int) bool { return ds[i].d < ds[j].d })
	for i, x := range ds {
		x.c.physOK = i < MaxSimulated
	}
	for _, c := range append([]*Car(nil), m.cars...) {
		if gone := m.drive(c, dt, scene, focus); gone {
			m.remove(c)
		}
	}
	m.spawnT -= dt
	if len(m.cars) < m.Target() && m.spawnT <= 0 && (m.set.Respawn || m.Spawned < m.Target()) {
		m.spawnT = spawnEvery
		m.spawn(focus, scene)
	}
}

func (m *Manager) remove(c *Car) {
	m.w.Remove(c.ID)
	for i, x := range m.cars {
		if x == c {
			m.cars = append(m.cars[:i], m.cars[i+1:]...)
			break
		}
	}
	m.Removed++
}

// ------------------------------------------------------------ scene --

// body is another road user as the drivers see it.
type body struct {
	id        int32
	pos, vel  Vec3
	fwd       Vec3
	halfLen   float64
	halfWidth float64
	stopped   bool
}

type scene struct{ bodies []body }

func (m *Manager) snapshot(player int32) *scene {
	sc := &scene{}
	for _, id := range m.w.IDs() {
		m.w.With(id, func(v *vehicle.Vehicle) {
			sh := v.Def.Shape
			b := body{id: id, pos: v.Frame.C, vel: v.Frame.V, fwd: v.Frame.Dir(V(1, 0, 0)),
				halfLen:   (sh.Wheelbase + sh.FrontOverhang + sh.RearOverhang) / 2,
				halfWidth: sh.HalfWidth}
			if v.CouplingNode() >= 0 {
				b.halfLen += vehicle.DrawbarLength / 2
			}
			b.stopped = b.vel.Len() < 0.5
			sc.bodies = append(sc.bodies, b)
		})
	}
	for _, d := range m.w.Debris() { // loose parts in the road
		if len(d.Body.Nodes) == 0 {
			continue
		}
		c := d.Body.CenterOfMass()
		sc.bodies = append(sc.bodies, body{id: -1, pos: c, fwd: V(1, 0, 0), halfLen: 0.6, halfWidth: 0.6, stopped: true})
	}
	for _, d := range m.w.Dummies() {
		c := d.Body.CenterOfMass()
		sc.bodies = append(sc.bodies, body{id: -2, pos: c, fwd: V(1, 0, 0), halfLen: 0.4, halfWidth: 0.4, stopped: true})
	}
	return sc
}

// ------------------------------------------------------------ spawning --

// vehicle types by kind of road, with weights.
type pick struct {
	def    string
	weight float64
	paint  bool // gets a random colour
}

var (
	carsLow    = []pick{{"hatchback", 3, true}, {"sedan", 3, true}, {"wagon", 2, true}}
	carsNormal = []pick{{"suv", 1.5, true}, {"pickup", 1.5, true}, {"van", 1.5, true}, {"sparrow", 0.6, true}}
	carsHigh   = []pick{{"sports", 0.5, true}, {"kx_classic@street", 0.4, true}, {"kx_modern@street", 0.4, true}}
	heavy      = []pick{{"truck_cabover", 1.2, false}, {"truck_conventional", 0.8, true}, {"bus", 0.8, false}}
)

// choose picks a vehicle for a road kind under the variety setting.
func (m *Manager) choose(kind string) pick {
	var pool []pick
	pool = append(pool, carsLow...)
	if m.set.Variety != "low" {
		pool = append(pool, carsNormal...)
	}
	if m.set.Variety == "high" {
		pool = append(pool, carsHigh...)
	}
	if m.set.Variety != "low" {
		for _, h := range heavy {
			switch {
			case h.def == "bus" && (kind == env.KindAvenue || kind == env.KindBoulevard || kind == env.KindStreet):
				h.weight *= 2.5
				pool = append(pool, h)
			case h.def != "bus" && (kind == env.KindHighway || kind == env.KindRural):
				h.weight *= 2.5
				pool = append(pool, h)
			case h.def != "bus" && kind != env.KindTrack && kind != env.KindStreet:
				pool = append(pool, h)
			}
		}
	}
	if kind == env.KindTrack || kind == env.KindGravel { // rough roads: high, tough vehicles
		var rough []pick
		for _, p := range pool {
			if p.def == "suv" || p.def == "pickup" || (p.def == "sparrow" && kind == env.KindGravel) || (kind == env.KindGravel && p.def != "sports" && !strings.HasPrefix(p.def, "kx") && p.def != "bus") {
				rough = append(rough, p)
			}
		}
		if len(rough) > 0 {
			pool = rough
		}
	}
	total := 0.0
	for _, p := range pool {
		total += p.weight
	}
	r := m.rng.Float64() * total
	for _, p := range pool {
		if r -= p.weight; r <= 0 {
			return p
		}
	}
	return pool[0]
}

var palette = [][3]float32{
	{0.85, 0.85, 0.83}, {0.05, 0.05, 0.06}, {0.55, 0.56, 0.58}, {0.3, 0.31, 0.33}, {0.6, 0.06, 0.05},
	{0.08, 0.18, 0.45}, {0.12, 0.28, 0.18}, {0.62, 0.55, 0.42}, {0.8, 0.62, 0.08}, {0.35, 0.12, 0.25},
	{0.2, 0.42, 0.62}, {0.45, 0.25, 0.12},
}

// spawn places one car on a road near the player but out of the way.
func (m *Manager) spawn(focus Vec3, sc *scene) {
	n := m.net
	e := m.w.Env
	var weights []float64
	total := 0.0
	for i, r := range n.Roads {
		wgt := 0.0
		if drivable(e.Roads[i]) {
			wgt = r.Len
		}
		weights = append(weights, wgt)
		total += wgt
	}
	if total == 0 {
		return
	}
	for try := 0; try < 24; try++ {
		x := m.rng.Float64() * total
		ri := 0
		for ri = range weights {
			if x -= weights[ri]; x <= 0 {
				break
			}
		}
		rn := &n.Roads[ri]
		s := 10 + m.rng.Float64()*math.Max(rn.Len-20, 0)
		dir := 1
		if m.rng.Intn(2) == 0 {
			dir = -1
		}
		lane := 0
		if rn.Lanes > 1 {
			lane = m.rng.Intn(rn.Lanes)
		}
		p, t := n.LanePoint(ri, s, dir, lane)
		d := math.Hypot(p.X-focus.X, p.Y-focus.Y)
		if d < spawnMin || d > spawnMax {
			continue
		}
		clear := true
		for _, b := range sc.bodies {
			if b.pos.Dist(p) < 22 {
				clear = false
				break
			}
		}
		for _, jn := range n.Junctions { // not in a junction box
			if math.Hypot(jn.Pos.X-p.X, jn.Pos.Y-p.Y) < 18 {
				clear = false
				break
			}
		}
		if !clear || n.Curvature(ri, s, 20) > 0.03 {
			continue
		}
		pk := m.choose(rn.Kind)
		if e.Roads[ri].Surface == env.Mud || e.Roads[ri].Surface == env.Sand {
			for k := 0; k < 6 && pk.def != "suv" && pk.def != "pickup"; k++ {
				pk = m.choose(rn.Kind) // only the four-by-fours brave the mud
			}
		}
		id, err := m.w.SpawnAt(pk.def, p, math.Atan2(t.Y, t.X))
		if err != nil {
			continue
		}
		c := newCar(m, id, pk, ri, s, dir, lane)
		speed := math.Min(c.cruise(rn), 14)
		m.w.With(id, func(v *vehicle.Vehicle) {
			v.FuelScale = 0                 // traffic never runs dry
			v.Assists.ArcadeReverse = false // the driver selects reverse itself
			v.Assists.SteerAssist = false   // the driver plans its own speeds
			v.Launch(speed)
		})
		m.cars = append(m.cars, c)
		m.Spawned++
		sc.bodies = append(sc.bodies, body{id: id, pos: p, halfLen: 2.5, halfWidth: 1})
		return
	}
}
