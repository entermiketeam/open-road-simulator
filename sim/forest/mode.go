package forest

import (
	"fmt"
	"math"
	"math/rand"

	. "openroad/sim/mathx"
	"openroad/sim/progress"
	"openroad/sim/vehicle"
	"openroad/sim/world"
)

// MapName is the mode's map.
const MapName = "forgotten_forest"

// Ghost-car tuning.
const (
	// StartChance is the chance a dormant car starts by itself once the
	// player has sat in it for SitBeforeRoll seconds. One try per visit;
	// after a try the car stays cold for Cooldown seconds.
	StartChance   = 0.175
	SitBeforeRoll = 4.0
	Cooldown      = 40.0
	// BorrowedTime is how long a car that woke by itself keeps running
	// before it falls silent again (s); repairing while it runs adds to it.
	BorrowedTime = 75.0
	// Repairs: condition rises at RepairRate per second while the repair
	// key is held next to (or inside) a stopped car that has started at
	// least once. At MajorFix the body's major damage is repaired; at Bound
	// the car answers to the player (always starts, no time limit).
	RepairRate = 0.045
	MajorFix   = 0.35
	Bound      = 0.5
	// RepairReach is how close (m) the player must stand to repair.
	RepairReach = 3.0
)

// Car states.
const (
	Dormant = "dormant" // an old wreck; the engine does not run
	Awake   = "awake"   // started by itself; runs on borrowed time
	BoundS  = "bound"   // repaired enough: answers to the player
)

// ghostDefs are the bodies of the abandoned cars, one per clearing.
var ghostDefs = []string{"sedan", "van", "pickup", "sports", "sedan"}

// GhostCar is one abandoned car.
type GhostCar struct {
	Index     int     `json:"index"`
	VehicleID int32   `json:"id"`
	Def       string  `json:"def"`
	State     string  `json:"state"`
	Condition float64 `json:"condition"` // 0..1
	Known     bool    `json:"known"`     // has started at least once: can be repaired
	TimeLeft  float64 `json:"timeLeft,omitempty"`
	Stalled   bool    `json:"stalled,omitempty"`

	fixed    bool
	cooldown float64
	sitT     float64
	rolled   bool
	stallT   float64
	phase    float64
}

// Event is a moment the client reacts to (toast, sound).
type Event struct {
	Kind string `json:"kind"` // cold | start | died | falter | repair_unknown | fixed | bound
	Car  int    `json:"car"`
	Text string `json:"text"`
}

// Ctx is what the mode needs each frame.
type Ctx struct {
	Dt     float64
	Inside int32   // vehicle the player sits in (0 when on foot)
	Walker *Walker // non-nil when on foot
	Repair bool    // repair key held
}

// Mode runs the ghost cars of one world.
type Mode struct {
	w     *world.World
	prog  *progress.Store
	rng   *rand.Rand
	Cars  []*GhostCar
	ev    []Event
	t     float64
	saveT float64
	hintT float64
}

// New spawns the ghost cars into a world built on MapName.
func New(w *world.World, prog *progress.Store, seed int64) *Mode {
	m := &Mode{w: w, prog: prog, rng: rand.New(rand.NewSource(seed))}
	for i, p := range w.Env.Places["ghost_car"] {
		def := ghostDefs[i%len(ghostDefs)]
		yaw := math.Mod(float64(i)*2.4+0.7, 2*math.Pi)
		id, err := w.SpawnAt(def, p, yaw)
		if err != nil {
			continue
		}
		g := &GhostCar{Index: i, VehicleID: id, Def: def, State: Dormant, Condition: 0.1 + 0.04*float64(i), phase: float64(i) * 1.7}
		if c := prog.Stat(m.key(i, "condition")); c > 0 {
			g.Condition = c
		}
		g.Known = prog.Stat(m.key(i, "known")) > 0
		g.fixed = g.Condition >= MajorFix
		if g.Condition >= Bound {
			g.State = BoundS
		}
		m.Cars = append(m.Cars, g)
		m.apply(g, false)
	}
	return m
}

func (m *Mode) key(i int, what string) string { return fmt.Sprintf("ghost_car_%d_%s", i, what) }

// Car returns the ghost car with a vehicle id, or nil.
func (m *Mode) Car(id int32) *GhostCar {
	for _, g := range m.Cars {
		if g.VehicleID == id {
			return g
		}
	}
	return nil
}

// Update advances the ghost cars by one frame and returns new events.
func (m *Mode) Update(c Ctx) []Event {
	m.t += c.Dt
	for _, g := range m.Cars {
		m.update(g, &c)
	}
	m.saveT += c.Dt
	if m.saveT > 5 {
		m.saveT = 0
		_ = m.prog.Save()
	}
	ev := m.ev
	m.ev = nil
	return ev
}

func (m *Mode) emit(g *GhostCar, kind, text string) {
	m.ev = append(m.ev, Event{Kind: kind, Car: g.Index, Text: text})
}

func (m *Mode) update(g *GhostCar, c *Ctx) {
	inside := c.Inside == g.VehicleID
	g.cooldown -= c.Dt
	if !inside {
		g.sitT, g.rolled = 0, false
	}
	var speed float64
	var pos Vec3
	m.w.With(g.VehicleID, func(v *vehicle.Vehicle) { speed, pos = v.Frame.V.Len(), v.Frame.C })

	switch g.State {
	case Dormant:
		if inside {
			g.sitT += c.Dt
			// One try per visit, after a stretch of cold silence.
			if !g.rolled && g.sitT >= SitBeforeRoll {
				g.rolled = true
				if g.cooldown <= 0 {
					g.cooldown = Cooldown
					if m.rng.Float64() < StartChance {
						m.wake(g)
						break
					}
				}
				m.emit(g, "cold", "Nothing. The car stays cold and silent.")
			}
		}
	case Awake:
		g.TimeLeft -= c.Dt
		if g.TimeLeft <= 0 {
			g.State, g.TimeLeft = Dormant, 0
			g.cooldown = Cooldown
			m.emit(g, "died", "The engine dies. Whatever woke it has gone back to sleep.")
		}
	}

	// Running cars are unreliable: they falter, worse when neglected.
	running := g.State == Awake || g.State == BoundS
	if g.stallT > 0 {
		g.stallT -= c.Dt
	} else if running && inside && speed > 1 && m.rng.Float64() < c.Dt*0.025*(1.2-g.Condition) {
		g.stallT = 1 + 2*m.rng.Float64()
		m.emit(g, "falter", "The engine falters…")
	}
	g.Stalled = g.stallT > 0

	// Repairs: only cars that have started once, only while stopped, with
	// the player inside or standing next to them.
	near := inside || (c.Walker != nil && horiz(c.Walker.Pos, pos) < RepairReach+2)
	if c.Repair && near && speed < 0.5 {
		if !g.Known {
			if m.t > m.hintT { // a reminder every few seconds, not every frame
				m.hintT = m.t + 4
				m.emit(g, "repair_unknown", "You don't know what this car needs. Not yet.")
			}
		} else if g.Condition < 1 {
			before := g.Condition
			g.Condition = math.Min(1, g.Condition+RepairRate*c.Dt)
			if g.State == Awake {
				g.TimeLeft += c.Dt // fixing it keeps it alive
			}
			if before < MajorFix && g.Condition >= MajorFix && !g.fixed {
				g.fixed = true
				m.w.Reset(g.VehicleID, false)
				m.emit(g, "fixed", "The worst of the damage is mended.")
			}
			if before < Bound && g.Condition >= Bound && g.State != BoundS {
				g.State, g.TimeLeft = BoundS, 0
				m.emit(g, "bound", "It answers to you now. It still doesn't feel right.")
			}
			m.prog.SetStat(m.key(g.Index, "condition"), g.Condition)
		}
	}
	m.apply(g, inside)
}

// wake starts a dormant car.
func (m *Mode) wake(g *GhostCar) {
	g.State, g.TimeLeft = Awake, BorrowedTime
	if !g.Known {
		g.Known = true
		m.prog.SetStat(m.key(g.Index, "known"), 1)
		_ = m.prog.Save()
	}
	m.emit(g, "start", "The engine coughs… and catches. It's running.")
}

// apply sets the car's engine and controls for its state.
func (m *Mode) apply(g *GhostCar, inside bool) {
	m.w.With(g.VehicleID, func(v *vehicle.Vehicle) {
		running := g.State == Awake || g.State == BoundS
		v.Ignition = vehicle.Ignition{Off: !running || g.stallT > 0}
		if running {
			// Never quite right: weak, rough, and the wheel pulls by itself.
			v.Ignition.Power = 0.45 + 0.5*g.Condition
			v.Ignition.Misfire = 0.15 + 0.5*(1-g.Condition)
		}
		if !inside {
			v.Input = vehicle.Input{Handbrake: 1}
			return
		}
		if running {
			t := m.t + g.phase
			v.Input.Steer = Clamp(v.Input.Steer+0.05*math.Sin(0.6*t)+0.03*math.Sin(1.9*t), -1, 1)
		}
	})
}

// BoundCount returns the number of ghost cars that answer to the player.
func (m *Mode) BoundCount() int {
	n := 0
	for _, g := range m.Cars {
		if g.State == BoundS {
			n++
		}
	}
	return n
}

func horiz(a, b Vec3) float64 { return math.Hypot(a.X-b.X, a.Y-b.Y) }
