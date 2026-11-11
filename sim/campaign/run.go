package campaign

import (
	"fmt"
	"math"
	"strings"

	. "openroad/sim/mathx"
	"openroad/sim/missions"
	"openroad/sim/vehicle"
	"openroad/sim/world"
)

// run is a mission in progress.
type run struct {
	idx     int
	spec    Spec
	vehicle int32
	t       float64
	resets  int
	last    Vec3 // the vehicle's position at the previous update

	// Cargo Delivery.
	boxes, inBed, delivered int
	stopT, loadedAt         float64

	// Checkpoint Challenge and Homecoming.
	gates []Gate
	gate  int // the arch to drive through next

	damage0, damage float64 // the vehicle's damage at the start, and taken since
}

// cargoSettle is how long the Sparrow stands before the boxes go in.
const cargoSettle = 0.8

// Checkpoint Challenge: stars by time, and the Clean Sweep achievement.
const (
	checkpointGold   = 150.0 // s: 3 stars
	checkpointSilver = 200.0 // s: 2 stars
	cleanSweep       = checkpointGold
)

// car is the snapshot of the mission vehicle a step needs.
type car struct {
	pos, vel, fwd  Vec3
	speed, damage  float64
	fuel           float64
	running, alive bool
	resets         int
}

func snapshot(w *world.World, id int32) (car, bool) {
	var c car
	ok := w.With(id, func(v *vehicle.Vehicle) {
		c = car{pos: v.Frame.C, vel: v.Frame.V, fwd: v.Frame.Dir(V(1, 0, 0)), speed: v.Frame.V.Len(),
			damage: v.Damage.Overall, fuel: v.Fuel, running: v.EngineRunning(),
			alive: v.PT.Engine.Health > 0 && !v.Exploded, resets: v.Resets}
	})
	return c, ok
}

func horiz(a, b Vec3) float64 { return math.Hypot(a.X-b.X, a.Y-b.Y) }

// step advances a run: it returns a failure reason, or done.
func (m *Manager) step(c *Ctx, r *run, v *missions.View) (string, bool) {
	w := c.World
	e := w.Env
	car, ok := snapshot(w, r.vehicle)
	if !ok {
		return "The mission vehicle is gone.", false
	}
	defer func() { r.last = car.pos }()
	if r.t < 0.05 {
		r.damage0 = car.damage
	}
	r.damage = math.Max(0, car.damage-r.damage0)
	if tl := r.spec.TimeLimit; tl > 0 {
		if r.t > tl {
			return fmt.Sprintf("Out of time: the garage closed at %s.", clock(tl)), false
		}
	}
	if md := r.spec.MaxDamage; md > 0 {
		if r.damage > md {
			return fmt.Sprintf("The Halcyon is damaged (%.0f %%): that's not how you bring a man his car back.", r.damage*100), false
		}
	}
	if !car.alive {
		return "The vehicle is wrecked.", false
	}
	cs := cargoOf(r.spec.ID)
	switch {
	case cs != nil:
		if car.resets != r.resets {
			return "The vehicle was recovered.", false
		}
		if r.boxes == 0 { // load the bed once the vehicle stands still
			v.Objective = "Loading the " + nouns(cs.noun, 2) + "..."
			if r.t > cargoSettle {
				r.boxes = len(w.LoadCargo(r.vehicle, cs.n, cs.half, cs.kg))
				r.inBed, r.loadedAt = r.boxes, r.t
				w.With(r.vehicle, func(veh *vehicle.Vehicle) { veh.Input.Handbrake = 0 })
				m.emit(missions.Event{Kind: "checkpoint", Mission: r.spec.ID, Text: fmt.Sprintf("%d %s loaded: off you go", r.boxes, nouns(cs.noun, r.boxes))})
			}
			return "", false
		}
		boxes := w.CargoOf(r.vehicle)
		n := 0
		w.With(r.vehicle, func(veh *vehicle.Vehicle) {
			for _, p := range boxes {
				if veh.InBed(p) {
					n++
				}
			}
		})
		if n < r.inBed {
			v.Warning = fmt.Sprintf("Lost %d %s!", r.inBed-n, nouns(cs.noun, r.inBed-n))
		}
		r.inBed = n
		drop := ground(e, cs.drop)
		v.Target = &drop
		v.Markers = []missions.Marker{{Kind: "drop", Pos: drop, Radius: DropRadius, Alpha: 1, Next: true}}
		v.Objective = "Deliver the boxes to the industrial depot"
		if r.spec.ID == PartsRun {
			v.Objective = "Get the parts to Mira's garage downtown"
		}
		v.Status = fmt.Sprintf("%s in the bed: %d / %d (at least %d)", strings.ToUpper(cs.noun[:1])+nouns(cs.noun, 2)[1:], n, r.boxes, cs.pass)
		if tl := r.spec.TimeLimit; tl > 0 {
			v.Status += " · closes in " + clock(tl-r.t)
		}
		if n < cs.pass && r.t > r.loadedAt+2 {
			return fmt.Sprintf("Too many %s lost: only %d left in the bed.", nouns(cs.noun, 2), n), false
		}
		if horiz(car.pos, drop) < DropRadius && r.t > r.loadedAt+2 {
			v.Objective = "Stop in the depot to unload"
			if car.speed < 1 {
				r.stopT += c.Dt
				if r.stopT > 1.5 {
					r.delivered = n
					return "", true
				}
			} else {
				r.stopT = 0
			}
		}
	case len(r.gates) > 0:
		if r.gate < len(r.gates) && r.gates[r.gate].Crossed(r.last, car.pos) {
			r.gate++
			if r.gate == len(r.gates) {
				return "", true
			}
			m.emit(missions.Event{Kind: "checkpoint", Mission: r.spec.ID, Text: fmt.Sprintf("CHECKPOINT %d/%d", r.gate, len(r.gates))})
		}
		for i, g := range r.gates {
			kind := "arch"
			switch {
			case i < r.gate:
				kind = "arch_done"
			case i == len(r.gates)-1:
				kind = "arch_finish"
			}
			v.Markers = append(v.Markers, missions.Marker{Kind: kind, Pos: g.Pos, Radius: g.HalfWidth, Alpha: 1,
				Next: i == r.gate, Yaw: math.Atan2(g.Dir.Y, g.Dir.X)})
		}
		next := r.gates[r.gate].Pos
		v.Target = &next
		v.Objective = fmt.Sprintf("CHECKPOINT %d/%d", r.gate, len(r.gates))
		v.Status = "Drive through the glowing arch"
		if r.gate == len(r.gates)-1 {
			v.Status = "Last one: through the finish arch"
		}
		if md := r.spec.MaxDamage; md > 0 {
			v.Status = fmt.Sprintf("Damage %.0f %% of %.0f %% allowed · %s", r.damage*100, md*100, v.Status)
			if r.damage > md*0.6 {
				v.Warning = "Careful: the Halcyon is getting knocked about"
			}
		}
	}
	return "", false
}

// Crossed reports whether a vehicle moving from a to b went through the
// gate: it crossed the gate's plane forwards, within the arch's width and
// not far above or below it.
func (g Gate) Crossed(a, b Vec3) bool {
	sa, sb := a.Sub(g.Pos).Dot(g.Dir), b.Sub(g.Pos).Dot(g.Dir)
	if !(sa < 0 && sb >= 0) {
		return false
	}
	k := sa / (sa - sb) // where along a->b the plane is crossed
	p := a.Add(b.Sub(a).Scale(k))
	side := V(-g.Dir.Y, g.Dir.X, 0)
	return math.Abs(p.Sub(g.Pos).Dot(side)) <= g.HalfWidth && math.Abs(p.Z-g.Pos.Z) < 5
}

func plural(n int) string {
	if n == 1 {
		return ""
	}
	return "es"
}

// score rates a finished run (0..3 stars) and lists its stats.
func (r *run) score() (int, []Stat) {
	switch r.spec.ID {
	case PartsRun:
		cs := cargoOf(PartsRun)
		stars := 1
		switch {
		case r.delivered == r.boxes && r.t < cs.gold:
			stars = 3
		case r.delivered >= cs.pass && r.t < cs.sil:
			stars = 2
		}
		return stars, []Stat{{"Crates delivered", fmt.Sprintf("%d of %d", r.delivered, r.boxes)}, {"Time", clock(r.t)},
			{"3 stars", "every crate, under " + clock(cs.gold)}}
	case Homecoming:
		stars := 1
		switch {
		case r.damage < 0.03 && r.t < 150:
			stars = 3
		case r.damage < 0.06:
			stars = 2
		}
		return stars, []Stat{{"Arches", fmt.Sprintf("%d of %d", len(r.gates), len(r.gates))}, {"Time", clock(r.t)},
			{"Damage", fmt.Sprintf("%.1f %%", r.damage*100)}, {"3 stars", "under 3 % damage and 2:30"}}
	case Cargo:
		stars := 1 // 3: at most one box lost (all of them earn Handle With Care)
		switch {
		case r.delivered >= r.boxes-1:
			stars = 3
		case r.delivered >= r.boxes-3:
			stars = 2
		}
		return stars, []Stat{{"Boxes delivered", fmt.Sprintf("%d of %d", r.delivered, r.boxes)}, {"Time", clock(r.t)}}
	case Checkpoint:
		stars := 1
		switch {
		case r.t < checkpointGold:
			stars = 3
		case r.t < checkpointSilver:
			stars = 2
		}
		return stars, []Stat{{"Checkpoints", fmt.Sprintf("%d of %d", len(r.gates), len(r.gates))}, {"Time", clock(r.t)},
			{"3 stars under", clock(checkpointGold)}}
	}
	return 1, nil
}

type record struct {
	key  string
	val  float64
	less bool // lower is better
}

func (r record) better(v, old float64) bool {
	if r.less {
		return v < old
	}
	return v > old
}

// records are the run's values kept as personal bests.
func (r *run) records() []record {
	switch r.spec.ID {
	case Cargo:
		return []record{{Cargo + "_boxes", float64(r.delivered), false}, {Cargo + "_time", r.t, true}}
	case PartsRun:
		return []record{{PartsRun + "_boxes", float64(r.delivered), false}, {PartsRun + "_time", r.t, true}}
	case Checkpoint:
		return []record{{Checkpoint + "_time", r.t, true}}
	case Homecoming:
		return []record{{Homecoming + "_time", r.t, true}, {Homecoming + "_damage", math.Max(r.damage, 1e-4), true}}
	}
	return nil
}

// nouns is a noun for a count: box, boxes; crate, crates.
func nouns(noun string, n int) string {
	switch {
	case n == 1:
		return noun
	case strings.HasSuffix(noun, "x"):
		return noun + "es"
	}
	return noun + "s"
}
