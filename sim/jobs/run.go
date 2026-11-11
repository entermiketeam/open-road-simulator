package jobs

import (
	"fmt"
	"math"

	. "openroad/sim/mathx"
	"openroad/sim/missions"
	"openroad/sim/vehicle"
	"openroad/sim/world"
)

// cleanup removes what the run put in the world (the pursuer).
func (r *run) cleanup() {
	if r.chaser != 0 && r.w != nil {
		r.w.Remove(r.chaser)
		r.chaser = 0
	}
}

// run is a mission in progress.
type run struct {
	idx     int
	spec    Spec
	vehicle int32
	route   Route
	t       float64
	resets  int
	last    Vec3
	way     int     // the next waypoint
	stopT   float64 // time stood still in the current stop zone
	upsideT float64 // time spent on its side or roof
	stage   string
	stages  []stageTime

	loaded, inBed, delivered int
	loadedAt                 float64

	// A chase (chase.go).
	w                  *world.World
	chaser             int32
	chaserOut, toldOut bool
	caughtT, stuckT    float64
	closest            float64
	at                 []float64 // distance along the route path at each point
}

type stageTime struct {
	name string
	t    float64
}

// cargoSettle is how long the vehicle stands before the crates go in.
const cargoSettle = 0.8

func horiz(a, b Vec3) float64 { return math.Hypot(a.X-b.X, a.Y-b.Y) }

// step advances a run: a failure reason, or done.
func (m *Manager) step(c *Ctx, r *run, v *missions.View) (string, bool) {
	w := c.World
	s := r.spec
	var pos, up Vec3
	var speed float64
	var resets int
	var wrecked bool
	if !w.With(r.vehicle, func(veh *vehicle.Vehicle) {
		pos, speed, resets = veh.Frame.C, veh.Frame.V.Len(), veh.Resets
		up = veh.Frame.Dir(V(0, 0, 1))
		wrecked = veh.Exploded || veh.PT.Engine.Health <= 0
	}) {
		return "The mission vehicle is gone.", false
	}
	defer func() { r.last = pos }()
	if wrecked {
		return "The vehicle is wrecked.", false
	}
	if resets != r.resets {
		if s.Cargo > 0 {
			return "The vehicle was recovered: the load is lost.", false
		}
		r.resets, r.last = resets, pos // recovered in place: carry on
	}
	if up.Z < 0.2 { // on its side or roof
		r.upsideT += c.Dt
		v.Warning = "Overturned! Recover it (R) or the mission fails"
		if r.upsideT > 6 {
			return "The vehicle overturned.", false
		}
	} else {
		r.upsideT = 0
	}
	if s.TimeLimit > 0 {
		if r.t > s.TimeLimit {
			return fmt.Sprintf("Out of time (%s).", clock(s.TimeLimit)), false
		}
		v.Status = "Time left " + clock(s.TimeLimit-r.t)
	}
	// Cargo: load the bed once the vehicle stands still, then count.
	if s.Cargo > 0 {
		if r.loaded == 0 {
			v.Objective = "Loading the crates..."
			if r.t > cargoSettle {
				r.loaded = len(w.LoadCargo(r.vehicle, s.Cargo, s.CargoHalf, s.CargoKg))
				r.inBed, r.loadedAt = r.loaded, r.t
				if r.loaded < s.CargoPass {
					return "The load doesn't fit in this vehicle.", false
				}
				w.With(r.vehicle, func(veh *vehicle.Vehicle) { veh.Input.Handbrake = 0 })
				m.emit(missions.Event{Kind: "checkpoint", Mission: s.ID, Text: fmt.Sprintf("%d crates loaded: off you go", r.loaded)})
			}
			r.markers(v)
			return "", false
		}
		n := 0
		boxes := w.CargoOf(r.vehicle)
		w.With(r.vehicle, func(veh *vehicle.Vehicle) {
			for _, p := range boxes {
				if veh.InBed(p) {
					n++
				}
			}
		})
		if n < r.inBed {
			v.Warning = fmt.Sprintf("Lost %d crate%s!", r.inBed-n, plural(r.inBed-n))
		}
		r.inBed = n
		cargo := fmt.Sprintf("Crates %d / %d (at least %d)", n, r.loaded, s.CargoPass)
		if s.CargoPass == r.loaded {
			cargo = fmt.Sprintf("Crates %d / %d: lose none", n, r.loaded)
		}
		if v.Status != "" {
			v.Status += " · " + cargo
		} else {
			v.Status = cargo
		}
		if n < s.CargoPass && r.t > r.loadedAt+2 {
			if s.CargoPass == r.loaded {
				return "A crate fell off: the delivery is spoiled.", false
			}
			return fmt.Sprintf("Too many crates lost: only %d left.", n), false
		}
	}
	if r.chaser != 0 && m.chase(c, r, pos, speed, v) {
		return "The black sedan caught you.", false
	}
	ways := r.route.Ways
	wp := ways[r.way]
	passed := false
	switch wp.Kind {
	case "arch", "finish":
		passed = wp.Gate.Crossed(r.last, pos)
	case "stop", "drop":
		rad := stopRadius
		if wp.Kind == "drop" {
			rad = dropRadius
		}
		if horiz(pos, wp.Gate.Pos) < rad {
			if speed < 1 {
				r.stopT += c.Dt
				v.Objective = "Hold still..."
			} else {
				v.Objective = "Stop here"
			}
			passed = r.stopT >= stopSeconds && (s.Cargo == 0 || r.t > r.loadedAt+2)
		} else {
			r.stopT = 0
		}
	}
	if passed {
		r.stopT = 0
		if wp.Stage != "" && wp.Stage != r.stage {
			r.beginStage(m, wp.Stage)
		}
		r.way++
		if r.way == len(ways) {
			r.endStage()
			r.delivered = r.inBed
			return "", true
		}
		text := fmt.Sprintf("CHECKPOINT %d/%d · %s", r.way, len(ways), clock(r.t))
		if wp.Kind == "stop" {
			text = fmt.Sprintf("Delivered to %s · %s", wp.Label, clock(r.t))
		}
		m.emit(missions.Event{Kind: "checkpoint", Mission: s.ID, Text: text})
		wp = ways[r.way]
	}
	r.markers(v)
	next := wp.Gate.Pos
	v.Target = &next
	if v.Objective == "" {
		switch wp.Kind {
		case "stop":
			v.Objective = "Stop at " + wp.Label
		case "drop":
			v.Objective = "Unload at " + wp.Label
		default:
			v.Objective = fmt.Sprintf("CHECKPOINT %d/%d", r.way+1, len(ways))
		}
	}
	if r.stage != "" {
		v.Objective = r.stage + " · " + v.Objective
	}
	return "", false
}

func (r *run) beginStage(m *Manager, name string) {
	r.endStage()
	r.stage = name
	r.stages = append(r.stages, stageTime{name: "Stage " + fmt.Sprint(len(r.stages)+1) + ": " + name, t: -r.t})
	m.emit(missions.Event{Kind: "checkpoint", Mission: r.spec.ID, Text: fmt.Sprintf("STAGE %d: %s", len(r.stages), name)})
}

func (r *run) endStage() {
	if n := len(r.stages); n > 0 && r.stages[n-1].t < 0 {
		r.stages[n-1].t += r.t
	}
}

// markers adds the waypoints to the HUD.
func (r *run) markers(v *missions.View) {
	for i, wp := range r.route.Ways {
		g := wp.Gate
		switch wp.Kind {
		case "stop", "drop":
			if i < r.way {
				continue
			}
			v.Markers = append(v.Markers, missions.Marker{Kind: "drop", Pos: g.Pos, Radius: map[bool]float64{true: dropRadius, false: stopRadius}[wp.Kind == "drop"],
				Alpha: 1, Next: i == r.way})
		default:
			kind := "arch"
			switch {
			case i < r.way:
				kind = "arch_done"
			case wp.Kind == "finish":
				kind = "arch_finish"
			}
			v.Markers = append(v.Markers, missions.Marker{Kind: kind, Pos: g.Pos, Radius: g.HalfWidth, Alpha: 1,
				Next: i == r.way, Yaw: math.Atan2(g.Dir.Y, g.Dir.X)})
		}
	}
}

func plural(n int) string {
	if n == 1 {
		return ""
	}
	return "s"
}
