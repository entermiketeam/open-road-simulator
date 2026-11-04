package world

import (
	"errors"
	"math"

	. "openroad/sim/mathx"
	"openroad/sim/vehicle"
)

// Trailer hitches.
//
// A truck's tow hitch and a trailer's coupling eye are single nodes of
// their soft bodies (vehicle.Vehicle.HitchNode / CouplingNode). Coupled,
// they are joined by a ball joint: a stiff spring and damper between the two
// nodes, applied every substep inside the pair's island, so the trailer
// pulls, pushes and articulates through its drawbar and the truck feels its
// weight. The bodies still collide with each other, which is what stops a
// jackknife. A hitch tears loose if overloaded (a crash) or if either node
// is torn off with its part.
//
// Only vehicles that have a hitch (the trucks) can couple; the eye must be
// within HitchReach of the hitch. Coupling eases the eye onto the hitch over
// a second and a half instead of snapping it there.

const (
	HitchReach    = 1.0   // horizontal reach to couple (m)
	HitchReachZ   = 0.6   // vertical tolerance (m)
	hitchK        = 1.5e6 // ball-joint stiffness (N/m)
	hitchC        = 9e3   // damping (N·s/m)
	hitchBreak    = 3.2e5 // force that tears the hitch off (N)
	hitchEngageT  = 1.5   // seconds to draw the eye onto the hitch
	hitchMaxSlack = 1.5   // separation that means the joint has failed (m)
)

// Hitch errors.
var (
	ErrNotTruck  = errors.New("only trucks can tow the trailer")
	ErrNoTrailer = errors.New("no trailer within reach of the hitch: reverse up to the trailer's drawbar")
)

type coupling struct {
	truck, trailer int32
	gap            Vec3    // separation when coupling began (eased to zero)
	t              float64 // time since coupling began
}

// Hitch couples the nearest free trailer to a truck's hitch and returns its
// id.
func (w *World) Hitch(truckID int32) (int32, error) {
	w.mu.Lock()
	defer w.mu.Unlock()
	tr := w.find(truckID)
	if tr == nil {
		return 0, errors.New("no such vehicle")
	}
	h := tr.HitchNode()
	if h < 0 {
		return 0, ErrNotTruck
	}
	if c := w.couplingOf(truckID); c != nil {
		return c.trailer, nil
	}
	hp := tr.Body.Nodes[h].Pos
	best, bestD := (*vehicle.Vehicle)(nil), HitchReach
	for _, v := range w.vehicles {
		c := v.CouplingNode()
		if c < 0 || w.couplingOf(v.ID) != nil {
			continue
		}
		p := v.Body.Nodes[c].Pos
		d := math.Hypot(p.X-hp.X, p.Y-hp.Y)
		if d <= bestD && math.Abs(p.Z-hp.Z) <= HitchReachZ {
			best, bestD = v, d
		}
	}
	if best == nil {
		return 0, ErrNoTrailer
	}
	cp := best.Body.Nodes[best.CouplingNode()].Pos
	w.couplings = append(w.couplings, &coupling{truck: truckID, trailer: best.ID, gap: hp.Sub(cp)})
	best.Coupled = true
	w.sleepOf(tr).wake()
	w.sleepOf(best).wake()
	return best.ID, nil
}

// Unhitch releases whatever is coupled to a vehicle (truck or trailer). It
// returns the other vehicle's id, or 0 if nothing was coupled.
func (w *World) Unhitch(id int32) int32 {
	w.mu.Lock()
	defer w.mu.Unlock()
	c := w.couplingOf(id)
	if c == nil {
		return 0
	}
	w.dropCoupling(c, "")
	if c.truck == id {
		return c.trailer
	}
	return c.truck
}

// Coupled returns the vehicle coupled to id (0 if none).
func (w *World) Coupled(id int32) int32 {
	w.mu.Lock()
	defer w.mu.Unlock()
	if c := w.couplingOf(id); c != nil {
		if c.truck == id {
			return c.trailer
		}
		return c.truck
	}
	return 0
}

// TrailerInReach returns the id of a free trailer whose eye is within reach
// of a truck's hitch (0 if none). For HUD hints.
func (w *World) TrailerInReach(truckID int32) int32 {
	w.mu.Lock()
	defer w.mu.Unlock()
	tr := w.find(truckID)
	if tr == nil || tr.HitchNode() < 0 || w.couplingOf(truckID) != nil {
		return 0
	}
	hp := tr.Body.Nodes[tr.HitchNode()].Pos
	for _, v := range w.vehicles {
		c := v.CouplingNode()
		if c < 0 || w.couplingOf(v.ID) != nil {
			continue
		}
		p := v.Body.Nodes[c].Pos
		if math.Hypot(p.X-hp.X, p.Y-hp.Y) <= HitchReach && math.Abs(p.Z-hp.Z) <= HitchReachZ {
			return v.ID
		}
	}
	return 0
}

func (w *World) couplingOf(id int32) *coupling {
	for _, c := range w.couplings {
		if c.truck == id || c.trailer == id {
			return c
		}
	}
	return nil
}

// dropCoupling removes a coupling; reason != "" reports it as an event.
func (w *World) dropCoupling(c *coupling, reason string) {
	for i, x := range w.couplings {
		if x == c {
			w.couplings = append(w.couplings[:i], w.couplings[i+1:]...)
			break
		}
	}
	if t := w.find(c.trailer); t != nil {
		t.Coupled = false
		t.Input = vehicle.Input{Handbrake: 1}
		w.sleepOf(t).wake()
	}
	if reason != "" {
		w.events = append(w.events, Event{Kind: "unhitched", Vehicle: c.truck, Name: reason})
	}
}

// removeCouplings drops every coupling of a vehicle (removed or reset).
func (w *World) removeCouplings(id int32) {
	for c := w.couplingOf(id); c != nil; c = w.couplingOf(id) {
		w.dropCoupling(c, "")
	}
}

// joint is a coupling resolved to the bodies of one island.
type joint struct {
	c              *coupling
	truck, trailer *vehicle.Vehicle
	broken         bool
}

// islandJoints returns the couplings whose two vehicles are both in items.
func (w *World) islandJoints(items []*item) []*joint {
	var out []*joint
	for _, c := range w.couplings {
		var a, b *vehicle.Vehicle
		for _, it := range items {
			if it.veh == nil {
				continue
			}
			if it.veh.ID == c.truck {
				a = it.veh
			}
			if it.veh.ID == c.trailer {
				b = it.veh
			}
		}
		if a != nil && b != nil {
			out = append(out, &joint{c: c, truck: a, trailer: b})
		}
	}
	return out
}

// apply adds the ball-joint forces for one substep and passes the truck's
// brake to the trailer.
func (j *joint) apply(dt float64) {
	if j.broken {
		return
	}
	hn, cn := j.truck.HitchNode(), j.trailer.CouplingNode()
	h, c := &j.truck.Body.Nodes[hn], &j.trailer.Body.Nodes[cn]
	if h.Disabled || c.Disabled {
		j.broken = true
		return
	}
	j.c.t += dt
	ease := 1 - Smoothstep(0, hitchEngageT, j.c.t)
	d := h.Pos.Sub(c.Pos).Sub(j.c.gap.Scale(ease))
	if d.Len() > hitchMaxSlack {
		j.broken = true
		return
	}
	f := d.Scale(hitchK).Add(h.Vel.Sub(c.Vel).Scale(hitchC))
	if f.Len() > hitchBreak && ease == 0 {
		j.broken = true
		return
	}
	c.Force = c.Force.Add(f)
	h.Force = h.Force.Sub(f)
	j.trailer.Input = vehicle.Input{Brake: j.truck.BrakeDemand()}
}

// settleJoints drops the joints that broke during the frame.
func (w *World) settleJoints(js []*joint) {
	for _, j := range js {
		if j.broken {
			w.dropCoupling(j.c, "The trailer tore loose from the hitch!")
		}
	}
}

// SpawnTrailer parks a trailer behind a vehicle, lined up with it, its
// coupling eye a short gap behind the vehicle's hitch (or rear end). Any
// vehicle can have one parked behind it; only trucks can hitch it.
func (w *World) SpawnTrailer(defID string, behind int32) (int32, error) {
	d, err := vehicle.Lookup(defID)
	if err != nil {
		return 0, err
	}
	if d.Category != vehicle.CategoryTrailer {
		return 0, errors.New(d.Name + " is not a trailer")
	}
	w.mu.Lock()
	v := w.find(behind)
	if v == nil {
		w.mu.Unlock()
		return 0, errors.New("no such vehicle")
	}
	v.Frame.Update(v.Body)
	fwd := v.Frame.Dir(V(1, 0, 0))
	fwd.Z = 0
	fwd = fwd.Norm()
	var back Vec3 // the point the eye should sit behind
	if h := v.HitchNode(); h >= 0 {
		back = v.Body.Nodes[h].Pos
	} else {
		sh := v.Def.Shape
		back = v.Frame.ToWorld(V(-sh.Wheelbase/2-sh.RearOverhang, 0, 0))
	}
	w.mu.Unlock()
	eyeX := d.Shape.Wheelbase/2 + d.Shape.FrontOverhang + vehicle.DrawbarLength
	pos := back.Sub(fwd.Scale(0.6 + eyeX))
	return w.SpawnAt(defID, pos, math.Atan2(fwd.Y, fwd.X))
}
