package world

import (
	"math"

	. "openroad/sim/mathx"
	"openroad/sim/ragdoll"
	"openroad/sim/softbody"
	"openroad/sim/vehicle"
)

// Limits protect performance: the oldest objects are removed first.
const (
	MaxDebris  = 80
	MaxDummies = 12
)

// Debris is a part that came off a vehicle: an independent soft body.
type Debris struct {
	ID     int32
	Owner  int32  // vehicle it came from
	Def    string // vehicle definition (for its mesh)
	Name   string
	Orig   []int32 // original vehicle node index of each node
	Wheel  *vehicle.WheelPiece
	Body   *softbody.Body
	Cargo  bool // a piece of load (rock), not a part of its vehicle
	asleep bool
	still  float64
	age    float64
	// separated becomes true once the piece has left its vehicle's bounds
	// (after the ghost time); only then does it collide with its own wreck.
	separated bool
}

// ghostTime is how long a freshly detached piece ignores its own vehicle
// and sibling pieces, so parts that were intertwined inside the car can
// separate without being blasted apart by contact forces.
const ghostTime = 1.0

// Asleep reports whether the piece has come to rest (not simulated).
func (d *Debris) Asleep() bool { return d.asleep }

// Dummy is a crash test dummy ragdoll, standing free or seated in a vehicle.
type Dummy struct {
	ID     int32
	Body   *softbody.Body
	Seat   *Occupant // nil when not in a vehicle
	asleep bool
	still  float64
}

// Event is something the game layer may want to show.
type Event struct {
	Kind    string // "detach", "exploded"
	Vehicle int32
	Name    string
}

// Debris returns the current debris (callers must not mutate concurrently with Step).
func (w *World) Debris() []*Debris {
	w.mu.Lock()
	defer w.mu.Unlock()
	return append([]*Debris(nil), w.debris...)
}

// Dummies returns the current dummies.
func (w *World) Dummies() []*Dummy {
	w.mu.Lock()
	defer w.mu.Unlock()
	return append([]*Dummy(nil), w.dummies...)
}

// TakeEvents returns and clears pending events.
func (w *World) TakeEvents() []Event {
	w.mu.Lock()
	defer w.mu.Unlock()
	e := w.events
	w.events = nil
	return e
}

// SpawnDummy places a standing crash test dummy at pos (ground height is
// found automatically). The oldest dummy is removed beyond MaxDummies.
func (w *World) SpawnDummy(pos Vec3, yaw float64) int32 {
	w.mu.Lock()
	defer w.mu.Unlock()
	pos.Z = w.Env.Ground(pos.Add(V(0, 0, 3))).Point.Z
	w.nextObj++
	w.dummies = append(w.dummies, &Dummy{ID: w.nextObj, Body: ragdoll.New(pos, yaw)})
	if len(w.dummies) > MaxDummies {
		w.dummies = w.dummies[1:]
	}
	return w.nextObj
}

// ClearDummies removes all dummies.
func (w *World) ClearDummies() {
	w.mu.Lock()
	w.dummies = nil
	w.mu.Unlock()
}

// ClearDebris removes all debris.
func (w *World) ClearDebris() {
	w.mu.Lock()
	w.debris = nil
	w.mu.Unlock()
}

func (w *World) removeDebrisOf(owner int32) {
	out := w.debris[:0]
	for _, d := range w.debris {
		if d.Owner != owner {
			out = append(out, d)
		}
	}
	w.debris = out
}

// afterStep runs on the stepping goroutine after all islands finished:
// collects detached parts, sleeps resting objects, recovers blow-ups.
func (w *World) afterStep(span float64) {
	for _, v := range w.vehicles {
		if vs := w.sleepOf(v); vs.kinematic {
			continue
		} else if idle(v) && !(w.grab != nil && w.grab.ID == v.ID && (w.grab.Kind == GrabVehicle || w.grab.Kind == GrabPart || w.grab.Kind == GrabWheel)) {
			sleepCheck(v.Body, &vs.still, &vs.asleep, span)
		} else {
			vs.wake()
		}
		for _, p := range v.TakeDetached() {
			w.nextObj++
			d := &Debris{ID: w.nextObj, Owner: v.ID, Def: v.Def.ID,
				Name: p.Name, Orig: p.Orig, Wheel: p.Wheel, Body: p.Body}
			w.debris = append(w.debris, d)
			w.events = append(w.events, Event{Kind: "detach", Vehicle: v.ID, Name: p.Name})
			if w.grab != nil && w.grab.Kind == GrabWheel {
				w.retargetGrab(v, d, [4]string{"wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"}[w.grab.Wheel%4])
			} else {
				w.retargetGrab(v, d, "")
			}
		}
		if v.Exploded || !v.Body.Finite() {
			// Numerical blow-up: repair the vehicle rather than let it
			// poison the simulation.
			v.Exploded = true
			v.Reset(w.Env, false)
			w.removeDebrisOf(v.ID)
			w.events = append(w.events, Event{Kind: "exploded", Vehicle: v.ID})
		}
	}
	if len(w.debris) > MaxDebris { // the oldest wreckage goes first; a load in transit stays
		drop := len(w.debris) - MaxDebris
		keep := w.debris[:0]
		for _, d := range w.debris {
			if drop > 0 && !d.Cargo {
				drop--
				continue
			}
			keep = append(keep, d)
		}
		if len(keep) > MaxDebris {
			keep = keep[len(keep)-MaxDebris:]
		}
		w.debris = keep
	}
	// Drop a grab whose object no longer exists.
	if g := w.grab; g != nil {
		alive := false
		switch g.Kind {
		case GrabDebris:
			alive = w.findDebris(g.ID) != nil
		case GrabDummy:
			alive = w.findDummy(g.ID) != nil
		default:
			alive = w.find(g.ID) != nil
		}
		if !alive {
			w.grab = nil
		}
	}
	owners := map[int32]*vehicle.Vehicle{}
	for _, v := range w.vehicles {
		owners[v.ID] = v
	}
	keepD := w.debris[:0]
	for _, d := range w.debris {
		d.age += span
		if !d.separated && d.age > ghostTime {
			if o := owners[d.Owner]; o == nil || !aabbOverlap(d.Body, o.Body) {
				d.separated = true
			}
		}
		if !d.Body.Finite() {
			continue
		}
		sleepCheck(d.Body, &d.still, &d.asleep, span)
		keepD = append(keepD, d)
	}
	w.debris = keepD
	keepM := w.dummies[:0]
	for _, d := range w.dummies {
		if !d.Body.Finite() {
			continue
		}
		if o := d.Seat; o != nil { // a seated dummy sleeps and wakes with its car
			if v := w.find(o.Vehicle); v != nil {
				if _, ok := o.xform(v.Body); !ok {
					d.Seat = nil // the seat's mounting was torn off: thrown free
					sleepCheck(d.Body, &d.still, &d.asleep, span)
					keepM = append(keepM, d)
					continue
				}
				d.asleep, d.still = w.sleepOf(v).asleep, 0
				keepM = append(keepM, d)
				continue
			}
			d.Seat = nil // its car is gone: it's just a ragdoll now
		}
		sleepCheck(d.Body, &d.still, &d.asleep, span)
		keepM = append(keepM, d)
	}
	w.dummies = keepM
}

// sleepCheck puts a body to sleep after it has been nearly still for 1.5 s.
func sleepCheck(b *softbody.Body, still *float64, asleep *bool, span float64) {
	if *asleep {
		return
	}
	maxV := 0.0
	for i := range b.Nodes {
		if !b.Nodes[i].Disabled {
			maxV = math.Max(maxV, b.Nodes[i].Vel.LenSq())
		}
	}
	// Judge by whole-body motion; a single jittering contact node (e.g.
	// pressed under a wreck) must not keep a resting piece awake.
	if b.AverageVelocity().Len() < 0.05 && maxV < 1 {
		*still += span
	} else {
		*still = 0
	}
	if *still > 1.5 {
		*asleep = true
		for i := range b.Nodes {
			b.Nodes[i].Vel = Vec3{}
		}
	}
}

func aabbOverlap(a, b *softbody.Body) bool {
	amin, amax := a.AABB()
	bmin, bmax := b.AABB()
	return amin.X <= bmax.X && bmin.X <= amax.X && amin.Y <= bmax.Y && bmin.Y <= amax.Y &&
		amin.Z <= bmax.Z && bmin.Z <= amax.Z
}

// vehicleSleep lets parked vehicles stop being simulated: a vehicle with no
// driver input that has been still for a moment sleeps until someone
// drives it, grabs it, resets it or something awake touches it.
type vehicleSleep struct {
	asleep bool
	still  float64
	// kinematic: moved by its owner (distant traffic), never simulated
	// until switched back.
	kinematic bool
}

func (s *vehicleSleep) wake() {
	if !s.kinematic {
		s.asleep, s.still = false, 0
	}
}

// SetKinematic takes a vehicle out of the simulation (on) so its owner can
// move it with Vehicle.Glide, or puts it back (off).
func (w *World) SetKinematic(id int32, on bool) {
	w.mu.Lock()
	defer w.mu.Unlock()
	if v := w.find(id); v != nil {
		s := w.sleepOf(v)
		s.kinematic = on
		if on {
			s.asleep = true
		} else {
			s.wake()
		}
	}
}

func (w *World) sleepOf(v *vehicle.Vehicle) *vehicleSleep {
	if w.vsleep == nil {
		w.vsleep = map[*vehicle.Vehicle]*vehicleSleep{}
	}
	s := w.vsleep[v]
	if s == nil {
		s = &vehicleSleep{}
		w.vsleep[v] = s
	}
	return s
}

// idle reports whether nobody is driving the vehicle (the handbrake may be on).
func idle(v *vehicle.Vehicle) bool {
	in := v.Input
	return in.Throttle < 0.01 && in.Brake < 0.01 && math.Abs(in.Steer) < 0.01 && !v.EngineSettling() && !v.TipperMoving()
}

// LoadTipper fills a dump truck's body with its rock load (separate soft
// bodies: they ride on the floor, shift under braking and slide out when
// the body is tipped). Any earlier load of this truck is removed.
func (w *World) LoadTipper(id int32) int {
	w.mu.Lock()
	defer w.mu.Unlock()
	return w.loadTipper(id)
}

func (w *World) loadTipper(id int32) int {
	v := w.find(id)
	if v == nil || !v.HasTipper() {
		return 0
	}
	keep := w.debris[:0]
	for _, d := range w.debris {
		if !(d.Cargo && d.Owner == id) {
			keep = append(keep, d)
		}
	}
	w.debris = keep
	ts := v.Def.Tipper
	kg := ts.Load / float64(ts.LoadRocks)
	spots, half := v.TipperLoadSpots(ts.LoadRocks, kg)
	for i, p := range spots {
		w.nextObj++
		w.debris = append(w.debris, &Debris{ID: w.nextObj, Owner: id, Name: "rock", Cargo: true,
			Body: rockBody(p, half, kg, v.Frame.Q, i), separated: true})
	}
	w.sleepOf(v).wake()
	return len(spots)
}

// LoadCargo puts n cargo boxes (edge 2·half, kg each) into a vehicle's
// open bed and returns their ids. Each box is its own soft body: boxes
// ride on the bed floor, slide, tip, collide with each other and the bed,
// and fall out if the driver is careless. Any earlier boxes of this
// vehicle are removed.
func (w *World) LoadCargo(id int32, n int, half, kg float64) []int32 {
	w.mu.Lock()
	defer w.mu.Unlock()
	v := w.find(id)
	if v == nil {
		return nil
	}
	keep := w.debris[:0]
	for _, d := range w.debris {
		if !(d.Cargo && d.Owner == id && d.Name == CargoBox) {
			keep = append(keep, d)
		}
	}
	w.debris = keep
	var ids []int32
	for _, p := range v.BedSpots(n, half) {
		w.nextObj++
		b := rockBody(p, half, kg, v.Frame.Q, -1)
		for k := range b.Nodes {
			b.Nodes[k].Friction = 0.5                 // cardboard on steel
			b.Nodes[k].Radius = vehicle.BoxNodeRadius // the box's corners, not a rounded lump
		}
		w.debris = append(w.debris, &Debris{ID: w.nextObj, Owner: id, Name: CargoBox, Cargo: true, Body: b, separated: true})
		ids = append(ids, w.nextObj)
	}
	w.sleepOf(v).wake()
	return ids
}

// CargoBox names the cargo boxes LoadCargo puts in a bed.
const CargoBox = "box"

// CargoOf returns the positions of a vehicle's remaining cargo boxes by id
// (boxes removed from the world are missing).
func (w *World) CargoOf(owner int32) map[int32]Vec3 {
	w.mu.Lock()
	defer w.mu.Unlock()
	out := map[int32]Vec3{}
	for _, d := range w.debris {
		if d.Cargo && d.Owner == owner && d.Name == CargoBox {
			out[d.ID] = d.Body.CenterOfMass()
		}
	}
	return out
}

// rockBody is a lump of rock: a slightly irregular braced box (a seed < 0
// gives a regular box: cargo).
func rockBody(c Vec3, half, kg float64, q Quat, seed int) *softbody.Body {
	b := softbody.NewBody(int(vehicle.NumParts))
	b.DepthMax = 0.8 * half // a node pushed into the rock never "touches" its far side
	m := kg / 8
	jit := func(k int) float64 { // 0.85..1.15, fixed per rock and corner
		if seed < 0 {
			return 1
		}
		return 0.85 + 0.3*math.Abs(math.Mod(math.Sin(float64(seed*13+k)*12.9898)*43758.5453, 1))
	}
	for k := 0; k < 8; k++ {
		l := V(float64(k&1*2-1), float64(k>>1&1*2-1), float64(k>>2&1*2-1)).Scale(half * jit(k))
		n := b.AddNode(c.Add(q.Rotate(l)), m, 0.05, int(vehicle.PartExtra))
		b.Nodes[n].Friction = 0.6 // rock on steel
	}
	spec := softbody.BeamSpec{K: m * 2e5, C: m * 30}
	for i := int32(0); i < 8; i++ {
		for j := i + 1; j < 8; j++ {
			b.AddBeam(i, j, spec, int(vehicle.PartExtra))
		}
	}
	faces := [][4]int32{{0, 1, 3, 2}, {4, 6, 7, 5}, {0, 4, 5, 1}, {2, 3, 7, 6}, {0, 2, 6, 4}, {1, 5, 7, 3}}
	ctr := c
	for _, f := range faces {
		for _, t := range [][3]int32{{f[0], f[1], f[2]}, {f[0], f[2], f[3]}} {
			pa, pb, pc := b.Nodes[t[0]].Rest, b.Nodes[t[1]].Rest, b.Nodes[t[2]].Rest
			if pb.Sub(pa).Cross(pc.Sub(pa)).Dot(pa.Sub(ctr)) < 0 {
				t[1], t[2] = t[2], t[1]
			}
			b.AddTri(t[0], t[1], t[2], int(vehicle.PartExtra), vehicle.MatTrim)
		}
	}
	return b
}

// wakeDriven wakes sleeping vehicles that are being driven or were set
// moving from outside (e.g. Launch).
func (w *World) wakeDriven() {
	for _, v := range w.vehicles {
		s := w.sleepOf(v)
		if s.asleep && (!idle(v) || v.Body.AverageVelocity().Len() > 0.05) {
			s.wake()
		}
	}
}

// VehicleAsleep reports whether a vehicle is currently sleeping.
func (w *World) VehicleAsleep(id int32) bool {
	w.mu.Lock()
	defer w.mu.Unlock()
	if v := w.find(id); v != nil {
		s := w.sleepOf(v)
		return s.asleep && !s.kinematic // a kinematic vehicle still moves
	}
	return false
}

// SimulatedVehicles counts the vehicles whose physics runs (neither asleep
// nor moved kinematically by their owner).
func (w *World) SimulatedVehicles() int {
	w.mu.Lock()
	defer w.mu.Unlock()
	n := 0
	for _, v := range w.vehicles {
		if s := w.sleepOf(v); !s.asleep && !s.kinematic {
			n++
		}
	}
	return n
}

// VehicleKinematic reports whether a vehicle is moved by its owner (distant
// traffic gliding along its lane) instead of being simulated.
func (w *World) VehicleKinematic(id int32) bool {
	w.mu.Lock()
	defer w.mu.Unlock()
	if v := w.find(id); v != nil {
		return w.sleepOf(v).kinematic
	}
	return false
}
