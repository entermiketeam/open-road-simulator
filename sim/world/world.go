// Package world owns the environment and all vehicles and advances the
// simulation at a fixed rate.
//
// Multithreading: each frame, vehicles are grouped into "islands" whose
// bounding boxes (expanded by how far they can travel this frame) overlap.
// Islands cannot interact during the frame, so each island runs all of its
// substeps on its own goroutine with no per-substep synchronisation.
// Vehicles inside one island are stepped together so their soft bodies can
// collide with each other every substep.
package world

import (
	"fmt"
	"sort"
	"sync"

	"openroad/sim/env"
	. "openroad/sim/mathx"
	"openroad/sim/softbody"
	"openroad/sim/vehicle"
)

// DefaultRate is the physics rate (Hz).
const DefaultRate = 2000

// World is the simulation root. All exported methods are safe for
// concurrent use; the C API calls them from the engine's game thread.
type World struct {
	mu        sync.Mutex
	Env       *env.Environment
	Gravity   Vec3
	Rate      float64 // substeps per second
	TimeScale float64 // 1 = real time
	MaxSteps  int     // cap per Step call (prevents spiral of death)
	Paused    bool
	// DayLength is the real-time length of an in-game day (s); 0 stops the
	// clock.
	DayLength float64
	// Upgrades lists vehicle definitions whose unlockable upgrade is
	// applied when they are spawned (vehicle.Def.Upgraded).
	Upgrades map[string]bool

	vehicles []*vehicle.Vehicle
	debris   []*Debris
	dummies  []*Dummy
	nextObj  int32
	events   []Event
	grab     *Grab
	vsleep   map[*vehicle.Vehicle]*vehicleSleep
	// couplings are the trailers on trucks' hitches (hitch.go).
	couplings []*coupling
	nextID    int32
	hour      float64
	acc       float64
	simTime   float64
	// LastSubsteps is how many substeps the last Step call ran.
	LastSubsteps int
}

// New creates a world on the named map.
func New(mapName string) (*World, error) {
	e, err := env.Build(mapName)
	if err != nil {
		return nil, err
	}
	return &World{Env: e, Gravity: V(0, 0, -9.81), Rate: DefaultRate, TimeScale: 1, MaxSteps: 200, nextID: 1,
		DayLength: DefaultDayLength, hour: DefaultHour, Upgrades: map[string]bool{}}, nil
}

// SpawnAt adds a vehicle with its wheels on the ground at pos.
func (w *World) SpawnAt(defID string, pos Vec3, yaw float64) (int32, error) {
	d, err := vehicle.Lookup(defID)
	if err != nil {
		return 0, err
	}
	w.mu.Lock()
	defer w.mu.Unlock()
	if w.Upgrades[defID] {
		d = d.Upgraded()
	}
	pos.Z = w.Env.Ground(pos.Add(V(0, 0, 3))).Point.Z
	v := vehicle.New(d, pos, yaw)
	v.ID = w.nextID
	w.nextID++
	w.vehicles = append(w.vehicles, v)
	w.loadTipper(v.ID) // dump trucks arrive loaded
	return v.ID, nil
}

// Spawn adds a vehicle at a named spawn point (moved to the nearest good
// place if the point itself is too steep, soft or blocked: env.SafeSpawn).
func (w *World) Spawn(defID, spawnName string) (int32, error) {
	s := w.Env.SafeSpawn(w.Env.SpawnByName(spawnName))
	return w.SpawnAt(defID, s.Pos, s.Yaw)
}

// Remove deletes a vehicle.
func (w *World) Remove(id int32) bool {
	w.mu.Lock()
	defer w.mu.Unlock()
	for i, v := range w.vehicles {
		if v.ID == id {
			w.vehicles = append(w.vehicles[:i], w.vehicles[i+1:]...)
			delete(w.vsleep, v)
			w.removeDebrisOf(id)
			w.removeOccupants(id, -1)
			w.removeCouplings(id)
			return true
		}
	}
	return false
}

// Vehicle returns a vehicle by id (nil if missing). Callers that mutate the
// vehicle concurrently with Step must hold the lock via With.
func (w *World) Vehicle(id int32) *vehicle.Vehicle {
	w.mu.Lock()
	defer w.mu.Unlock()
	return w.find(id)
}

func (w *World) find(id int32) *vehicle.Vehicle {
	for _, v := range w.vehicles {
		if v.ID == id {
			return v
		}
	}
	return nil
}

// With runs fn on a vehicle while holding the world lock.
func (w *World) With(id int32, fn func(v *vehicle.Vehicle)) bool {
	w.mu.Lock()
	defer w.mu.Unlock()
	v := w.find(id)
	if v == nil {
		return false
	}
	fn(v)
	return true
}

// IDs returns the ids of all vehicles.
func (w *World) IDs() []int32 {
	w.mu.Lock()
	defer w.mu.Unlock()
	ids := make([]int32, len(w.vehicles))
	for i, v := range w.vehicles {
		ids[i] = v.ID
	}
	return ids
}

// SimTime returns simulated seconds.
func (w *World) SimTime() float64 {
	w.mu.Lock()
	defer w.mu.Unlock()
	return w.simTime
}

// Reset repairs a vehicle; atSpawn returns it to its spawn point,
// otherwise it is set upright where it is. Parts it had shed are removed.
func (w *World) Reset(id int32, atSpawn bool) bool {
	ok := w.With(id, func(v *vehicle.Vehicle) {
		w.removeCouplings(id) // a recovered truck leaves its trailer where it stands
		v.Reset(w.Env, atSpawn)
		w.sleepOf(v).wake()
		w.reseat(v)
	})
	if ok {
		w.mu.Lock()
		w.removeDebrisOf(id)
		w.loadTipper(id) // a recovered dump truck comes back loaded
		w.mu.Unlock()
	}
	return ok
}

// Step advances the simulation by a frame of dt real seconds.
func (w *World) Step(dt float64) {
	w.mu.Lock()
	defer w.mu.Unlock()
	if w.Paused || dt <= 0 {
		w.LastSubsteps = 0
		return
	}
	sub := 1 / w.Rate
	w.acc += dt * w.TimeScale
	n := int(w.acc / sub)
	if n > w.MaxSteps {
		n = w.MaxSteps
		w.acc = 0
	} else {
		w.acc -= float64(n) * sub
	}
	w.LastSubsteps = n
	if n == 0 {
		return
	}
	w.wakeDriven()
	islands := w.islands(float64(n) * sub)
	joints := make([][]*joint, len(islands))
	for i, isl := range islands {
		joints[i] = w.islandJoints(isl)
	}
	if len(islands) == 1 {
		w.runIsland(islands[0], joints[0], n, sub)
	} else {
		var wg sync.WaitGroup
		for i, isl := range islands {
			wg.Add(1)
			go func(isl []*item, js []*joint) {
				defer wg.Done()
				w.runIsland(isl, js, n, sub)
			}(isl, joints[i])
		}
		wg.Wait()
	}
	for _, js := range joints {
		w.settleJoints(js)
	}
	w.simTime += float64(n) * sub
	w.advanceClock(float64(n) * sub)
	w.afterStep(float64(n) * sub)
}

// item is anything simulated: a vehicle, a debris piece or a dummy.
type item struct {
	vs   *vehicleSleep
	veh  *vehicle.Vehicle
	deb  *Debris
	dum  *Dummy
	body *softbody.Body
}

// boxContactDepth limits how far behind a face a cargo box's contact reaches.
const boxContactDepth = 0.12

func (it *item) isBox() bool { return it.deb != nil && it.deb.Cargo && it.deb.Name == CargoBox }

func (it *item) asleep() bool {
	if it.vs != nil {
		return it.vs.asleep
	}
	if it.deb != nil {
		return it.deb.asleep
	}
	if it.dum != nil {
		return it.dum.asleep
	}
	return false
}

func (it *item) wake() {
	if it.vs != nil {
		it.vs.asleep, it.vs.still = false, 0
	}
	if it.deb != nil {
		it.deb.asleep, it.deb.still = false, 0
	}
	if it.dum != nil {
		it.dum.asleep, it.dum.still = false, 0
	}
}

// ghosted reports whether a pair must not collide yet: a fresh debris
// piece and its own vehicle or a sibling piece.
func ghosted(a, b *item) bool {
	owner := func(it *item) (int32, bool) {
		if it.veh != nil {
			return it.veh.ID, false
		}
		if it.deb != nil {
			return it.deb.Owner, !it.deb.separated
		}
		if it.dum != nil && it.dum.Seat != nil {
			return it.dum.Seat.Vehicle, true // sits inside its car's skin
		}
		return -1, false
	}
	oa, fa := owner(a)
	ob, fb := owner(b)
	return oa == ob && oa >= 0 && (fa || fb)
}

func (w *World) runIsland(items []*item, joints []*joint, n int, dt float64) {
	g := w.Gravity
	e := w.Env
	var grabbed *item
	if w.grab != nil {
		for _, it := range items {
			if w.grab.matches(it) {
				grabbed = it
			}
		}
	}
	for s := 0; s < n; s++ {
		for _, it := range items {
			if it.veh != nil {
				it.veh.BeginSubstep(g)
			} else {
				it.body.ClearForces(g)
			}
		}
		for _, it := range items {
			if it.dum == nil || it.dum.Seat == nil {
				continue
			}
			for _, h := range items {
				if h.veh != nil && h.veh.ID == it.dum.Seat.Vehicle {
					seatForces(it.dum.Seat, it.body, h.body, -g.Z)
				}
			}
		}
		for _, j := range joints {
			j.apply(dt)
		}
		if grabbed != nil {
			if grabbed.veh != nil && w.grab.Kind != GrabVehicle && w.grab.Kind != GrabPart && w.grab.Kind != GrabWheel {
				grabbed = nil
			} else {
				w.applyGrab(w.grab, grabbed, dt)
			}
		}
		if len(items) > 1 {
			for _, it := range items {
				it.body.UpdateAABB()
			}
			for i := 0; i < len(items); i++ {
				for j := i + 1; j < len(items); j++ {
					a, b := items[i], items[j]
					switch {
					case ghosted(a, b):
					case a.veh != nil && b.veh != nil, a.dum != nil || b.dum != nil:
						softbody.CollideBodies(a.body, b.body)
					case a.isBox() || b.isBox(): // a light load: shallow contacts (see CollideShallow)
						softbody.CollideShallow(a.body, b.body, boxContactDepth)
					default: // debris involved
						softbody.CollideSurfaces(a.body, b.body)
					}
				}
			}
		}
		for _, it := range items {
			if it.veh != nil {
				it.veh.Substep(dt, e, g)
				continue
			}
			b := it.body
			b.AccumulateBeams()
			if e.Water != nil {
				b.UpdateAABB()
				buoy := 0.6
				if it.dum != nil {
					buoy = 1.05
				}
				b.ApplyFluid(e.WaterLevel, e.WaterMax, buoy, 1.5, g)
			}
			b.Integrate(dt)
			b.CollideStatic(e)
			if it.isBox() { // the bed's walls hold the load in (vehicle.ContainCargo)
				for _, h := range items {
					if h.veh != nil && h.veh.ID == it.deb.Owner {
						h.veh.ContainCargo(b, dt)
					}
				}
			}
		}
	}
}

// islands groups items that may touch during the next span seconds
// (union-find over expanded bounding boxes). Sleeping debris and dummies
// are skipped unless something awake comes near them (which wakes them).
func (w *World) islands(span float64) [][]*item {
	var all []*item
	for _, v := range w.vehicles {
		all = append(all, &item{veh: v, body: v.Body, vs: w.sleepOf(v)})
	}
	for _, d := range w.debris {
		all = append(all, &item{deb: d, body: d.Body})
	}
	for _, d := range w.dummies {
		all = append(all, &item{dum: d, body: d.Body})
	}
	n := len(all)
	mins := make([]Vec3, n)
	maxs := make([]Vec3, n)
	moving := make([]bool, n)
	creeping := make([]bool, n) // slower, but not at rest
	for i, it := range all {
		if w.grab != nil && w.grab.matches(it) {
			it.wake()
		}
		mn, mx := it.body.UpdateAABB()
		m := 0.5
		if !it.asleep() {
			sp := it.body.AverageVelocity().Len()
			m += sp * span
			moving[i] = sp > 0.3
			creeping[i] = sp > 0.04
		}
		mins[i], maxs[i] = mn.Sub(V(m, m, m)), mx.Add(V(m, m, m))
	}
	overlap := func(i, j int) bool {
		return mins[i].X <= maxs[j].X && mins[j].X <= maxs[i].X &&
			mins[i].Y <= maxs[j].Y && mins[j].Y <= maxs[i].Y &&
			mins[i].Z <= maxs[j].Z && mins[j].Z <= maxs[i].Z
	}
	// A coupled truck and trailer sleep and wake together.
	index := map[int32]int{}
	for i, it := range all {
		if it.veh != nil {
			index[it.veh.ID] = i
		}
	}
	var pairs [][2]int
	for _, c := range w.couplings {
		i, ok1 := index[c.truck]
		j, ok2 := index[c.trailer]
		if ok1 && ok2 {
			pairs = append(pairs, [2]int{i, j})
			if !all[i].asleep() || !all[j].asleep() {
				all[i].wake()
				all[j].wake()
			}
		}
	}
	// Wake sleepers touched by anything awake: something moving into them,
	// or an awake body resting on them (sleepers are not simulated, so a
	// slow one would sink through). Bodies at rest together fall asleep
	// together again. Repeat so a wake spreads through stacks.
	for pass := 0; pass < 3; pass++ {
		woke := false
		for i := range all {
			if !all[i].asleep() {
				continue
			}
			for j := range all {
				if i == j || all[j].asleep() || !overlap(i, j) {
					continue
				}
				// A body at rest that touches a sleeper must not wake it (the
				// two would wake each other forever); one still settling does.
				if moving[j] || creeping[j] && touching(all[i].body, all[j].body) || all[j].veh != nil && all[j].veh.TipperMoving() {
					all[i].wake()
					woke = true
					break
				}
			}
		}
		if !woke {
			break
		}
	}
	parent := make([]int, n)
	for i := range parent {
		parent[i] = i
	}
	var find func(int) int
	find = func(i int) int {
		for parent[i] != i {
			parent[i] = parent[parent[i]]
			i = parent[i]
		}
		return i
	}
	for i := 0; i < n; i++ {
		if all[i].asleep() {
			continue
		}
		for j := i + 1; j < n; j++ {
			if !all[j].asleep() && overlap(i, j) {
				parent[find(i)] = find(j)
			}
		}
	}
	for _, p := range pairs {
		if !all[p[0]].asleep() {
			parent[find(p[0])] = find(p[1])
		}
	}
	groups := map[int][]*item{}
	var roots []int
	for i, it := range all {
		if it.asleep() {
			continue
		}
		r := find(i)
		if _, ok := groups[r]; !ok {
			roots = append(roots, r)
		}
		groups[r] = append(groups[r], it)
	}
	sort.Ints(roots)
	out := make([][]*item, 0, len(roots))
	for _, r := range roots {
		out = append(out, groups[r])
	}
	return out
}

// touching reports whether two bodies' bounding boxes overlap without
// the motion margin (they are in, or right at, contact).
func touching(a, b *softbody.Body) bool {
	amn, amx := a.AABB()
	bmn, bmx := b.AABB()
	const m = 0.05
	return amn.X-m <= bmx.X && bmn.X-m <= amx.X && amn.Y-m <= bmx.Y && bmn.Y-m <= amx.Y && amn.Z-m <= bmx.Z && bmn.Z-m <= amx.Z
}

// Describe returns a short human-readable summary (for logs).
func (w *World) Describe() string {
	w.mu.Lock()
	defer w.mu.Unlock()
	return fmt.Sprintf("map %s, %d vehicles, t=%.1fs", w.Env.Name, len(w.vehicles), w.simTime)
}
