// Package tasks is the game's task board: short driving jobs on every map,
// started from the Tasks page, checked against the simulation and
// recorded when done.
//
// A map's tasks are built from the map itself, so every map has some and
// every task is possible there: drive to another of its named places,
// reach a speed its roads allow, cover a distance, refuel at one of its
// petrol stations, clear its jump, or stop hard from speed on its asphalt.
package tasks

import (
	"fmt"
	"math"
	"sort"
	"strings"

	"openroad/sim/env"
	. "openroad/sim/mathx"
	"openroad/sim/missions"
	"openroad/sim/progress"
)

// Kinds of task.
const (
	Reach    = "reach"
	Speed    = "speed"
	Distance = "distance"
	Refuel   = "refuel"
	Airtime  = "airtime"
	Brake    = "brake"
)

// Task is one job on one map.
type Task struct {
	ID     string  `json:"id"` // unique across maps: map:name
	Map    string  `json:"map"`
	Kind   string  `json:"kind"`
	Title  string  `json:"title"`
	Goal   string  `json:"goal"`            // what to do, for the list
	Target Vec3    `json:"-"`               // Reach
	Radius float64 `json:"-"`               // Reach
	Value  float64 `json:"value,omitempty"` // km/h, m, L, s or m (brake distance) by kind
	From   float64 `json:"from,omitempty"`  // Brake: speed to stop from (km/h)
	Limit  float64 `json:"limit,omitempty"` // time limit (s), 0 = none
}

// speedFor is the speed task's target on a map: its fast roads allow more.
var speedFor = map[string]float64{
	"proving_ground": 100, "valley": 110, "open_world": 120, "city": 90, "metro_city": 110, "highway": 150,
	"drag_strip": 160, "circuit": 150, "drift_park": 100, "industrial": 90, "village": 80, "mountain": 80,
	"forest": 70, "forgotten_forest": 60, "offroad": 60, "rally_stages": 80, "badlands": 60,
}

// asphaltMaps have long paved straights for the brake test.
var asphaltMaps = map[string]bool{"proving_ground": true, "valley": true, "open_world": true, "highway": true,
	"drag_strip": true, "circuit": true, "drift_park": true, "metro_city": true}

// ForMap builds a map's tasks.
func ForMap(e *env.Environment, mapName string) []Task {
	var out []Task
	add := func(t Task) {
		t.ID, t.Map = mapName+":"+t.ID, mapName
		out = append(out, t)
	}
	// Reach: the two named places furthest from where the map starts you.
	start := e.SafeSpawn(e.SpawnByName(""))
	type far struct {
		s env.Spawn
		d float64
	}
	var fs []far
	for _, s := range e.Spawns {
		if d := math.Hypot(s.Pos.X-start.Pos.X, s.Pos.Y-start.Pos.Y); d > 120 {
			fs = append(fs, far{s, d})
		}
	}
	sort.Slice(fs, func(i, j int) bool { return fs[i].d > fs[j].d })
	for i, f := range fs {
		if i == 2 {
			break
		}
		sp := e.SafeSpawn(f.s)
		add(Task{ID: "reach_" + f.s.Name, Kind: Reach, Title: "Drive to " + pretty(f.s.Name),
			Goal:   fmt.Sprintf("Get to %s, %.0f m away as the crow flies, within the time.", pretty(f.s.Name), f.d),
			Target: sp.Pos, Radius: 14, Limit: math.Round(f.d/6/10)*10 + 90})
	}
	if v, ok := speedFor[mapName]; ok {
		add(Task{ID: "speed", Kind: Speed, Title: fmt.Sprintf("Speed run: %.0f km/h", v), Value: v,
			Goal: fmt.Sprintf("Reach %.0f km/h anywhere on this map.", v)})
	}
	add(Task{ID: "distance", Kind: Distance, Title: "Cover 2 km", Value: 2000,
		Goal: "Drive 2 km on this map, any way you like (no recoveries)."})
	if _, _, ok := e.NearestFuel(start.Pos); ok {
		add(Task{ID: "refuel", Kind: Refuel, Title: "Fill up", Value: 5,
			Goal: "Drive to a petrol station and pump 5 litres (stop at a pump, hold the refuel key)."})
	}
	if hasSpawn(e, "jump_lane") {
		add(Task{ID: "airtime", Kind: Airtime, Title: "Air time", Value: 1,
			Goal: "Clear the table-top jump: one second with all wheels in the air."})
	}
	if asphaltMaps[mapName] {
		add(Task{ID: "brake", Kind: Brake, Title: "Emergency stop", From: 80, Value: 40,
			Goal: "From 80 km/h or more, brake to a standstill within 40 m."})
	}
	return out
}

func hasSpawn(e *env.Environment, name string) bool {
	for _, s := range e.Spawns {
		if s.Name == name {
			return true
		}
	}
	return false
}

func pretty(s string) string {
	s = strings.ReplaceAll(s, "_", " ")
	if s == "" {
		return s
	}
	return strings.ToUpper(s[:1]) + s[1:]
}

// Player is the frame snapshot a task needs.
type Player struct {
	Vehicle    int32
	Pos, Vel   Vec3
	Fwd        Vec3
	Speed      float64 // m/s
	Wheels     int
	Contact    int
	Brake      float64 // brake pedal 0..1
	FuelPumped float64 // L at a pump this frame
	Resets     int
}

// Ctx is one update.
type Ctx struct {
	Map    string
	Player *Player // nil on foot or without a vehicle
	Dt     float64
}

// Info is a task as the Tasks page lists it.
type Info struct {
	Task
	Completed bool    `json:"completed"`
	Attempts  int     `json:"attempts"`
	Best      float64 `json:"best,omitempty"` // best time (s)
	Active    bool    `json:"active,omitempty"`
}

// Manager runs the task board.
type Manager struct {
	prog   *progress.Store
	board  map[string][]Task // by map
	run    *run
	events []missions.Event
	done   int // newly completed (first time) since the last TakeCompleted
}

// New creates a manager.
func New(prog *progress.Store) *Manager {
	for _, id := range obsolete { // the drift task is gone: so are its records
		prog.RemoveMission(id)
	}
	_ = prog.Save()
	return &Manager{prog: prog, board: map[string][]Task{}}
}

// obsolete are the saved records of tasks that no longer exist.
var obsolete = []string{"task:drift_park:drift", "task:circuit:drift"}

// Board returns (and caches) a map's tasks.
func (m *Manager) Board(e *env.Environment, mapName string) []Task {
	if b, ok := m.board[mapName]; ok {
		return b
	}
	b := ForMap(e, mapName)
	m.board[mapName] = b
	return b
}

// List returns a map's tasks with their records.
func (m *Manager) List(e *env.Environment, mapName string) []Info {
	var out []Info
	for _, t := range m.Board(e, mapName) {
		rec := m.prog.Mission("task:" + t.ID)
		out = append(out, Info{Task: t, Completed: rec.Completed, Attempts: rec.Attempts, Best: rec.Best,
			Active: m.run != nil && m.run.task.ID == t.ID})
	}
	return out
}

// Active returns the running task id, or "".
func (m *Manager) Active() string {
	if m.run == nil {
		return ""
	}
	return m.run.task.ID
}

// Start begins a task on the current map with the player in vehicle.
func (m *Manager) Start(e *env.Environment, mapName, id string, p *Player) error {
	if p == nil {
		return fmt.Errorf("get in a vehicle first")
	}
	for _, t := range m.Board(e, mapName) {
		if t.ID == id {
			m.Abort("You started another task.")
			m.run = &run{task: t, vehicle: p.Vehicle, resets: p.Resets, last: p.Pos}
			m.prog.UpdateMission("task:"+id, func(r *progress.Mission) { r.Attempts++; r.Discovered = true })
			_ = m.prog.Save()
			m.emit(missions.Event{Kind: "started", Mission: id, Title: t.Title, Text: t.Goal})
			return nil
		}
	}
	return fmt.Errorf("no such task on this map")
}

// Abort ends the running task without completing it.
func (m *Manager) Abort(reason string) {
	if r := m.run; r != nil {
		m.run = nil
		m.emit(missions.Event{Kind: "failed", Mission: r.task.ID, Title: r.task.Title + " failed", Text: reason})
	}
}

// TakeCompleted returns how many tasks were completed for the first time
// since the last call.
func (m *Manager) TakeCompleted() int {
	n := m.done
	m.done = 0
	return n
}

// Update advances the running task by a frame.
func (m *Manager) Update(c Ctx) (missions.View, []missions.Event) {
	var v missions.View
	if r := m.run; r != nil {
		p := c.Player
		switch {
		case c.Map != r.task.Map:
			m.Abort("You left the map.")
		case p != nil && p.Vehicle != r.vehicle:
			m.Abort("You changed vehicles.")
		case p != nil && p.Resets != r.resets:
			m.Abort("The vehicle was recovered.")
		default:
			r.t += c.Dt
			v = missions.View{Active: r.task.ID, Title: r.task.Title, Elapsed: r.t, Limit: r.task.Limit}
			if fail, done := r.step(p, c.Dt, &v); fail != "" {
				m.Abort(fail)
				v = missions.View{}
			} else if done {
				m.complete(r)
				v = missions.View{}
			}
		}
	}
	ev := m.events
	m.events = nil
	return v, ev
}

func (m *Manager) emit(e missions.Event) { m.events = append(m.events, e) }

func (m *Manager) complete(r *run) {
	m.run = nil
	key := "task:" + r.task.ID
	rec := m.prog.Mission(key)
	if !rec.Completed {
		m.done++
	}
	m.prog.UpdateMission(key, func(rec *progress.Mission) {
		rec.Completed = true
		if rec.Best == 0 || r.t < rec.Best {
			rec.Best = r.t
		}
	})
	_ = m.prog.Save()
	m.emit(missions.Event{Kind: "completed", Mission: r.task.ID, Title: r.task.Title + " complete", Text: fmt.Sprintf("Done in %.1f s", r.t)})
}

// run is a task in progress.
type run struct {
	task    Task
	vehicle int32
	resets  int
	t       float64
	last    Vec3
	dist    float64 // m driven (Distance)
	pumped  float64 // L (Refuel)
	air     float64 // s airborne now (Airtime)
	best    float64 // best airtime so far
	brakeAt Vec3    // where the stop began (Brake)
	braking bool
	top     float64
	note    string // a hint shown for a few seconds
	noteT   float64
}

// say shows a hint for a few seconds.
func (r *run) say(s string) { r.note, r.noteT = s, 3 }

// step checks the task's condition: a failure reason, or done.
func (r *run) step(p *Player, dt float64, v *missions.View) (string, bool) {
	t := r.task
	if t.Limit > 0 && r.t > t.Limit {
		return "Out of time.", false
	}
	if p == nil { // on foot: the task waits
		v.Objective = "Get back in your vehicle"
		return "", false
	}
	kmh := p.Speed * 3.6
	if r.noteT -= dt; r.noteT > 0 {
		v.Warning = r.note
	}
	switch t.Kind {
	case Reach:
		tg := t.Target
		v.Target = &tg
		v.Markers = []missions.Marker{{Kind: "finish", Pos: tg, Radius: t.Radius, Alpha: 1, Next: true}}
		v.Objective = t.Title
		if math.Hypot(p.Pos.X-tg.X, p.Pos.Y-tg.Y) < t.Radius {
			return "", true
		}
	case Speed:
		r.top = math.Max(r.top, kmh)
		v.Objective = fmt.Sprintf("Reach %.0f km/h", t.Value)
		v.Status = fmt.Sprintf("Now %.0f km/h · best %.0f km/h", kmh, r.top)
		if kmh >= t.Value {
			return "", true
		}
	case Distance:
		if d := math.Hypot(p.Pos.X-r.last.X, p.Pos.Y-r.last.Y); d < 15 {
			r.dist += d
		}
		v.Objective = "Cover 2 km"
		v.Status = fmt.Sprintf("%.2f / %.2f km", r.dist/1000, t.Value/1000)
		if r.dist >= t.Value {
			return "", true
		}
	case Refuel:
		r.pumped += p.FuelPumped
		v.Objective = "Pump 5 L at a petrol station"
		v.Status = fmt.Sprintf("%.1f / %.0f L", r.pumped, t.Value)
		if r.pumped >= t.Value {
			return "", true
		}
	case Airtime:
		if p.Wheels > 0 && p.Contact == 0 && p.Speed > 3 {
			r.air += dt
		} else {
			r.air = 0
		}
		r.best = math.Max(r.best, r.air)
		v.Objective = "One second with all wheels in the air"
		v.Status = fmt.Sprintf("Best %.2f s", r.best)
		if r.best >= t.Value {
			return "", true
		}
	case Brake:
		v.Objective = fmt.Sprintf("Get above %.0f km/h, then stop within %.0f m", t.From, t.Value)
		switch {
		case !r.braking && kmh >= t.From && p.Brake > 0.5:
			r.braking, r.brakeAt = true, p.Pos
		case r.braking && p.Brake < 0.2 && p.Speed > 0.5:
			r.braking = false // let go before stopping: try again
			r.say("Keep braking all the way to a stop")
		case r.braking:
			d := math.Hypot(p.Pos.X-r.brakeAt.X, p.Pos.Y-r.brakeAt.Y)
			v.Status = fmt.Sprintf("Stopping: %.1f m", d)
			if p.Speed < 0.3 {
				if d <= t.Value {
					return "", true
				}
				r.braking = false
				r.say(fmt.Sprintf("%.1f m: too long, try again", d))
			}
		default:
			v.Status = fmt.Sprintf("Now %.0f km/h", kmh)
		}
	}
	r.last = p.Pos
	return "", false
}
