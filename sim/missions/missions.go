// Package missions runs the open world's secret missions. Nothing about
// them is shown until the player stumbles onto one: a contact who only
// appears at night, a course only a well-driven Sparrow can find, a pale
// gate that shows itself only at speed on a dark highway.
//
// The manager is fed a snapshot of the player each frame (Update) and
// returns what the HUD should show plus events (discoveries, checkpoints,
// rewards). Progress and rewards persist through a progress.Store;
// achievements through an Achiever.
package missions

import (
	"encoding/json"
	"fmt"
	"math"

	"openroad/sim/env"
	. "openroad/sim/mathx"
	"openroad/sim/progress"
)

// Map is the map the secret missions live on.
const Map = "open_world"

// Mission ids.
const (
	NightCourier     = "night_courier"
	SparrowChallenge = "sparrow_challenge"
	GhostRide        = "ghost_ride"
)

// Reward ids (progress unlocks).
const (
	RewardPaintMidnight   = "paint_midnight"
	RewardSparrowTuned    = "sparrow_tuned"
	RewardSpectralExhaust = "exhaust_spectral"
)

// Achievement ids granted by missions.
const (
	AchBirdOfPrey        = "bird_of_prey"
	AchInvisibleDriver   = "invisible_driver"
	AchNightOwl          = "night_owl"
	AchSparrowEnthusiast = "sparrow_enthusiast"
	AchSecretHunter      = "secret_hunter"
)

// Tuning.
const (
	SparrowDef = "sparrow"
	// SparrowUnlockKm is how far the Sparrow must be driven before its
	// challenge can be found; SparrowEnthusiastKm earns the achievement.
	SparrowUnlockKm     = 10.0
	SparrowEnthusiastKm = 50.0
)

// Player is the snapshot of the player's vehicle the manager needs.
type Player struct {
	VehicleID int32
	Def       string
	Pos, Vel  Vec3
	Fwd       Vec3    // unit forward direction
	Damage    float64 // overall damage 0..1
	Resets    int     // times the vehicle was repaired/recovered
}

// Speed is the player's speed (m/s).
func (p *Player) Speed() float64 { return p.Vel.Len() }

// Ctx is one update's view of the world.
type Ctx struct {
	Env    *env.Environment
	Map    string
	Night  bool
	Dt     float64 // simulated seconds since the last update
	Player *Player // nil when there is no player vehicle
}

// Marker is something the client draws in the world.
type Marker struct {
	Kind   string  `json:"kind"` // contact | drop | gate | finish | feather | ghost_gate
	Pos    Vec3    `json:"pos"`
	Radius float64 `json:"radius"`
	Alpha  float64 `json:"alpha"`          // visibility 0..1
	Next   bool    `json:"next,omitempty"` // the current objective
	Yaw    float64 `json:"yaw,omitempty"`  // arches: the way through (rad)
}

// Ghost is the pace car of the Ghost Ride.
type Ghost struct {
	Pos Vec3    `json:"pos"`
	Yaw float64 `json:"yaw"`
}

// View is what the HUD shows.
type View struct {
	Active    string   `json:"active,omitempty"` // running mission id
	Title     string   `json:"title,omitempty"`
	Objective string   `json:"objective,omitempty"`
	Warning   string   `json:"warning,omitempty"`
	Status    string   `json:"status,omitempty"` // e.g. package condition
	Elapsed   float64  `json:"elapsed,omitempty"`
	Limit     float64  `json:"limit,omitempty"` // time limit (s), 0 = none
	Target    *Vec3    `json:"target,omitempty"`
	Markers   []Marker `json:"markers,omitempty"`
	Ghost     *Ghost   `json:"ghost,omitempty"`
}

// Event is something that just happened.
type Event struct {
	Kind    string `json:"kind"` // discovered | hint | started | checkpoint | failed | completed | reward | achievement
	Mission string `json:"mission,omitempty"`
	Title   string `json:"title,omitempty"`
	Text    string `json:"text,omitempty"`
	ID      string `json:"id,omitempty"` // reward or achievement id
}

// Achiever unlocks achievements (achievements.Store).
type Achiever interface {
	Unlock(id string) (bool, error)
}

// Info describes a mission for the menu. Undiscovered missions show only
// their riddle.
type Info struct {
	ID         string  `json:"id"`
	Title      string  `json:"title"`
	Riddle     string  `json:"riddle"`
	Discovered bool    `json:"discovered"`
	Completed  bool    `json:"completed"`
	Best       float64 `json:"best,omitempty"`
}

// mission is one secret mission.
type mission interface {
	id() string
	title() string
	riddle() string
	// idle returns the markers shown while the mission is not running,
	// whether the player has just noticed it, and whether it starts now.
	idle(m *Manager, c *Ctx) (markers []Marker, noticed, start bool)
	// begin initialises a run; the returned text is the briefing.
	begin(m *Manager, c *Ctx, r *run) string
	// step advances a run: it returns a failure reason, or done.
	step(m *Manager, c *Ctx, r *run, v *View) (fail string, done bool)
	// complete grants the mission's rewards.
	complete(m *Manager, c *Ctx, r *run)
}

// run is a mission in progress.
type run struct {
	ms         mission
	t          float64
	stage      int
	vehicle    int32
	def        string
	baseDamage float64
	offMain    float64 // continuous seconds on a main road
	limit      float64
	length     float64 // Ghost Ride track length
}

// Manager runs the secret missions.
type Manager struct {
	prog     *progress.Store
	ach      Achiever
	missions []mission
	active   *run
	events   []Event

	lastID     int32
	lastPos    Vec3
	lastResets int
	saveT      float64
	hinted     bool
	noticedT   map[string]float64
}

// New creates a manager.
func New(prog *progress.Store, ach Achiever) *Manager {
	return &Manager{prog: prog, ach: ach, noticedT: map[string]float64{},
		missions: []mission{&courier{}, &sparrowCourse{}, &ghostRide{}}}
}

// Active returns the running mission id, or "".
func (m *Manager) Active() string {
	if m.active == nil {
		return ""
	}
	return m.active.ms.id()
}

// Abort fails the running mission (e.g. the player changed map).
func (m *Manager) Abort(reason string) {
	if m.active != nil {
		m.fail(m.active, reason)
	}
}

// Catalog lists the secret missions for the menu.
func (m *Manager) Catalog() []Info {
	var out []Info
	for _, ms := range m.missions {
		rec := m.prog.Mission(ms.id())
		in := Info{ID: ms.id(), Riddle: ms.riddle(), Discovered: rec.Discovered, Completed: rec.Completed, Best: rec.Best}
		if rec.Discovered {
			in.Title = ms.title()
		} else {
			in.ID, in.Title = "", "???"
		}
		out = append(out, in)
	}
	return out
}

// Update advances the missions by one frame.
func (m *Manager) Update(c Ctx) (View, []Event) {
	var v View
	p := c.Player
	// Long-term stats: distance driven in the Sparrow.
	if p != nil && p.VehicleID == m.lastID {
		if d := p.Pos.Sub(m.lastPos); d.Len() < 15 && p.Def == SparrowDef {
			m.addSparrowKm(d.Len() / 1000)
		}
	}
	interrupted := ""
	if r := m.active; r != nil {
		switch {
		case c.Map != Map:
			interrupted = "You left the area."
		case p == nil || p.VehicleID != r.vehicle || p.Def != r.def:
			interrupted = "You changed vehicles."
		case p.VehicleID == m.lastID && p.Pos.Dist(m.lastPos) > 15:
			interrupted = "The run was interrupted (vehicle moved)."
		case p.VehicleID == m.lastID && p.Resets != m.lastResets:
			interrupted = "The run was interrupted (vehicle recovered)."
		}
	}
	if p != nil {
		m.lastID, m.lastPos, m.lastResets = p.VehicleID, p.Pos, p.Resets
	} else {
		m.lastID = 0
	}
	if r := m.active; r != nil {
		if interrupted != "" {
			m.fail(r, interrupted)
		} else {
			r.t += c.Dt
			v.Active, v.Title, v.Elapsed, v.Limit = r.ms.id(), r.ms.title(), r.t, r.limit
			if fail, done := r.ms.step(m, &c, r, &v); fail != "" {
				m.fail(r, fail)
				v = View{}
			} else if done {
				m.finish(&c, r)
				v = View{}
			}
		}
	}
	if m.active == nil && c.Map == Map && p != nil {
		for _, ms := range m.missions {
			markers, noticed, start := ms.idle(m, &c)
			v.Markers = append(v.Markers, markers...)
			if noticed {
				m.discover(ms)
			}
			if start && m.active == nil {
				m.discover(ms)
				r := &run{ms: ms, vehicle: p.VehicleID, def: p.Def, baseDamage: p.Damage}
				brief := ms.begin(m, &c, r)
				m.active = r
				m.prog.UpdateMission(ms.id(), func(rec *progress.Mission) { rec.Attempts++ })
				m.emit(Event{Kind: "started", Mission: ms.id(), Title: ms.title(), Text: brief})
			}
		}
	}
	m.saveT += c.Dt
	if m.saveT > 10 {
		m.saveT = 0
		_ = m.prog.Save()
	}
	ev := m.events
	m.events = nil
	return v, ev
}

func (m *Manager) emit(e Event) { m.events = append(m.events, e) }

func (m *Manager) discover(ms mission) {
	if m.prog.Mission(ms.id()).Discovered {
		return
	}
	m.prog.UpdateMission(ms.id(), func(rec *progress.Mission) { rec.Discovered = true })
	m.emit(Event{Kind: "discovered", Mission: ms.id(), Title: "Secret mission discovered", Text: ms.title()})
	_ = m.prog.Save()
}

func (m *Manager) fail(r *run, reason string) {
	m.active = nil
	m.emit(Event{Kind: "failed", Mission: r.ms.id(), Title: r.ms.title() + " failed", Text: reason})
}

func (m *Manager) finish(c *Ctx, r *run) {
	m.active = nil
	ms := r.ms
	m.prog.UpdateMission(ms.id(), func(rec *progress.Mission) {
		rec.Completed = true
		if rec.Best == 0 || r.t < rec.Best {
			rec.Best = r.t
		}
	})
	m.emit(Event{Kind: "completed", Mission: ms.id(), Title: ms.title() + " complete", Text: fmtTime(r.t)})
	ms.complete(m, c, r)
	all := true
	for _, o := range m.missions {
		all = all && m.prog.Mission(o.id()).Completed
	}
	if all {
		m.achieve(AchSecretHunter)
	}
	_ = m.prog.Save()
}

func (m *Manager) reward(id, text string) {
	if m.prog.Unlock(id) {
		m.emit(Event{Kind: "reward", ID: id, Title: "Reward unlocked", Text: text})
	}
}

func (m *Manager) achieve(id string) {
	if m.ach == nil {
		return
	}
	if first, _ := m.ach.Unlock(id); first {
		m.emit(Event{Kind: "achievement", ID: id})
	}
}

func (m *Manager) addSparrowKm(km float64) {
	before := m.prog.Distance(SparrowDef)
	after := m.prog.AddDistance(SparrowDef, km)
	if before < SparrowUnlockKm && after >= SparrowUnlockKm {
		m.emit(Event{Kind: "hint", Title: "The Sparrow is restless",
			Text: "Small wheels hear things in narrow places. Somewhere downtown, the back alleys are listening."})
	}
	if after >= SparrowEnthusiastKm {
		m.achieve(AchSparrowEnthusiast)
	}
}

// --- helpers ------------------------------------------------------------------

func fmtTime(t float64) string {
	if t >= 60 {
		return fmt.Sprintf("%d:%04.1f", int(t)/60, t-float64(int(t)/60*60))
	}
	return fmt.Sprintf("%.1f s", t)
}

func horiz(a, b Vec3) float64 { return math.Hypot(a.X-b.X, a.Y-b.Y) }

func vp(v Vec3) *Vec3 { return &v }

// JSON: positions go to the client as [x, y, z] arrays.

func a3(v Vec3) [3]float64 { return [3]float64{v.X, v.Y, v.Z} }

// MarshalJSON implements json.Marshaler.
func (m Marker) MarshalJSON() ([]byte, error) {
	type alias Marker
	return json.Marshal(struct {
		alias
		Pos [3]float64 `json:"pos"`
	}{alias(m), a3(m.Pos)})
}

// MarshalJSON implements json.Marshaler.
func (g Ghost) MarshalJSON() ([]byte, error) {
	return json.Marshal(struct {
		Pos [3]float64 `json:"pos"`
		Yaw float64    `json:"yaw"`
	}{a3(g.Pos), g.Yaw})
}

// MarshalJSON implements json.Marshaler.
func (v View) MarshalJSON() ([]byte, error) {
	type alias View
	var t *[3]float64
	if v.Target != nil {
		p := a3(*v.Target)
		t = &p
	}
	return json.Marshal(struct {
		alias
		Target *[3]float64 `json:"target,omitempty"`
	}{alias(v), t})
}
