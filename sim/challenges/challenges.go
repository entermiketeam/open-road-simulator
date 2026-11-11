// Package challenges holds the stand-alone challenges: timed runs and a
// race, each in a set vehicle on a set map, open from the start and
// replayable for a better medal.
//
//   - Circuit Time Attack: one lap of the circuit through its arches.
//   - Quarter Mile: 402 m from a standing start down the drag strip.
//   - Mountain Pass Race: up the serpentine against a ghost rival.
//
// Routes are built from the maps' own roads, so every arch stands on the
// road; an arch counts only when driven through forwards and in turn
// (campaign.Gate). Records persist in the progress store.
package challenges

import (
	"fmt"
	"math"
	"time"

	"openroad/sim/campaign"
	"openroad/sim/env"
	. "openroad/sim/mathx"
	"openroad/sim/missions"
	"openroad/sim/progress"
	"openroad/sim/vehicle"
	"openroad/sim/world"
)

// Challenge ids.
const (
	Circuit  = "challenge_circuit"
	Quarter  = "challenge_quarter"
	Mountain = "challenge_mountain"
)

// Spec describes a challenge. Medal times are in seconds (gold, silver,
// bronze); a race is won by beating the rival, the medal then depends on
// the margin.
type Spec struct {
	ID      string     `json:"id"`
	Title   string     `json:"title"`
	Tagline string     `json:"tagline"`
	Goal    string     `json:"goal"`
	Map     string     `json:"map"`
	Vehicle string     `json:"vehicle"`
	Medals  [3]float64 `json:"medals"`
	Race    bool       `json:"race,omitempty"`
	Hour    float64    `json:"-"`
}

// Specs are the challenges, in menu order.
var Specs = []Spec{
	{ID: Circuit, Title: "Circuit Time Attack", Tagline: "One lap. Every arch. Against the clock.",
		Goal: "From the grid, one lap of the circuit in the Vanta GT through all of its arches, in order.",
		Map:  "circuit", Vehicle: "sports", Medals: [3]float64{130, 150, 180}, Hour: 14},
	{ID: Quarter, Title: "Quarter Mile", Tagline: "402 metres. Standing start. Don't lift.",
		Goal: "Launch the Hauler V8 down the drag strip: through the eighth-mile arch and the finish arch.",
		Map:  "drag_strip", Vehicle: "pickup", Medals: [3]float64{16.3, 18, 21}, Hour: 20},
	{ID: Mountain, Title: "Mountain Pass Race", Tagline: "Up the pass. Someone got there first last time.",
		Goal: "Race a ghost rival up the serpentine in the Kestrel KX Classic, through every arch, and beat it to the top arch.",
		Map:  "mountain", Vehicle: "kx_classic", Race: true, Hour: 9},
}

// Index returns a challenge's position in Specs, or -1.
func Index(id string) int {
	for i, s := range Specs {
		if s.ID == id {
			return i
		}
	}
	return -1
}

// Route is a challenge's course on its map: where the car starts, the
// centre line it follows (for the rival) and its arches.
type Route struct {
	Start Vec3
	Yaw   float64
	Line  []Vec3 // the course's centre line, start to finish
	Gates []campaign.Gate
}

// RouteFor builds a challenge's course on its map.
func RouteFor(e *env.Environment, id string) Route {
	switch id {
	case Circuit:
		r := e.Roads[0] // the track: a closed loop
		grid := e.SpawnByName("grid")
		line := loopFrom(r.Pts, grid.Pos)
		return route(e, line, 380, r.Width, true)
	case Quarter:
		s := e.SpawnByName("start_line")
		f := V(math.Cos(s.Yaw), math.Sin(s.Yaw), 0)
		var line []Vec3
		for d := 0.0; d <= 402.4; d += 4 {
			p := s.Pos.Add(f.Scale(d))
			line = append(line, V(p.X, p.Y, e.Ground(p.Add(V(0, 0, 3))).Point.Z))
		}
		rt := route(e, line, 201.2, 9, false)
		return rt
	case Mountain:
		r := e.Roads[0] // the pass road, valley to summit
		a := nearestIndex(r.Pts, e.SpawnByName("valley_start").Pos)
		b := nearestIndex(r.Pts, e.SpawnByName("halfway").Pos)
		return route(e, r.Pts[a:b+1], 300, r.Width, false)
	}
	return Route{}
}

func nearestIndex(pts []Vec3, p Vec3) int {
	bi, bd := 0, math.Inf(1)
	for i, q := range pts {
		if d := math.Hypot(q.X-p.X, q.Y-p.Y); d < bd {
			bi, bd = i, d
		}
	}
	return bi
}

// loopFrom reorders a closed loop to start (and end) at the point nearest p.
func loopFrom(pts []Vec3, p Vec3) []Vec3 {
	n := len(pts) - 1 // the last point repeats the first
	k := nearestIndex(pts[:n], p)
	out := append(append([]Vec3{}, pts[k:n]...), pts[:k+1]...)
	return out
}

// route places arches every `every` metres along a line and the finish at
// its end (a loop's finish is back at its start). The car starts a few
// metres into the line.
func route(e *env.Environment, line []Vec3, every, width float64, loop bool) Route {
	at := 0.0
	var gates []campaign.Gate
	gate := func(i int) {
		a, b := line[max(i-1, 0)], line[min(i+1, len(line)-1)]
		d := V(b.X-a.X, b.Y-a.Y, 0).Norm()
		p := line[i]
		p.Z = e.Ground(p.Add(V(0, 0, 3))).Point.Z
		gates = append(gates, campaign.Gate{Pos: p, Dir: d, HalfWidth: width/2 + 3})
	}
	next := every
	for i := 1; i < len(line); i++ {
		at += math.Hypot(line[i].X-line[i-1].X, line[i].Y-line[i-1].Y)
		if at >= next && at < pathLen(line)-every*0.4 {
			gate(i)
			next += every
		}
	}
	gate(len(line) - 1)
	d := V(line[1].X-line[0].X, line[1].Y-line[0].Y, 0).Norm()
	start := line[0]
	if loop { // start behind the line, so the lap ends by crossing it
		start = line[0].Add(d.Scale(6))
	}
	start = e.SafeSpawn(env.Spawn{Pos: start, Yaw: math.Atan2(d.Y, d.X)}).Pos
	return Route{Start: start, Yaw: math.Atan2(d.Y, d.X), Line: line, Gates: gates}
}

func pathLen(line []Vec3) float64 {
	l := 0.0
	for i := 1; i < len(line); i++ {
		l += math.Hypot(line[i].X-line[i-1].X, line[i].Y-line[i-1].Y)
	}
	return l
}

// Info is a challenge as the Challenges page lists it.
type Info struct {
	Spec
	Index    int     `json:"index"`
	Best     float64 `json:"best,omitempty"` // best time (s)
	Medal    int     `json:"medal"`          // best medal: 3 gold, 2 silver, 1 bronze, 0 none
	Attempts int     `json:"attempts"`
	Done     bool    `json:"done"`
}

// Result is a finished challenge, for the result screen (the campaign's
// result screen format).
type Result struct {
	Mission string          `json:"mission"`
	Title   string          `json:"title"`
	Index   int             `json:"index"`
	Stars   int             `json:"stars"` // the medal
	Stats   []campaign.Stat `json:"stats"`
	Next    int             `json:"next"` // always -1: challenges stand alone
	Stamp   int64           `json:"stamp"`
	Kind    string          `json:"kind"` // "challenge"
}

// Ctx is one update.
type Ctx struct {
	World  *world.World
	Map    string
	Player int32
	OnFoot bool
	Dt     float64
}

// Manager runs the challenges.
type Manager struct {
	prog   *progress.Store
	run    *run
	events []missions.Event
	last   *Result
}

// New creates a manager.
func New(prog *progress.Store) *Manager { return &Manager{prog: prog} }

// Active returns the running challenge's index, or -1.
func (m *Manager) Active() int {
	if m.run == nil {
		return -1
	}
	return m.run.idx
}

// Vehicle is the running challenge's vehicle (0 if none).
func (m *Manager) Vehicle() int32 {
	if m.run == nil {
		return 0
	}
	return m.run.vehicle
}

// LastResult is the latest finished challenge (nil if none this session).
func (m *Manager) LastResult() *Result { return m.last }

// Catalog lists the challenges with their records.
func (m *Manager) Catalog() []Info {
	var out []Info
	for i, s := range Specs {
		rec := m.prog.Mission(s.ID)
		out = append(out, Info{Spec: s, Index: i, Best: rec.Best, Medal: int(m.prog.Stat(s.ID + "_medal")),
			Attempts: rec.Attempts, Done: rec.Completed})
	}
	return out
}

// StartPose is where challenge i starts on its map.
func StartPose(e *env.Environment, i int) (Vec3, float64) {
	r := RouteFor(e, Specs[i].ID)
	return r.Start, r.Yaw
}

// Begin starts challenge i with the player in vehicle id at its start.
func (m *Manager) Begin(i int, w *world.World, id int32) {
	s := Specs[i]
	r := &run{idx: i, spec: s, vehicle: id, route: RouteFor(w.Env, s.ID)}
	w.SetHour(s.Hour)
	w.With(id, func(v *vehicle.Vehicle) {
		r.resets, r.last = v.Resets, v.Frame.C
		v.Fuel = v.Def.Tank()
		v.Input = vehicle.Input{}
		v.KeyOff = false
	})
	if s.Race {
		r.rival = newRival(r.route.Line, rivalGrip)
	}
	m.run = r
	m.prog.UpdateMission(s.ID, func(rec *progress.Mission) { rec.Attempts++; rec.Discovered = true })
	_ = m.prog.Save()
	m.emit(missions.Event{Kind: "started", Mission: s.ID, Title: s.Title, Text: s.Goal})
}

// Abort ends the running challenge.
func (m *Manager) Abort(reason string) {
	if r := m.run; r != nil {
		m.run = nil
		m.emit(missions.Event{Kind: "failed", Mission: r.spec.ID, Title: r.spec.Title + " failed", Text: reason})
	}
}

func (m *Manager) emit(e missions.Event) { m.events = append(m.events, e) }

// Update advances the running challenge by a frame.
func (m *Manager) Update(c Ctx) (missions.View, []missions.Event) {
	var v missions.View
	if r := m.run; r != nil {
		switch {
		case c.Map != r.spec.Map:
			m.Abort("You left the map.")
		case !c.OnFoot && c.Player != r.vehicle:
			m.Abort("You left the challenge vehicle.")
		default:
			r.t += c.Dt
			v = missions.View{Active: r.spec.ID, Title: r.spec.Title, Elapsed: r.t}
			if fail, done := m.step(&c, r, &v); fail != "" {
				m.Abort(fail)
				v = missions.View{}
			} else if done {
				m.finish(r)
				v = missions.View{}
			}
		}
	}
	ev := m.events
	m.events = nil
	return v, ev
}

// medal rates a time: 3 gold, 2 silver, 1 bronze, 0 none.
func medal(t float64, ms [3]float64) int {
	for i, lim := range ms {
		if t <= lim {
			return 3 - i
		}
	}
	return 0
}

func (m *Manager) finish(r *run) {
	m.run = nil
	s := r.spec
	md := medal(r.t, s.Medals)
	stats := []campaign.Stat{{Label: "Time", Value: clock(r.t)}}
	if s.Race {
		md = 1 // beat the rival: bronze; by a clear margin: more
		margin := r.rival.finish - r.t
		switch {
		case margin > 10:
			md = 3
		case margin > 4:
			md = 2
		}
		stats = append(stats, campaign.Stat{Label: "Rival", Value: fmt.Sprintf("%s (you won by %.1f s)", clock(r.rival.finish), margin)})
	} else {
		stats = append(stats, campaign.Stat{Label: "Gold / silver / bronze", Value: fmt.Sprintf("%s / %s / %s", clock(s.Medals[0]), clock(s.Medals[1]), clock(s.Medals[2]))})
	}
	for i, sp := range r.splits {
		stats = append(stats, campaign.Stat{Label: fmt.Sprintf("Arch %d", i+1), Value: clock(sp)})
	}
	rec := m.prog.Mission(s.ID)
	m.prog.UpdateMission(s.ID, func(rec *progress.Mission) {
		rec.Completed = true
		if rec.Best == 0 || r.t < rec.Best {
			rec.Best = r.t
		}
	})
	if float64(md) > m.prog.Stat(s.ID+"_medal") {
		m.prog.SetStat(s.ID+"_medal", float64(md))
	}
	_ = m.prog.Save()
	if rec.Best == 0 || r.t < rec.Best {
		stats = append(stats, campaign.Stat{Label: "Personal best", Value: "new!"})
	}
	m.last = &Result{Mission: s.ID, Title: s.Title, Index: r.idx, Stars: md, Stats: stats, Next: -1, Stamp: time.Now().UnixMilli(), Kind: "challenge"}
	m.emit(missions.Event{Kind: "completed", Mission: s.ID, Title: s.Title + " complete", Text: clock(r.t) + " · " + medalName(md)})
}

func medalName(m int) string {
	return [...]string{"no medal", "bronze", "silver", "gold"}[m]
}

func clock(s float64) string {
	if s <= 0 {
		return "-"
	}
	return fmt.Sprintf("%d:%05.2f", int(s)/60, math.Mod(s, 60))
}
