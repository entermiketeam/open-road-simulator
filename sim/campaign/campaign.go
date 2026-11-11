// Package campaign is the game's story mode: two missions played in order,
// on the sandbox's own maps and physics.
//
// Four missions, in order (the story of the Halcyon '58):
//
//  1. Cargo Delivery: a Sparrow loaded with cardboard boxes (each its own
//     soft body) across the open world without losing them.
//  2. Parts Run: the depot foreman, pleased with the delivery, hands over
//     what the Halcyon's owner has hunted for years, original parts for the
//     old saloon: six crates in the Hauler's bed to the restoration garage
//     downtown, before it closes.
//  3. Checkpoint Challenge: a route of glowing arches through the city, over
//     the river bridge and out into the country, in the Halcyon, lent for
//     the job. The arches must be driven through in order.
//  4. Homecoming: the restored Halcyon goes home to its owner in the
//     village, at night, through the arches and back over the bridge,
//     without a scratch; then it is yours.
//
// The Halcyon is locked in free roam (vehicle.Def.Locked) until the
// campaign is won. Progress, stars and stats persist in a progress.Store,
// achievements in an Achiever. The manager reuses the secret missions' HUD
// types (missions.View, Marker, Event), so the client shows objectives,
// markers and toasts the same way.
package campaign

import (
	"fmt"
	"math"
	"time"

	"openroad/sim/env"
	. "openroad/sim/mathx"
	"openroad/sim/missions"
	"openroad/sim/progress"
	"openroad/sim/vehicle"
	"openroad/sim/world"
)

// Mission ids.
const (
	Cargo      = "campaign_cargo"
	PartsRun   = "campaign_parts"
	Checkpoint = "campaign_checkpoint"
	Homecoming = "campaign_homecoming"
)

// obsolete are missions of earlier versions of the campaign: their records
// are removed from saved progress.
var obsolete = []string{"campaign_drift", "campaign_smoke", "campaign_final"}

// Achievement ids granted by the campaign (see achievements).
const (
	AchCareful    = "handle_with_care"
	AchCleanSweep = "clean_sweep"
	AchHalcyon    = "halcyon_days"
	AchPartsRun   = "parts_runner"
	AchMint       = "mint_condition"
)

// Spec describes one mission.
type Spec struct {
	ID       string   `json:"id"`
	Title    string   `json:"title"`
	Tagline  string   `json:"tagline"`
	Briefing string   `json:"briefing"`
	Map      string   `json:"map"`
	Vehicle  string   `json:"vehicle"`
	Start    Vec3     `json:"-"`
	Yaw      float64  `json:"-"`
	Hour     float64  `json:"-"` // time of day at the start
	Goals    []string `json:"goals,omitempty"`
	Reward   string   `json:"reward,omitempty"`

	Route     []Vec3  `json:"-"` // arches, in order (an arch mission)
	MaxDamage float64 `json:"-"` // the mission fails past this damage (0: no limit)
	TimeLimit float64 `json:"timeLimit,omitempty"`
}

// cargoSpec is a delivery: what is loaded and where it goes.
type cargoSpec struct {
	n, pass   int
	half, kg  float64
	drop      Vec3
	noun      string
	gold, sil float64 // 3 / 2 stars under these times with the load
}

// cargoOf returns a delivery mission's load, or nil.
func cargoOf(id string) *cargoSpec {
	switch id {
	case Cargo:
		return &cargoSpec{n: CargoBoxes, pass: CargoPass, half: CargoBoxHalf, kg: CargoBoxKg, drop: cargoDrop, noun: "box"}
	case PartsRun:
		return &cargoSpec{n: 6, pass: 5, half: 0.2, kg: 14, drop: partsDrop, noun: "crate", gold: 150, sil: 210}
	}
	return nil
}

// Tuning.
const (
	CargoVehicle = "sparrow@rm=bed_cage" // the Sparrow without its cage: the top of the load stands above the rails
	CargoBoxes   = 16
	CargoPass    = 12   // boxes that must arrive
	CargoBoxHalf = 0.12 // m: 24 cm cartons
	CargoBoxKg   = 5.0  // each
	DropRadius   = 10.0 // m
)

// Missions is the campaign in order. Positions are on the maps' ground.
var Missions = []Spec{
	{ID: Cargo, Title: "Cargo Delivery", Tagline: "Sixteen boxes. Three wheels. No straps.",
		Briefing: "The village shop needs its order at the industrial depot. The boxes ride loose in the Sparrow's bed: corner gently, brake early. At least 12 must arrive.",
		Goals:    []string{"Drive 16 loose boxes from the village to the industrial depot", "Deliver at least 12", "3 ★ losing at most one box"},
		Reward:   "Opens the Parts Run (the depot foreman's thanks) · achievement Handle With Care (every box)",
		Map:      "open_world", Vehicle: CargoVehicle, Start: V(-550, -545, 0), Yaw: 0.3, Hour: 10},
	{ID: PartsRun, Title: "Parts Run", Tagline: "Six crates of Halcyon parts. The garage shuts in five minutes.",
		Briefing: "The depot foreman liked the way the village order arrived. In return he has dug out what the Halcyon's owner has hunted for years: original parts for the old saloon. Load them in the Hauler and get them to Mira's restoration garage downtown before it closes. At least five of the six crates must arrive.",
		Goals:    []string{"Drive the crates from the depot to Mira's garage downtown", "Deliver at least 5 of the 6 crates", "Arrive within 5:00 (3 ★ under 2:30 with every crate)"},
		Reward:   "The Halcyon's restoration · achievement Parts Runner (every crate)",
		Map:      "open_world", Vehicle: "pickup", Start: V(262, -700, 0), Yaw: 0, Hour: 16.5, TimeLimit: 300},
	{ID: Checkpoint, Title: "Checkpoint Challenge", Tagline: "Eight arches. One route. No shortcuts.",
		Briefing: "Drive the lent Halcyon through eight glowing arches in order: round the city blocks, over the river bridge and out into the country. Miss one and the next won't count until you go back for it.",
		Goals:    []string{"Drive the Halcyon through eight arches, in order", "3 ★ under 2:30"},
		Reward:   "Opens Homecoming · achievement Clean Sweep (under 2:30)",
		Map:      "open_world", Vehicle: "relic", Start: V(188, -120, 0), Yaw: math.Pi / 2, Hour: 17.5, Route: checkpointRoute},
	{ID: Homecoming, Title: "Homecoming", Tagline: "One last drive in the Halcyon, after dark, without a scratch.",
		Briefing: "Mira has finished the Halcyon with the parts you brought, and you have proved yourself at its wheel. Its owner is waiting in the village tonight. Drive it home through the arches: out of the city, over the river bridge and down the country road. Bring it back with less than 10 % damage and he'll hand you the keys for good.",
		Goals:    []string{"Drive the Halcyon from Mira's garage to the village", "Every arch, in order", "Keep the damage under 10 %"},
		Reward:   "Halcyon '58 Saloon for free roam · achievements Halcyon Days, Mint Condition (under 3 % damage)",
		Map:      "open_world", Vehicle: "relic", Start: V(338, -255, 0), Yaw: math.Pi / 2, Hour: 21.5,
		Route: homeRoute, MaxDamage: 0.10},
}

// partsDrop is Mira's garage, on a downtown street.
var partsDrop = V(338, -255, 0)

// homeRoute is Homecoming's arches: up the garage's street, west along
// the main street, out over the river bridge, down the country road to the
// village square.
var homeRoute = []Vec3{
	V(338, -200, 0),  // up the street
	V(338, -150, 0),  // left at the junction onto the main street
	V(230, -150, 0),  // west
	V(60, -156, 0),   // out of town, over the river bridge
	V(-100, -150, 0), // the fork
	V(-210, -320, 0), // down the country road
	V(-300, -450, 0), // the bend
	V(-430, -523, 0), // into the village
	V(-478, -540, 0), // the square
}

var cargoDrop = V(262, -700, 0)

// checkpointRoute is the Checkpoint Challenge's arches in order, each at a
// turn or on a stretch of the route (snapped onto the road under it).
var checkpointRoute = []Vec3{
	V(188, -75, 0),   // up the avenue
	V(338, -75, 0),   // right, along the street
	V(338, -225, 0),  // right again, two blocks south
	V(188, -225, 0),  // right, back west
	V(188, -158, 0),  // right, up to the west road
	V(60, -156, 0),   // left, out of town and over the river bridge
	V(-100, -150, 0), // the fork beyond it
	V(-180, -260, 0), // left, down the country road
}

// Gate is one checkpoint arch: a vertical plane across the road at Pos,
// facing along the route (Dir), HalfWidth either side of its centre.
type Gate struct {
	Pos       Vec3
	Dir       Vec3 // unit, horizontal: the way through
	HalfWidth float64
}

// Gates builds the Checkpoint Challenge's arches (see GatesFor).
func Gates(e *env.Environment) []Gate { return GatesFor(e, Index(Checkpoint)) }

// GatesFor builds an arch mission's arches on a map: each is moved onto the
// nearest road and turned across the route (the bisector of the way in and
// the way out).
func GatesFor(e *env.Environment, mi int) []Gate {
	route := Missions[mi].Route
	snap := func(p Vec3) (Vec3, float64) {
		best, bd, w := p, math.Inf(1), 8.0
		for _, r := range e.Roads {
			for s := 0; s+1 < len(r.Pts); s++ {
				a, b := r.Pts[s], r.Pts[s+1]
				ab := b.Sub(a)
				l2 := ab.X*ab.X + ab.Y*ab.Y
				if l2 < 1e-9 {
					continue
				}
				t := Clamp(((p.X-a.X)*ab.X+(p.Y-a.Y)*ab.Y)/l2, 0, 1)
				q := a.Add(ab.Scale(t))
				if d := math.Hypot(q.X-p.X, q.Y-p.Y); d < bd {
					best, bd, w = q, d, r.Width
				}
			}
		}
		return best, w
	}
	pts := make([]Vec3, len(route))
	widths := make([]float64, len(route))
	for i, p := range route {
		pts[i], widths[i] = snap(p)
		pts[i].Z = e.Ground(pts[i].Add(V(0, 0, 3))).Point.Z
	}
	start, _ := StartPose(e, mi)
	var out []Gate
	for i, p := range pts {
		prev := start
		if i > 0 {
			prev = pts[i-1]
		}
		in := V(p.X-prev.X, p.Y-prev.Y, 0).Norm()
		dir := in
		if i+1 < len(pts) {
			nx := V(pts[i+1].X-p.X, pts[i+1].Y-p.Y, 0).Norm()
			if b := in.Add(nx); b.Len() > 0.2 {
				dir = b.Norm()
			}
		}
		// A gate at a corner spans the junction diagonally: make it wider.
		hw := widths[i]/2 + 3
		if c := dir.Dot(in); c < 0.95 {
			hw /= math.Max(c, 0.5)
		}
		out = append(out, Gate{Pos: p, Dir: dir, HalfWidth: hw})
	}
	return out
}

// Index returns a mission's position in the campaign, or -1.
func Index(id string) int {
	for i, m := range Missions {
		if m.ID == id {
			return i
		}
	}
	return -1
}

// Achiever unlocks achievements (achievements.Store).
type Achiever = missions.Achiever

// Stat is one line of a result screen.
type Stat struct {
	Label string `json:"label"`
	Value string `json:"value"`
}

// Result is a finished mission, for the victory screen.
type Result struct {
	Mission  string   `json:"mission"`
	Title    string   `json:"title"`
	Index    int      `json:"index"`
	Stars    int      `json:"stars"`
	Stats    []Stat   `json:"stats"`
	Rewards  []string `json:"rewards,omitempty"`
	Next     int      `json:"next"`               // next mission index, -1 after the last
	Campaign bool     `json:"campaign,omitempty"` // the whole campaign is complete
	Stamp    int64    `json:"stamp"`              // when it was won (unix ms): each is shown once
}

// Info is a mission as the campaign screen lists it.
type Info struct {
	Spec
	Index     int     `json:"index"`
	Available bool    `json:"available"`
	Completed bool    `json:"completed"`
	Stars     int     `json:"stars"`
	Attempts  int     `json:"attempts"`
	Best      float64 `json:"best,omitempty"` // best time (s)
	Stats     []Stat  `json:"stats,omitempty"`
}

// Ctx is one update's view of the game.
type Ctx struct {
	World  *world.World
	Map    string
	Player int32 // the player's vehicle (0 if none)
	OnFoot bool
	Dt     float64 // simulated seconds since the last update
}

// Manager runs the campaign.
type Manager struct {
	prog   *progress.Store
	ach    Achiever
	run    *run
	events []missions.Event
	result *Result
	last   *Result // the latest victory, repeated so a lost frame can't hide it
}

// New creates a manager. Records of missions no longer in the campaign
// are removed from the saved progress.
func New(prog *progress.Store, ach Achiever) *Manager {
	for _, id := range obsolete {
		prog.RemoveMission(id)
		prog.RemoveStatsWithPrefix(id + "_")
	}
	_ = prog.Save()
	return &Manager{prog: prog, ach: ach}
}

// Active returns the running mission's index, or -1.
func (m *Manager) Active() int {
	if m.run == nil {
		return -1
	}
	return m.run.idx
}

// Vehicle returns the running mission's vehicle (0 if none).
func (m *Manager) Vehicle() int32 {
	if m.run == nil {
		return 0
	}
	return m.run.vehicle
}

// Available reports whether mission i may be played: the first always,
// the others once the one before has been completed.
func (m *Manager) Available(i int) bool {
	if i < 0 || i >= len(Missions) {
		return false
	}
	// (A mission already completed stays open: inserting new missions into
	// the campaign must not lock what a player has done.)
	return i == 0 || m.prog.Mission(Missions[i-1].ID).Completed || m.prog.Mission(Missions[i].ID).Completed
}

// Completed reports whether the whole campaign has been won.
func (m *Manager) Completed() bool { return m.prog.Mission(Missions[len(Missions)-1].ID).Completed }

// Catalog lists the missions with their progress.
func (m *Manager) Catalog() []Info {
	var out []Info
	for i, s := range Missions {
		rec := m.prog.Mission(s.ID)
		out = append(out, Info{Spec: s, Index: i, Available: m.Available(i), Completed: rec.Completed,
			Stars: int(m.prog.Stat(s.ID + "_stars")), Attempts: rec.Attempts, Best: rec.Best, Stats: m.bestStats(s.ID)})
	}
	return out
}

// Summary is the campaign's overall record.
func (m *Manager) Summary() map[string]any {
	done, stars, attempts := 0, 0, 0
	for _, s := range Missions {
		rec := m.prog.Mission(s.ID)
		if rec.Completed {
			done++
		}
		stars += int(m.prog.Stat(s.ID + "_stars"))
		attempts += rec.Attempts
	}
	return map[string]any{"completed": done, "total": len(Missions), "stars": stars, "maxStars": 3 * len(Missions),
		"attempts": attempts, "finished": m.Completed()}
}

// TakeResult returns the result of a mission that just ended in victory
// (once).
func (m *Manager) TakeResult() *Result {
	r := m.result
	m.result = nil
	return r
}

// LastResult returns the latest victory (nil if none this session).
func (m *Manager) LastResult() *Result { return m.last }

// Abort fails the running mission (the player changed map, quit...).
func (m *Manager) Abort(reason string) {
	if m.run != nil {
		m.fail(reason)
	}
}

// Begin starts mission i with the player in vehicle id (already spawned
// at the mission's start by the caller).
func (m *Manager) Begin(i int, w *world.World, mapName string, id int32) error {
	if !m.Available(i) {
		return fmt.Errorf("finish %s first", Missions[i-1].Title)
	}
	s := Missions[i]
	r := &run{idx: i, spec: s, vehicle: id}
	w.SetHour(s.Hour)
	w.With(id, func(v *vehicle.Vehicle) {
		r.resets = v.Resets
		r.last = v.Frame.C
		v.Fuel = v.Def.Tank()
		v.Input = vehicle.Input{}
		v.KeyOff = false
	})
	if cs := cargoOf(s.ID); cs != nil { // loaded once the vehicle has settled on its springs (step)
		var room int
		w.With(id, func(v *vehicle.Vehicle) { room = len(v.BedSpots(cs.n, cs.half)) })
		if room < cs.pass {
			return fmt.Errorf("the %s has no room for the load", s.Vehicle)
		}
		w.With(id, func(v *vehicle.Vehicle) { v.Input.Handbrake = 1 })
	}
	if len(s.Route) > 0 {
		r.gates = GatesFor(w.Env, i)
	}
	m.run = r
	m.prog.UpdateMission(s.ID, func(rec *progress.Mission) { rec.Attempts++ })
	_ = m.prog.Save()
	m.emit(missions.Event{Kind: "started", Mission: s.ID, Title: s.Title, Text: s.Briefing})
	return nil
}

// RecoverAllowed reports whether recovering the vehicle is allowed now,
// with the reason if not.
func (m *Manager) RecoverAllowed() (bool, string) {
	if m.run != nil && cargoOf(m.run.spec.ID) != nil {
		return false, "Recovering would spill the load: drive carefully instead"
	}
	return true, ""
}

// Update advances the running mission by one frame and returns the HUD
// view and new events.
func (m *Manager) Update(c Ctx) (missions.View, []missions.Event) {
	var v missions.View
	r := m.run
	if r != nil {
		switch {
		case c.Map != r.spec.Map:
			m.fail("You left the mission area.")
		case !c.OnFoot && c.Player != r.vehicle:
			m.fail("You left the mission vehicle.")
		default:
			r.t += c.Dt
			v = missions.View{Active: r.spec.ID, Title: r.spec.Title, Elapsed: r.t}
			if fail, done := m.step(&c, r, &v); fail != "" {
				m.fail(fail)
				v = missions.View{}
			} else if done {
				m.win(r)
				v = missions.View{}
			}
		}
	}
	ev := m.events
	m.events = nil
	return v, ev
}

func (m *Manager) emit(e missions.Event) { m.events = append(m.events, e) }

func (m *Manager) fail(reason string) {
	r := m.run
	m.run = nil
	m.emit(missions.Event{Kind: "failed", Mission: r.spec.ID, Title: r.spec.Title + " failed", Text: reason + " (replay it from the Campaign menu)"})
}

// win records a completed mission, grants its rewards and prepares the
// victory screen.
func (m *Manager) win(r *run) {
	m.run = nil
	s := r.spec
	stars, stats := r.score()
	res := &Result{Mission: s.ID, Title: s.Title, Index: r.idx, Stars: stars, Stats: stats, Next: r.idx + 1}
	if res.Next >= len(Missions) {
		res.Next = -1
	}
	rec := m.prog.Mission(s.ID)
	best := rec.Best == 0 || r.t < rec.Best
	m.prog.UpdateMission(s.ID, func(rec *progress.Mission) {
		rec.Completed, rec.Discovered = true, true
		if best {
			rec.Best = r.t
		}
	})
	if float64(stars) > m.prog.Stat(s.ID+"_stars") {
		m.prog.SetStat(s.ID+"_stars", float64(stars))
	}
	for _, st := range r.records() {
		if old := m.prog.Stat(st.key); old == 0 || st.better(st.val, old) {
			m.prog.SetStat(st.key, st.val)
		}
	}
	grant := func(id, text string) {
		if m.ach == nil {
			return
		}
		if first, _ := m.ach.Unlock(id); first {
			m.emit(missions.Event{Kind: "achievement", ID: id})
			res.Rewards = append(res.Rewards, text)
		}
	}
	switch s.ID {
	case Cargo:
		if r.delivered == r.boxes {
			grant(AchCareful, "Achievement: Handle With Care")
		}
	case PartsRun:
		if r.delivered == r.boxes {
			grant(AchPartsRun, "Achievement: Parts Runner")
		}
	case Checkpoint:
		if r.t < cleanSweep {
			grant(AchCleanSweep, "Achievement: Clean Sweep")
		}
	case Homecoming:
		if r.damage < 0.03 {
			grant(AchMint, "Achievement: Mint Condition")
		}
	}
	if res.Next < 0 { // the campaign is won: the Halcyon is yours
		if m.prog.Unlock(vehicle.UnlockRelic) {
			res.Rewards = append(res.Rewards, "Vehicle unlocked: Halcyon '58 Saloon (free roam)")
			m.emit(missions.Event{Kind: "reward", ID: vehicle.UnlockRelic, Text: "Halcyon '58 Saloon — yours to drive in free roam"})
		}
		grant(AchHalcyon, "Achievement: Halcyon Days")
		res.Campaign = true
	}
	_ = m.prog.Save()
	res.Stamp = time.Now().UnixMilli()
	m.result, m.last = res, res
	m.emit(missions.Event{Kind: "completed", Mission: s.ID, Title: s.Title + " complete", Text: starText(stars)})
}

func (m *Manager) bestStats(id string) []Stat {
	p := m.prog
	if !p.Mission(id).Completed {
		return nil
	}
	switch id {
	case Cargo:
		return []Stat{{"Best delivery", fmt.Sprintf("%.0f of %d boxes", p.Stat(Cargo+"_boxes"), CargoBoxes)}, {"Best time", clock(p.Stat(Cargo + "_time"))}}
	case PartsRun:
		return []Stat{{"Best delivery", fmt.Sprintf("%.0f of 6 crates", p.Stat(PartsRun+"_boxes"))}, {"Best time", clock(p.Stat(PartsRun + "_time"))}}
	case Checkpoint:
		return []Stat{{"Best time", clock(p.Stat(Checkpoint + "_time"))}}
	case Homecoming:
		return []Stat{{"Best time", clock(p.Stat(Homecoming + "_time"))}, {"Least damage", fmt.Sprintf("%.0f %%", p.Stat(Homecoming+"_damage")*100)}}
	}
	return nil
}

func starText(n int) string {
	s := ""
	for i := 0; i < 3; i++ {
		if i < n {
			s += "★"
		} else {
			s += "☆"
		}
	}
	return s
}

func clock(s float64) string {
	if s <= 0 {
		return "-"
	}
	return fmt.Sprintf("%d:%04.1f", int(s)/60, math.Mod(s, 60))
}

// ground puts a point on the map's drivable surface.
func ground(e *env.Environment, p Vec3) Vec3 {
	p.Z = e.Ground(V(p.X, p.Y, p.Z+200)).Point.Z
	return p
}

// StartPose returns where mission i starts on its map (on the ground).
func StartPose(e *env.Environment, i int) (Vec3, float64) {
	s := Missions[i]
	sp := e.SafeSpawn(env.Spawn{Name: s.ID, Pos: ground(e, s.Start), Yaw: s.Yaw})
	return sp.Pos, sp.Yaw
}
