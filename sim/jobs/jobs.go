// Package jobs is the Missions board: standalone missions on the sandbox's
// own maps, each with a title, a briefing, goals and a reward. Six are
// always open (a delivery with loose crates, a city courier round with
// stops, a three-wheeler trial, a race against a time limit, a long
// multi-stage drive and an emergency call); three more, the Arden missions,
// are played in order and together earn the Arden Vireo (all three bodies)
// for free roam.
//
// A mission's route is given as legs along the map's roads (each leg runs
// along one road from where the last ended to its To point), so its arches,
// stops and drop zones always stand on a road and the whole route can be
// driven. The manager reuses the HUD types of the secret missions
// (missions.View, Marker, Event) and the campaign's arches (campaign.Gate)
// and result screen (campaign.Stat).
package jobs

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

// Leg is one stretch of a route along a single road.
type Leg struct {
	To    Vec3
	Stop  bool   // stop at To (a delivery address): stand still in the zone
	Stage string // the leg opens a new stage of the route (its name)
	Label string // what the stop is (shown on the HUD)
}

// Spec describes a mission.
type Spec struct {
	ID       string   `json:"id"`
	Title    string   `json:"title"`
	Kind     string   `json:"kind"` // Delivery, City, Three wheels, Time trial, Long route, Arden
	Tagline  string   `json:"tagline"`
	Briefing string   `json:"briefing"`
	Goals    []string `json:"goals"`
	Reward   string   `json:"reward"`
	Map      string   `json:"map"`
	Vehicle  string   `json:"vehicle"`
	Hour     float64  `json:"-"`
	Arden    bool     `json:"arden,omitempty"`

	Start     Vec3    `json:"-"`
	Legs      []Leg   `json:"-"`
	ArchEvery float64 `json:"-"` // arches along the route at this spacing (m); 0: only at turns and the finish

	Cargo     int     `json:"cargo,omitempty"` // crates loaded in the bed
	CargoPass int     `json:"cargoPass,omitempty"`
	CargoHalf float64 `json:"-"`
	CargoKg   float64 `json:"-"`

	TimeLimit    float64 `json:"timeLimit,omitempty"` // s; 0: none
	Gold, Silver float64 `json:"-"`                   // 3 and 2 stars under these times (s)

	Unlock      string `json:"-"` // paint (progress unlock) granted on the first win
	Achievement string `json:"-"`

	// A chase: the pursuer's vehicle, its head start behind the player (m)
	// and the vehicle an escape earns.
	Chaser        string  `json:"chaser,omitempty"`
	ChaserGap     float64 `json:"-"`
	UnlockVehicle string  `json:"-"`
}

// Ids.
const (
	MarketRun   = "job_market_run"
	Courier     = "job_courier"
	Trike       = "job_trike_trial"
	Expressway  = "job_expressway"
	ValleyRun   = "job_valley_express"
	FireCall    = "job_fire_call"
	ArdenEscape = "arden_escape"
	ArdenTrike  = "arden_three_wheels"
	ArdenLong   = "arden_long_road"
	AchArden    = "arden_owner"
	stopRadius  = 7.0
	dropRadius  = 10.0
	stopSeconds = 1.5
)

// Paint rewards (progress unlocks; the client offers them in Cosmetics).
const (
	PaintHarvest = "paint_harvest"
	PaintCourier = "paint_courier"
	PaintTeal    = "paint_teal"
	PaintChrono  = "paint_chrono"
	PaintValley  = "paint_valley"
	PaintSignal  = "paint_signal"
)

// Missions is the board, in menu order.
var Missions = []Spec{
	{ID: MarketRun, Title: "Market Morning", Kind: "Delivery", Tagline: "Ten crates of produce, a pickup and the morning traffic.",
		Briefing: "The village farm's produce goes to the city market: ten loose crates in the Hauler's bed, down the village road, along the highway and into downtown. Stop at the market stall to unload. At least eight crates must arrive.",
		Goals:    []string{"Drive the loaded pickup to the city market", "Deliver at least 8 of the 10 crates", "3 ★ under 2:20 with every crate"},
		Reward:   "Harvest Orange paint · achievement Market Gardener",
		Map:      "open_world", Vehicle: "pickup", Hour: 7, Start: V(-480, -540, 0),
		Legs:      []Leg{{To: V(-100, -150, 0)}, {To: V(180, -160, 0)}, {To: V(380, -150, 0), Stop: true, Label: "the market stall"}},
		ArchEvery: 250, Cargo: 10, CargoPass: 8, CargoHalf: 0.16, CargoKg: 9, Gold: 140, Silver: 200,
		Unlock: PaintHarvest, Achievement: "market_gardener"},
	{ID: Courier, Title: "Rush Hour Courier", Kind: "City", Tagline: "Four parcels, four addresses, four minutes.",
		Briefing: "Downtown courier round in the Pico: stop at each address in turn (stand still in the glowing zone for a moment to hand the parcel over). The office closes in four minutes.",
		Goals:    []string{"Stop at four addresses, in order", "Finish within 4:00", "3 ★ under 2:10"},
		Reward:   "Courier Yellow paint · achievement Signed For",
		Map:      "city", Vehicle: "hatchback", Hour: 8.5, Start: V(-250, -245, 0),
		Legs: []Leg{{To: V(-10, -245, 0), Stop: true, Label: "the bakery"}, {To: V(0, 25, 0), Stop: true, Label: "the dentist"},
			{To: V(200, 35, 0), Stop: true, Label: "the bookshop"}, {To: V(210, 235, 0), Stop: true, Label: "the town hall"}},
		TimeLimit: 240, Gold: 130, Silver: 170, Unlock: PaintCourier, Achievement: "signed_for"},
	{ID: Trike, Title: "Three-Wheel Trial", Kind: "Three wheels", Tagline: "One front wheel, a dirt trail and a lot of corners.",
		Briefing: "The Sparrow on the off-road park's long dirt trail: every arch in order, and keep it on its three wheels: if it stays on its side or roof, the trial is over.",
		Goals:    []string{"Drive the Sparrow through every arch of the trail", "Don't roll it over", "3 ★ under 2:40"},
		Reward:   "Sparrow Teal paint · achievement Tripod",
		Map:      "offroad", Vehicle: "sparrow", Hour: 11, Start: V(-350, -320, 0),
		Legs:      []Leg{{To: V(-300, 300, 0)}},
		ArchEvery: 130, Gold: 160, Silver: 220, Unlock: PaintTeal, Achievement: "tripod"},
	{ID: Expressway, Title: "Beat the Clock", Kind: "Time trial", Tagline: "1.8 km of expressway. 75 seconds. No excuses.",
		Briefing: "The Vanta GT on Metro City's expressway, end to end through the arches, before the clock runs out.",
		Goals:    []string{"Every arch, in order", "Reach the finish within 1:15", "3 ★ under 0:58"},
		Reward:   "Chrono Silver paint · achievement Against the Clock",
		Map:      "metro_city", Vehicle: "sports", Hour: 21, Start: V(-880, -700, 0),
		Legs:      []Leg{{To: V(880, -650, 0)}},
		ArchEvery: 250, TimeLimit: 75, Gold: 58, Silver: 66, Unlock: PaintChrono, Achievement: "against_the_clock"},
	{ID: ValleyRun, Title: "Valley Express", Kind: "Long route", Tagline: "Forest, ridge, city: three stages, one Ridgeback.",
		Briefing: "A long run across the open world in three stages: up the forest track, over the ridge trail and down the north road into the city. Arches mark the way; take the rough bits gently.",
		Goals:    []string{"Stage 1: the forest track", "Stage 2: the ridge trail", "Stage 3: the north road to the city", "3 ★ under 2:45"},
		Reward:   "Valley Green paint · achievement Long Hauler",
		Map:      "open_world", Vehicle: "suv", Hour: 15, Start: V(-100, -150, 0),
		Legs: []Leg{{To: V(-350, 150, 0), Stage: "The forest track"}, {To: V(-100, 950, 0), Stage: "The ridge trail"},
			{To: V(450, 120, 0), Stage: "The north road"}},
		ArchEvery: 320, Gold: 165, Silver: 230, Unlock: PaintValley, Achievement: "long_hauler"},
	{ID: FireCall, Title: "Emergency Call", Kind: "City", Tagline: "A fire across town. Lights on, go.",
		Briefing: "Take the Sentinel fire engine across Metro City to the call: follow the arches through the streets and stop at the scene within two minutes. It is long and heavy: brake well before the corners.",
		Goals:    []string{"Reach the fire within 2:00", "Stop at the scene", "3 ★ under 1:20"},
		Reward:   "Signal Red paint · achievement First Responder",
		Map:      "metro_city", Vehicle: "truck_fire", Hour: 19, Start: V(-438, -416, 0),
		Legs:      []Leg{{To: V(-6, -416, 0)}, {To: V(-6, -200, 0)}, {To: V(120, -200, 0), Stop: true, Label: "the fire"}},
		TimeLimit: 120, Gold: 80, Silver: 100, Unlock: PaintSignal, Achievement: "first_responder"},

	// The Arden missions: in order; together they earn the Arden Vireo.
	{ID: ArdenEscape, Title: "Escape", Kind: "Arden", Arden: true, Tagline: "A rusty pickup, a black sedan, and nowhere to hide.",
		Briefing: "You've taken Arden's old Hauler, the Rust Bucket, and the black Vireo V6 that guards the yard wants it back. Get out of the industrial estate, through the city and up the forest track to the finish, and don't let the sedan catch you: if it stays on your bumper, it's over. Shake it off and the black sedan is yours.",
		Goals:    []string{"Escape the black sedan in the rusty pickup", "Don't let it catch you: it mustn't stay right behind you", "Reach the end of the forest track"},
		Reward:   "Arden Vireo V6 'Shadow' (the black sedan) for your garage · Arden mission 1 of 3",
		Map:      "open_world", Vehicle: "pickup_rusty", Hour: 18.5, Start: V(450, -600, 0),
		Legs: []Leg{{To: V(450, -380, 0)}, {To: V(188, -375, 0)}, {To: V(188, -150, 0)}, {To: V(-100, -150, 0)},
			{To: V(-560, 270, 0)}},
		ArchEvery: 320, Gold: 120, Silver: 150,
		Chaser: "vireo_shadow", ChaserGap: 55, UnlockVehicle: vehicle.UnlockShadow},
	{ID: ArdenTrike, Title: "Three-Wheeled Adventure", Kind: "Arden", Arden: true, Tagline: "The airstrip road, the new river bridge, the depot.",
		Briefing: "Arden's courier Sparrow takes the hard way: up the old airstrip road, then the new depot road across the river bridge to the industrial depot. Every arch, in order, on three wheels.",
		Goals:    []string{"Pass every checkpoint in order", "Cross the new river bridge", "Reach the depot"},
		Reward:   "Arden mission 2 of 3",
		Map:      "open_world", Vehicle: "sparrow", Hour: 12, Start: V(-300, -860, 0),
		Legs:      []Leg{{To: V(-480, -560, 0)}, {To: V(203, -718, 0)}},
		ArchEvery: 120, Gold: 105, Silver: 140},
	{ID: ArdenLong, Title: "The Long Road", Kind: "Arden", Arden: true, Tagline: "4.5 km of motorway in an ordinary saloon.",
		Briefing: "Deliver the Meridian to Arden's showroom the long way: half the motorway ring, past every checkpoint, in three stages. Finish it and the Arden Vireo is yours, as a sedan, an estate and a hatchback.",
		Goals:    []string{"Stage 1: the southern straight", "Stage 2: the eastern sweep", "Stage 3: the northern run to the finish"},
		Reward:   "Arden Vireo Sedan, Estate and Hatchback · achievement Arden Owner",
		Map:      "highway", Vehicle: "sedan", Hour: 17, Start: V(-823, -1054, 0),
		Legs: []Leg{{To: V(170, -1152, 0), Stage: "The southern straight"}, {To: V(1399, -68, 0), Stage: "The eastern sweep"},
			{To: V(908, 1199, 0), Stage: "The northern run"}},
		ArchEvery: 500, Gold: 200, Silver: 250},
}

// Index returns a mission's position on the board, or -1.
func Index(id string) int {
	for i, m := range Missions {
		if m.ID == id {
			return i
		}
	}
	return -1
}

// Waypoint is a point of a route the player must pass: an arch to drive
// through, or a zone to stop in.
type Waypoint struct {
	Kind  string // arch | stop | finish | drop
	Gate  campaign.Gate
	Stage string // the stage that starts here ("" if none)
	Label string
}

// Route is a mission's course on its map.
type Route struct {
	Start Vec3
	Yaw   float64
	Path  []Vec3 // along the roads, start to end
	Ways  []Waypoint
	Err   error // the legs don't follow the map's roads (a bug)

	StartAt   float64 // where the player starts along Path (m)
	ChaserPos Vec3    // a chase: where the pursuer starts
	ChaserYaw float64
}

// legPath returns the stretch of road from a to b (both within reach of
// the same road), and its width.
func legPath(e *env.Environment, a, b Vec3) ([]Vec3, float64, error) {
	const reach = 22.0
	best, bestD := -1, math.Inf(1)
	var bi, bj int
	for ri, r := range e.Roads {
		i, di := nearest(r.Pts, a)
		j, dj := nearest(r.Pts, b)
		if di < reach && dj < reach && di+dj < bestD && i != j {
			best, bestD, bi, bj = ri, di+dj, i, j
		}
	}
	if best < 0 {
		return nil, 0, fmt.Errorf("no road from (%.0f, %.0f) to (%.0f, %.0f)", a.X, a.Y, b.X, b.Y)
	}
	pts := e.Roads[best].Pts
	var out []Vec3
	if bi <= bj {
		out = append(out, pts[bi:bj+1]...)
	} else {
		for k := bi; k >= bj; k-- {
			out = append(out, pts[k])
		}
	}
	return out, e.Roads[best].Width, nil
}

func nearest(pts []Vec3, p Vec3) (int, float64) {
	bi, bd := 0, math.Inf(1)
	for i, q := range pts {
		if d := math.Hypot(q.X-p.X, q.Y-p.Y); d < bd {
			bi, bd = i, d
		}
	}
	return bi, bd
}

func ground(e *env.Environment, p Vec3) Vec3 {
	p.Z = e.Ground(V(p.X, p.Y, p.Z+200)).Point.Z
	return p
}

// RouteFor lays out mission i's route on its map.
func RouteFor(e *env.Environment, i int) Route {
	s := Missions[i]
	var rt Route
	cur := s.Start
	type mark struct {
		at    float64 // distance along the path
		leg   int
		width float64
	}
	var legEnds []mark
	dist := 0.0
	var widths []float64
	for li, l := range s.Legs {
		pts, w, err := legPath(e, cur, l.To)
		if err != nil {
			rt.Err = fmt.Errorf("%s leg %d: %w", s.ID, li+1, err)
			return rt
		}
		for k, p := range pts {
			if len(rt.Path) > 0 {
				q := rt.Path[len(rt.Path)-1]
				d := math.Hypot(p.X-q.X, p.Y-q.Y)
				if d < 0.5 || (k == 0 && li > 0) {
					continue
				}
				dist += d
			}
			rt.Path = append(rt.Path, p)
			widths = append(widths, w)
		}
		legEnds = append(legEnds, mark{dist, li, w})
		cur = l.To
	}
	// Distances along the path.
	at := make([]float64, len(rt.Path))
	for k := 1; k < len(rt.Path); k++ {
		at[k] = at[k-1] + math.Hypot(rt.Path[k].X-rt.Path[k-1].X, rt.Path[k].Y-rt.Path[k-1].Y)
	}
	total := at[len(at)-1]
	pointAt := func(d float64) (Vec3, Vec3, float64) { // position, direction, width
		k := 1
		for k < len(at)-1 && at[k] < d {
			k++
		}
		a, b := rt.Path[k-1], rt.Path[k]
		u := Clamp((d-at[k-1])/math.Max(at[k]-at[k-1], 1e-6), 0, 1)
		return ground(e, a.Add(b.Sub(a).Scale(u))), V(b.X-a.X, b.Y-a.Y, 0).Norm(), widths[k]
	}
	at0 := 2.0
	if s.Chaser != "" { // the pursuer starts at the beginning of the route, the player ahead of it
		at0 = 6 + s.ChaserGap
		cp, cd, _ := pointAt(6)
		rt.ChaserPos, rt.ChaserYaw = cp, math.Atan2(cd.Y, cd.X)
	}
	rt.StartAt = at0
	start, dir, _ := pointAt(at0)
	sp := e.SafeSpawn(env.Spawn{Name: s.ID, Pos: start, Yaw: math.Atan2(dir.Y, dir.X)})
	rt.Start, rt.Yaw = sp.Pos, sp.Yaw
	// Waypoints: arches every ArchEvery, an arch just past each turn, the
	// stops at their leg ends, and the finish (an arch, or a stop zone).
	type cand struct {
		d     float64
		kind  string
		stage string
		label string
	}
	var cs []cand
	stageAt := map[int]string{}
	for li, l := range s.Legs {
		if l.Stage != "" {
			stageAt[li] = l.Stage
		}
	}
	legStart := 0.0
	for k, m := range legEnds {
		l := s.Legs[m.leg]
		if st := stageAt[k]; st != "" {
			cs = append(cs, cand{d: math.Min(legStart+25, m.at-5), kind: "arch", stage: st})
		}
		last := k == len(legEnds)-1
		switch {
		case l.Stop:
			kind := "stop"
			if last && s.Cargo > 0 {
				kind = "drop"
			}
			cs = append(cs, cand{d: m.at, kind: kind, label: l.Label})
		case last:
			cs = append(cs, cand{d: total - 3, kind: "finish"})
		default:
			cs = append(cs, cand{d: m.at + 35, kind: "arch"}) // a little way round the corner
		}
		legStart = m.at
	}
	if s.ArchEvery > 0 {
		for d := s.ArchEvery; d < total-s.ArchEvery*0.5; d += s.ArchEvery {
			cs = append(cs, cand{d: d, kind: "arch"})
		}
	}
	// In order along the route; drop arches too close to another waypoint
	// (stops and stage starts win).
	for a := 1; a < len(cs); a++ {
		for b := a; b > 0 && cs[b].d < cs[b-1].d; b-- {
			cs[b], cs[b-1] = cs[b-1], cs[b]
		}
	}
	var kept []cand
	for _, c := range cs {
		if c.d < rt.StartAt+15 || c.d > total {
			continue
		}
		if n := len(kept); n > 0 && c.d-kept[n-1].d < 40 {
			prev := &kept[n-1]
			if prev.kind == "arch" && prev.stage == "" {
				*prev = c // the plain arch gives way
				continue
			}
			if c.kind == "arch" && c.stage == "" {
				continue
			}
		}
		kept = append(kept, c)
	}
	for _, c := range kept {
		p, d, w := pointAt(c.d)
		rt.Ways = append(rt.Ways, Waypoint{Kind: c.kind, Gate: campaign.Gate{Pos: p, Dir: d, HalfWidth: w/2 + 5}, Stage: c.stage, Label: c.label})
	}
	return rt
}

// Info is a mission as the board lists it.
type Info struct {
	Spec
	Index     int     `json:"index"`
	Available bool    `json:"available"`
	Completed bool    `json:"completed"`
	Stars     int     `json:"stars"`
	Attempts  int     `json:"attempts"`
	Best      float64 `json:"best,omitempty"`
}

// Result is a finished mission (the campaign's result screen format).
type Result struct {
	Mission string          `json:"mission"`
	Title   string          `json:"title"`
	Index   int             `json:"index"`
	Stars   int             `json:"stars"`
	Stats   []campaign.Stat `json:"stats"`
	Rewards []string        `json:"rewards,omitempty"`
	Next    int             `json:"next"` // the next Arden mission, else -1
	Arden   bool            `json:"arden,omitempty"`
	Stamp   int64           `json:"stamp"`
	Kind    string          `json:"kind"` // "job"
}

// Ctx is one update.
type Ctx struct {
	World  *world.World
	Map    string
	Player int32
	OnFoot bool
	Dt     float64
}

// Manager runs the board.
type Manager struct {
	prog   *progress.Store
	ach    missions.Achiever
	run    *run
	events []missions.Event
	last   *Result
}

// New creates a manager.
func New(prog *progress.Store, ach missions.Achiever) *Manager {
	for _, id := range obsolete { // missions no longer on the board
		prog.RemoveMission(id)
		prog.RemoveStatsWithPrefix(id + "_")
	}
	_ = prog.Save()
	return &Manager{prog: prog, ach: ach}
}

// obsolete are the records of missions that have been removed: the old
// first Arden missions (a flatbed delivery of crates, then a train),
// replaced by Escape.
var obsolete = []string{"arden_last_delivery", "arden_last_train"}

// Available reports whether mission i may be played: every ordinary
// mission, and each Arden mission once the one before it is done.
func (m *Manager) Available(i int) bool {
	if i < 0 || i >= len(Missions) {
		return false
	}
	if !Missions[i].Arden || i == 0 || !Missions[i-1].Arden {
		return true
	}
	return m.prog.Mission(Missions[i-1].ID).Completed
}

// Active is the running mission's index, or -1.
func (m *Manager) Active() int {
	if m.run == nil {
		return -1
	}
	return m.run.idx
}

// Vehicle is the running mission's vehicle (0 if none).
func (m *Manager) Vehicle() int32 {
	if m.run == nil {
		return 0
	}
	return m.run.vehicle
}

// LastResult is the latest won mission (nil if none this session).
func (m *Manager) LastResult() *Result { return m.last }

// ArdenDone reports whether all three Arden missions are complete.
func (m *Manager) ArdenDone() bool {
	for _, s := range Missions {
		if s.Arden && !m.prog.Mission(s.ID).Completed {
			return false
		}
	}
	return true
}

// Catalog lists the missions with their records.
func (m *Manager) Catalog() []Info {
	var out []Info
	for i, s := range Missions {
		rec := m.prog.Mission(s.ID)
		out = append(out, Info{Spec: s, Index: i, Available: m.Available(i), Completed: rec.Completed,
			Stars: int(m.prog.Stat(s.ID + "_stars")), Attempts: rec.Attempts, Best: rec.Best})
	}
	return out
}

// RecoverAllowed reports whether recovering the vehicle is allowed now.
func (m *Manager) RecoverAllowed() (bool, string) {
	if m.run != nil && m.run.spec.Cargo > 0 {
		return false, "Recovering would spill the load: drive carefully instead"
	}
	return true, ""
}

// Begin starts mission i with the player in vehicle id (spawned by the
// caller at RouteFor's start).
func (m *Manager) Begin(i int, w *world.World, id int32) error {
	if !m.Available(i) {
		return fmt.Errorf("finish %s first", Missions[i-1].Title)
	}
	s := Missions[i]
	rt := RouteFor(w.Env, i)
	if rt.Err != nil {
		return rt.Err
	}
	r := &run{idx: i, spec: s, vehicle: id, route: rt, w: w}
	if s.Chaser != "" {
		cid, err := w.SpawnAt(s.Chaser, rt.ChaserPos, rt.ChaserYaw)
		if err != nil {
			return err
		}
		r.chaser = cid
		w.With(cid, func(v *vehicle.Vehicle) { v.Lights.Head = true })
	}
	w.SetHour(s.Hour)
	w.With(id, func(v *vehicle.Vehicle) {
		r.resets, r.last = v.Resets, v.Frame.C
		v.Fuel = v.Def.Tank()
		v.Input = vehicle.Input{}
		v.KeyOff = false
		if s.Cargo > 0 {
			v.Input.Handbrake = 1 // stand still while the crates go in
		}
	})
	m.run = r
	m.prog.UpdateMission(s.ID, func(rec *progress.Mission) { rec.Attempts++; rec.Discovered = true })
	_ = m.prog.Save()
	m.emit(missions.Event{Kind: "started", Mission: s.ID, Title: s.Title, Text: s.Briefing})
	return nil
}

// Abort fails the running mission.
func (m *Manager) Abort(reason string) {
	if r := m.run; r != nil {
		m.run = nil
		r.cleanup()
		m.emit(missions.Event{Kind: "failed", Mission: r.spec.ID, Title: r.spec.Title + " failed", Text: reason + " (replay it from Missions)"})
	}
}

func (m *Manager) emit(e missions.Event) { m.events = append(m.events, e) }

// Update advances the running mission by a frame.
func (m *Manager) Update(c Ctx) (missions.View, []missions.Event) {
	var v missions.View
	if r := m.run; r != nil {
		switch {
		case c.Map != r.spec.Map:
			m.Abort("You left the mission's map.")
		case !c.OnFoot && c.Player != r.vehicle:
			m.Abort("You left the mission vehicle.")
		default:
			r.t += c.Dt
			v = missions.View{Active: r.spec.ID, Title: r.spec.Title, Elapsed: r.t}
			if fail, done := m.step(&c, r, &v); fail != "" {
				m.Abort(fail)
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

// win records the mission, grants its rewards and prepares the result.
func (m *Manager) win(r *run) {
	m.run = nil
	r.cleanup()
	s := r.spec
	stars := 1
	switch {
	case r.t <= s.Gold:
		stars = 3
	case r.t <= s.Silver:
		stars = 2
	}
	if s.Cargo > 0 && r.delivered < r.loaded && stars > 2 {
		stars = 2 // 3 stars only with every crate
	}
	stats := []campaign.Stat{{Label: "Time", Value: clock(r.t)}}
	if s.Cargo > 0 {
		stats = append(stats, campaign.Stat{Label: "Crates delivered", Value: fmt.Sprintf("%d of %d", r.delivered, r.loaded)})
	}
	if s.TimeLimit > 0 {
		stats = append(stats, campaign.Stat{Label: "Time limit", Value: clock(s.TimeLimit)})
	}
	stats = append(stats, campaign.Stat{Label: "3 ★ / 2 ★ under", Value: clock(s.Gold) + " / " + clock(s.Silver)})
	for _, sp := range r.stages {
		stats = append(stats, campaign.Stat{Label: sp.name, Value: clock(sp.t)})
	}
	rec := m.prog.Mission(s.ID)
	if rec.Best == 0 || r.t < rec.Best {
		stats = append(stats, campaign.Stat{Label: "Personal best", Value: "new!"})
	}
	m.prog.UpdateMission(s.ID, func(rec *progress.Mission) {
		rec.Completed, rec.Discovered = true, true
		if rec.Best == 0 || r.t < rec.Best {
			rec.Best = r.t
		}
	})
	if float64(stars) > m.prog.Stat(s.ID+"_stars") {
		m.prog.SetStat(s.ID+"_stars", float64(stars))
	}
	if s.Chaser != "" {
		stats = append(stats, campaign.Stat{Label: "Closest the black sedan got", Value: fmt.Sprintf("%.0f m", r.closest)})
	}
	res := &Result{Mission: s.ID, Title: s.Title, Index: r.idx, Stars: stars, Stats: stats, Next: -1, Arden: s.Arden, Kind: "job"}
	grant := func(id string) {
		if id == "" || m.ach == nil {
			return
		}
		if first, _ := m.ach.Unlock(id); first {
			m.emit(missions.Event{Kind: "achievement", ID: id})
			res.Rewards = append(res.Rewards, "Achievement: "+achievementName(id))
		}
	}
	if s.Unlock != "" && m.prog.Unlock(s.Unlock) {
		res.Rewards = append(res.Rewards, "New paint: "+paintName(s.Unlock)+" (Tab → Cosmetics)")
		m.emit(missions.Event{Kind: "reward", ID: s.Unlock, Text: paintName(s.Unlock) + " paint unlocked"})
	}
	grant(s.Achievement)
	if s.UnlockVehicle != "" && m.prog.Unlock(s.UnlockVehicle) {
		name := vehicleName(s.Chaser)
		res.Rewards = append(res.Rewards, "Vehicle unlocked: "+name+" (in your garage)")
		m.emit(missions.Event{Kind: "reward", ID: s.UnlockVehicle, Text: "The " + name + " is yours: find it in the garage"})
	}
	if s.Arden {
		if r.idx+1 < len(Missions) && Missions[r.idx+1].Arden {
			res.Next = r.idx + 1
		}
		if m.ArdenDone() && m.prog.Unlock(vehicle.UnlockVireo) {
			res.Rewards = append(res.Rewards, "Vehicles unlocked: Arden Vireo Sedan, Estate and Hatchback (free roam)")
			m.emit(missions.Event{Kind: "reward", ID: vehicle.UnlockVireo, Text: "The Arden Vireo is yours: sedan, estate and hatchback"})
			grant(AchArden)
		}
	}
	_ = m.prog.Save()
	res.Stamp = time.Now().UnixMilli()
	m.last = res
	m.emit(missions.Event{Kind: "completed", Mission: s.ID, Title: s.Title + " complete", Text: starText(stars) + " · " + clock(r.t)})
}

var names = map[string]string{
	PaintHarvest: "Harvest Orange", PaintCourier: "Courier Yellow", PaintTeal: "Sparrow Teal",
	PaintChrono: "Chrono Silver", PaintValley: "Valley Green", PaintSignal: "Signal Red",
	"market_gardener": "Market Gardener", "signed_for": "Signed For", "tripod": "Tripod",
	"against_the_clock": "Against the Clock", "long_hauler": "Long Hauler", "first_responder": "First Responder",
	AchArden: "Arden Owner",
}

func vehicleName(id string) string {
	if d, err := vehicle.Lookup(id); err == nil {
		return d.Name
	}
	return id
}

func paintName(id string) string       { return names[id] }
func achievementName(id string) string { return names[id] }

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
