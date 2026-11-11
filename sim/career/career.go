// Package career keeps the player's driving record across sessions (total
// distance, top speed, longest jump, maps driven, fuel pumped, tasks
// done) and unlocks the driving achievements when the record earns them.
// Everything is measured from the simulation each frame: nothing is
// granted without the driving behind it.
package career

import (
	"math"

	"openroad/sim/achievements"
	. "openroad/sim/mathx"
	"openroad/sim/progress"
)

// Stat keys in the progress store.
const (
	StatKm      = "career_km"       // total km driven
	StatTop     = "career_top_kmh"  // best speed (km/h)
	StatAir     = "career_air_s"    // longest time with all wheels off the ground (s)
	StatFuel    = "career_fuel_l"   // litres pumped at stations
	StatTasks   = "career_tasks"    // different tasks completed
	StatWrecked = "career_wrecked"  // 1 once a vehicle has been wrecked
	visitPrefix = "career_visited:" // + map name: 1 once 200 m have been driven there
)

// Thresholds.
const (
	VisitMetres = 200.0 // driving that counts as having played a map
	WreckDamage = 0.6
	maxStep     = 15.0 // m: a longer jump in position is a teleport, not driving
)

// Sample is one frame of the player's driving.
type Sample struct {
	Map        string
	Vehicle    int32 // changes when the player changes vehicle
	Pos        Vec3
	Speed      float64 // m/s
	Wheels     int     // wheels fitted
	Contact    int     // wheels touching the ground
	Damage     float64 // overall 0..1
	FuelPumped float64 // litres taken at a pump this frame
	Dt         float64 // simulated seconds since the last sample
	OnFoot     bool
}

// Unlocker grants achievements (achievements.Store).
type Unlocker interface {
	Unlock(id string) (bool, error)
}

// Tracker accumulates the record.
type Tracker struct {
	prog    *progress.Store
	ach     Unlocker
	maps    []string
	last    Sample
	have    bool
	air     float64 // current airborne time
	onMap   float64 // m driven on the current map this session
	saveT   float64
	unlocks []achievements.Definition
}

// New creates a tracker over a list of every map (World Traveller).
func New(prog *progress.Store, ach Unlocker, maps []string) *Tracker {
	achievements.SetGoal(achievements.WorldTraveller.ID, float64(len(maps)))
	return &Tracker{prog: prog, ach: ach, maps: maps}
}

// Update records one frame and returns the achievements it unlocked.
func (t *Tracker) Update(s Sample) []achievements.Definition {
	t.unlocks = nil
	p := t.prog
	if s.OnFoot || s.Vehicle == 0 {
		t.have, t.air = false, 0
		return t.check()
	}
	if t.have && (s.Map != t.last.Map) {
		t.onMap = 0
	}
	if t.have && s.Vehicle == t.last.Vehicle && s.Map == t.last.Map {
		if d := math.Hypot(s.Pos.X-t.last.Pos.X, s.Pos.Y-t.last.Pos.Y); d < maxStep {
			p.SetStat(StatKm, p.Stat(StatKm)+d/1000)
			t.onMap += d
			if t.onMap >= VisitMetres && p.Stat(visitPrefix+s.Map) == 0 {
				p.SetStat(visitPrefix+s.Map, 1)
			}
		}
		// Airborne: every fitted wheel off the ground, and moving (a car on
		// its roof has no wheel contact either, but isn't flying).
		if s.Wheels > 0 && s.Contact == 0 && s.Speed > 3 {
			t.air += s.Dt
			if t.air > p.Stat(StatAir) {
				p.SetStat(StatAir, t.air)
			}
		} else {
			t.air = 0
		}
	} else {
		t.air = 0
	}
	if kmh := s.Speed * 3.6; kmh > p.Stat(StatTop) && kmh < 600 {
		p.SetStat(StatTop, kmh)
	}
	if s.Damage >= WreckDamage {
		p.SetStat(StatWrecked, 1)
	}
	if s.FuelPumped > 0 {
		p.SetStat(StatFuel, p.Stat(StatFuel)+s.FuelPumped)
	}
	t.last, t.have = s, true
	t.saveT += s.Dt
	if t.saveT > 10 {
		t.saveT = 0
		_ = p.Save()
	}
	return t.check()
}

// TaskCompleted records a newly completed task (first completion only).
func (t *Tracker) TaskCompleted() []achievements.Definition {
	t.unlocks = nil
	t.prog.SetStat(StatTasks, t.prog.Stat(StatTasks)+1)
	_ = t.prog.Save()
	return t.check()
}

// Visited is the number of maps driven on.
func (t *Tracker) Visited() int {
	n := 0
	for _, m := range t.maps {
		if t.prog.Stat(visitPrefix+m) > 0 {
			n++
		}
	}
	return n
}

// Progress is each counted achievement's current value, for the
// achievements page.
func (t *Tracker) Progress() map[string]float64 {
	p := t.prog
	km := p.Stat(StatKm)
	return map[string]float64{
		achievements.FirstKilometre.ID: km, achievements.RoadTripper.ID: km,
		achievements.TonUp.ID: p.Stat(StatTop), achievements.FlatOut.ID: p.Stat(StatTop),
		achievements.FrequentFlyer.ID: p.Stat(StatAir),
		achievements.Explorer.ID:      float64(t.Visited()), achievements.WorldTraveller.ID: float64(t.Visited()),
		achievements.PitStop.ID:  p.Stat(StatFuel),
		achievements.OnTheJob.ID: p.Stat(StatTasks), achievements.Taskmaster.ID: p.Stat(StatTasks),
	}
}

// check unlocks every driving achievement the record now earns.
func (t *Tracker) check() []achievements.Definition {
	prog := t.Progress()
	for _, d := range achievements.All {
		earned := false
		switch d.ID {
		case achievements.TotalLoss.ID:
			earned = t.prog.Stat(StatWrecked) > 0
		default:
			v, counted := prog[d.ID]
			earned = counted && d.Goal > 0 && v >= d.Goal
		}
		if earned {
			if first, _ := t.ach.Unlock(d.ID); first {
				t.unlocks = append(t.unlocks, d)
				_ = t.prog.Save()
			}
		}
	}
	return t.unlocks
}
