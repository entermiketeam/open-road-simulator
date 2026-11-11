package main

import (
	"openroad/sim/achievements"
	"openroad/sim/career"
	. "openroad/sim/mathx"
	"openroad/sim/missions"
	"openroad/sim/tasks"
	"openroad/sim/vehicle"
	"openroad/sim/world"
)

// The task board and the driving record in the browser game: both are fed
// one snapshot of the player's vehicle per frame.

// taskPlayer snapshots the player's vehicle (nil on foot).
func (s *server) taskPlayer(w *world.World) *tasks.Player {
	if s.walker != nil {
		return nil
	}
	var p *tasks.Player
	w.With(s.player, func(v *vehicle.Vehicle) {
		wheels, contact := 0, 0
		for _, wh := range v.Wheels {
			if wh.Detached {
				continue
			}
			wheels++
			if wh.Contact {
				contact++
			}
		}
		p = &tasks.Player{Vehicle: v.ID, Pos: v.Frame.C, Vel: v.Frame.V, Fwd: v.Frame.Dir(V(1, 0, 0)), Speed: v.Frame.V.Len(),
			Wheels: wheels, Contact: contact, Brake: v.Input.Brake, Resets: v.Resets}
	})
	return p
}

// updateTasks advances the running task and the driving record by the
// simulated time since the last frame, and adds both to the frame.
func (s *server) updateTasks(w *world.World, resp map[string]any) {
	now := w.SimTime()
	dt := now - s.taskT
	s.taskT = now
	if dt < 0 || dt > 1 {
		dt = 0
	}
	pumped := s.pumped
	s.pumped = 0
	p := s.taskPlayer(w)
	if p != nil {
		p.FuelPumped = pumped
	}
	if s.campaign.Active() >= 0 || s.challenges.Active() >= 0 || s.jobs.Active() >= 0 {
		s.tasks.Abort("A mission or challenge started.")
	}
	view, events := s.tasks.Update(tasks.Ctx{Map: s.mapName, Player: p, Dt: dt})
	if view.Active != "" {
		resp["mission"] = view
	}
	if len(events) > 0 { // added to this frame's campaign and secret-mission events
		prev, _ := resp["missionEvents"].([]missions.Event)
		resp["missionEvents"] = append(prev, events...)
	}
	resp["tasks"] = map[string]any{"map": s.mapName, "list": s.tasks.List(w.Env, s.mapName), "active": s.tasks.Active()}

	// The driving record: every frame, then any task completed for the
	// first time.
	sample := career.Sample{Map: s.mapName, OnFoot: p == nil, FuelPumped: pumped, Dt: dt}
	if p != nil {
		sample.Vehicle, sample.Pos, sample.Speed, sample.Wheels, sample.Contact = p.Vehicle, p.Pos, p.Speed, p.Wheels, p.Contact
		w.With(s.player, func(v *vehicle.Vehicle) { sample.Damage = v.Damage.Overall })
	}
	got := s.career.Update(sample)
	for n := s.tasks.TakeCompleted(); n > 0; n-- {
		got = append(got, s.career.TaskCompleted()...)
	}
	for _, d := range got {
		s.newAch = append(s.newAch, achievementJSON(d))
	}
	resp["achievementProgress"] = s.career.Progress()
}

func achievementJSON(d achievements.Definition) map[string]any {
	return map[string]any{"id": d.ID, "name": d.Name, "description": d.Description, "secret": d.Secret}
}
