package main

import (
	"openroad/sim/challenges"
	"openroad/sim/missions"
	"openroad/sim/world"
)

// The challenges in the browser game: starting one puts the player in the
// challenge's vehicle at its start on its map; each frame advances it.

// startChallenge starts challenge i.
func (s *server) startChallenge(i int) {
	if i < 0 || i >= len(challenges.Specs) {
		return
	}
	s.challenges.Abort("You started another challenge.")
	s.campaign.Abort("You started a challenge.")
	s.jobs.Abort("You started a challenge.")
	s.missions.Abort("You started a challenge.")
	s.tasks.Abort("You started a challenge.")
	spec := challenges.Specs[i]
	if s.mapName != spec.Map || s.forest != nil {
		if err := s.loadMap(spec.Map, "sedan"); err != nil {
			s.say(err.Error())
			return
		}
	}
	w := s.w
	pos, yaw := challenges.StartPose(w.Env, i)
	id, err := w.SpawnAt(spec.Vehicle, pos, yaw)
	if err != nil {
		s.say(err.Error())
		return
	}
	s.boardFor(id)
	s.challenges.Begin(i, w, id)
}

// updateChallenges advances the running challenge and adds the challenges
// to the frame.
func (s *server) updateChallenges(w *world.World, resp map[string]any) {
	now := w.SimTime()
	dt := now - s.challT
	s.challT = now
	if dt < 0 || dt > 1 {
		dt = 0
	}
	view, events := s.challenges.Update(challenges.Ctx{World: w, Map: s.mapName, Player: s.player, OnFoot: s.walker != nil, Dt: dt})
	if view.Active != "" {
		resp["mission"] = view
	}
	if len(events) > 0 {
		prev, _ := resp["missionEvents"].([]missions.Event)
		resp["missionEvents"] = append(prev, events...)
	}
	c := map[string]any{"active": s.challenges.Active(), "list": s.challenges.Catalog()}
	if r := s.challenges.LastResult(); r != nil {
		c["result"] = r // repeated every frame: the client shows each one once
	}
	resp["challenges"] = c
}
