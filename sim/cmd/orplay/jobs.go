package main

import (
	"openroad/sim/jobs"
	"openroad/sim/missions"
	"openroad/sim/world"
)

// The Missions board in the browser game: starting a mission puts the
// player in its vehicle at its start on its map; each frame advances it.

// startJob starts mission i of the board.
func (s *server) startJob(i int) {
	if i < 0 || i >= len(jobs.Missions) {
		return
	}
	if !s.jobs.Available(i) {
		s.say("🔒 Finish " + jobs.Missions[i-1].Title + " first")
		return
	}
	s.jobs.Abort("You started another mission.")
	s.campaign.Abort("You started a mission from the board.")
	s.challenges.Abort("You started a mission.")
	s.missions.Abort("You started a mission.")
	s.tasks.Abort("You started a mission.")
	spec := jobs.Missions[i]
	if s.mapName != spec.Map || s.forest != nil {
		if err := s.loadMap(spec.Map, "sedan"); err != nil {
			s.say(err.Error())
			return
		}
	}
	w := s.w
	rt := jobs.RouteFor(w.Env, i)
	if rt.Err != nil {
		s.say(rt.Err.Error())
		return
	}
	id, err := w.SpawnAt(spec.Vehicle, rt.Start, rt.Yaw)
	if err != nil {
		s.say(err.Error())
		return
	}
	s.boardFor(id)
	if err := s.jobs.Begin(i, w, id); err != nil {
		s.say(err.Error())
	}
}

// updateJobs advances the running mission and adds the board to the frame.
func (s *server) updateJobs(w *world.World, resp map[string]any) {
	now := w.SimTime()
	dt := now - s.jobT
	s.jobT = now
	if dt < 0 || dt > 1 {
		dt = 0
	}
	view, events := s.jobs.Update(jobs.Ctx{World: w, Map: s.mapName, Player: s.player, OnFoot: s.walker != nil, Dt: dt})
	if view.Active != "" {
		resp["mission"] = view
	}
	if len(events) > 0 {
		prev, _ := resp["missionEvents"].([]missions.Event)
		resp["missionEvents"] = append(prev, events...)
	}
	c := map[string]any{"active": s.jobs.Active(), "list": s.jobs.Catalog(), "arden": s.jobs.ArdenDone()}
	if r := s.jobs.LastResult(); r != nil {
		c["result"] = r
	}
	resp["jobs"] = c
}
