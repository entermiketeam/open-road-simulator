package main

import (
	"math"

	"openroad/sim/achievements"
	"openroad/sim/campaign"
	. "openroad/sim/mathx"
	"openroad/sim/missions"
	"openroad/sim/vehicle"
	"openroad/sim/world"
)

// Campaign mode in the browser game: starting and abandoning missions,
// the per-frame update, and keeping locked vehicles out of free roam.

// lockedVehicles lists the vehicles not yet available in free roam.
func (s *server) lockedVehicles() []string {
	out := []string{} // empty, not null: the client replaces its list with it
	for _, id := range vehicle.IDs() {
		if vehicle.LockedFor(id, s.prog.Has) {
			out = append(out, id)
		}
	}
	return out
}

// freeDef is def if it may be driven in free roam, else the sedan.
func (s *server) freeDef(def string) string {
	if vehicle.LockedFor(def, s.prog.Has) {
		return "sedan"
	}
	return def
}

// lockedNotice refuses a locked vehicle (true) with a message.
func (s *server) lockedNotice(def string) bool {
	if !vehicle.LockedFor(def, s.prog.Has) {
		return false
	}
	s.say("🔒 Locked: " + vehicle.LockHint(def) + " to drive it in free roam")
	return true
}

// blockedByCampaign refuses a recovery the running mission forbids.
func (s *server) blockedByCampaign() bool {
	if ok, why := s.campaign.RecoverAllowed(); !ok {
		s.say(why)
		return true
	}
	if ok, why := s.jobs.RecoverAllowed(); !ok {
		s.say(why)
		return true
	}
	return false
}

// startCampaign starts mission i: it loads the mission's map, puts the
// player in the mission's vehicle at its start and hands over to the
// campaign manager.
func (s *server) startCampaign(i int) {
	if i < 0 || i >= len(campaign.Missions) {
		return
	}
	if !s.campaign.Available(i) {
		s.say("🔒 Finish " + campaign.Missions[i-1].Title + " first")
		return
	}
	s.campaign.Abort("You started another mission.")
	s.missions.Abort("You started a campaign mission.")
	s.challenges.Abort("You started a campaign mission.")
	s.jobs.Abort("You started a campaign mission.")
	s.tasks.Abort("You started a campaign mission.")
	spec := campaign.Missions[i]
	if s.mapName != spec.Map || s.forest != nil {
		if err := s.loadMap(spec.Map, "sedan"); err != nil {
			s.say(err.Error())
			return
		}
	}
	w := s.w
	pos, yaw := campaign.StartPose(w.Env, i)
	id, err := w.SpawnAt(spec.Vehicle, pos, yaw)
	if err != nil {
		s.say(err.Error())
		return
	}
	s.boardFor(id)
	if err := s.campaign.Begin(i, w, s.mapName, id); err != nil {
		s.say(err.Error())
	}
}

// boardFor puts the player into vehicle id for a mission; the vehicle
// they were in goes (unless it is parked).
func (s *server) boardFor(id int32) {
	old := s.player
	s.walker = nil
	s.player = id
	if old == id || old == 0 {
		return
	}
	for _, p := range s.parked {
		if p == old {
			return
		}
	}
	s.w.Remove(old)
}

// updateCampaign advances the running campaign mission by the simulated
// time since the last frame and adds its state to the frame.
func (s *server) updateCampaign(w *world.World, resp map[string]any) {
	now := w.SimTime()
	dt := now - s.campT
	s.campT = now
	if dt < 0 || dt > 1 {
		dt = 0
	}
	view, events := s.campaign.Update(campaign.Ctx{World: w, Map: s.mapName, Player: s.player, OnFoot: s.walker != nil, Dt: dt})
	if view.Active != "" {
		resp["mission"] = view // the campaign's objective replaces the secret missions' HUD
	}
	for _, e := range events {
		if e.Kind == "achievement" {
			if d, ok := achievements.Lookup(e.ID); ok {
				s.newAch = append(s.newAch, achievementJSON(d))
			}
			continue
		}
		s.missionEv = append(s.missionEv, e)
	}
	if len(s.missionEv) > 0 { // added to this frame's secret-mission events
		prev, _ := resp["missionEvents"].([]missions.Event)
		resp["missionEvents"] = append(prev, s.missionEv...)
		s.missionEv = nil
	}
	c := map[string]any{"active": s.campaign.Active(), "missions": s.campaign.Catalog(), "summary": s.campaign.Summary(),
		"vehicle": s.campaign.Vehicle()}
	if r := s.campaign.TakeResult(); r != nil && r.Campaign {
		resp["locked"] = s.lockedVehicles() // the Halcyon is free now
	}
	if r := s.campaign.LastResult(); r != nil {
		c["result"] = r // repeated every frame: the client shows each one once
	}
	resp["campaign"] = c
	s.leaveLockedCar(w)
}

// leaveLockedCar takes the player out of a vehicle that is locked in free
// roam once no mission needs it (a mission failed or was abandoned): they
// get the sedan beside it.
func (s *server) leaveLockedCar(w *world.World) {
	if s.walker != nil || s.campaign.Active() >= 0 || s.jobs.Active() >= 0 {
		return
	}
	var pos, left Vec3
	var yaw float64
	locked, name := false, ""
	w.With(s.player, func(v *vehicle.Vehicle) {
		locked, name = vehicle.LockedFor(v.Def.ID, s.prog.Has), v.Def.Name
		pos, left = v.Frame.C, v.Frame.Dir(V(0, 1, 0))
		f := v.Frame.Dir(V(1, 0, 0))
		yaw = math.Atan2(f.Y, f.X)
	})
	if !locked {
		return
	}
	id, err := w.SpawnAt("sedan", pos.Add(left.Scale(3.5)), yaw)
	if err != nil {
		return
	}
	w.Remove(s.player)
	s.say("The " + name + " goes back to its owner until you earn it.")
	s.player = id
}

// lockHints says, for each vehicle locked in free roam, how it is earned.
func lockHints() map[string]string {
	out := map[string]string{}
	for _, id := range vehicle.IDs() {
		if h := vehicle.LockHint(id); h != "" {
			out[id] = h
		}
	}
	return out
}
