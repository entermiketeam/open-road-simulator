package main

import (
	"math"
	"net/http"

	"openroad/sim/achievements"
	"openroad/sim/aircraft"
	"openroad/sim/forest"
	. "openroad/sim/mathx"
	"openroad/sim/missions"
	"openroad/sim/vehicle"
	"openroad/sim/world"
)

// The flyable aircraft. One plane per map, parked on the map's runway when
// it is called up (P key / menu). The player is either flying it
// (s.flying) or has left it standing where it stopped. The car you came in
// stays where you left it, with the handbrake on.

// flyInput is the pilot's input from the client.
type flyInput struct {
	Throttle, Elevator, Aileron, Rudder, Brake float64
}

// takePlane puts the plane on the runway (or back on it) and the player in
// the cockpit.
func (s *server) takePlane() {
	if s.blockedInForest("plane") {
		return
	}
	if s.campaign.Active() >= 0 || s.challenges.Active() >= 0 || s.jobs.Active() >= 0 {
		s.say("Not during a mission or challenge")
		return
	}
	if s.flying {
		s.say("You're already flying (Enter on the ground to climb out)")
		return
	}
	pos, yaw, ok := aircraft.RunwayFor(s.w.Env)
	if !ok {
		s.say("No runway long enough on this map: try the airstrip on Open World")
		return
	}
	if s.walker == nil {
		s.w.With(s.player, func(v *vehicle.Vehicle) { v.Input = vehicle.Input{Handbrake: 1} })
	}
	s.plane = aircraft.New(s.w.Env, pos, yaw)
	s.walker, s.flying, s.planeT = nil, true, s.w.SimTime()
	s.say("✈ Cleared for take-off: W/S throttle, ↓/↑ nose up/down, A/D roll, Q/E rudder · rotate at 110 km/h")
}

// leavePlane climbs out onto the ground beside the plane (when it is
// stopped, or wrecked).
func (s *server) leavePlane() {
	p := s.plane
	if !p.Crashed && (!p.OnGround || p.Airspeed() > 2) {
		s.say("Land and stop first")
		return
	}
	left := p.Rot.Rotate(V(0, 1, 0))
	f := p.Forward()
	at := p.Pos.Add(V(left.X, left.Y, 0).Scale(3.2)).Sub(V(f.X, f.Y, 0).Scale(0.5))
	at.Z = s.w.Env.Terrain.Height(at.X, at.Y)
	s.walker = &forest.Walker{Pos: at, Yaw: math.Atan2(f.Y, f.X)}
	s.walkT = s.w.SimTime()
	s.flying = false
	p.In = aircraft.Controls{Brake: 1}
	s.say("You climb down from the plane (Enter beside it to fly again)")
}

// boardPlane gets back in from on foot if the plane is in reach.
func (s *server) boardPlane() bool {
	p := s.plane
	if p == nil || s.walker == nil || p.Crashed {
		return false
	}
	if d := p.Pos.Sub(s.walker.Pos); math.Hypot(d.X, d.Y) > 7 {
		return false
	}
	s.walker, s.flying, s.planeT = nil, true, s.w.SimTime()
	s.say("✈ Back in the cockpit")
	return true
}

// planeCommand handles the commands that mean something else in the air.
// It reports whether the command was used up.
func (s *server) planeCommand(cmd string) bool {
	if !s.flying {
		return false
	}
	switch cmd {
	case "enter_exit":
		s.leavePlane()
	case "recover", "respawn", "plane": // back to the runway, repaired
		pos, yaw, _ := aircraft.RunwayFor(s.w.Env)
		s.plane = aircraft.New(s.w.Env, pos, yaw)
		s.planeT = s.w.SimTime()
		s.say("✈ Plane repaired and back at the start of the runway")
	case "map", "campaign_start", "challenge_start", "job_start", "task_start", "teleport":
		s.flying, s.plane = false, nil // these take you back to a car
		return false
	case "lights", "nitro", "ignition", "shift_up", "shift_down", "park", "trailer", "hitch", "seat_dummy", "option":
		s.say("You're flying the plane")
	default:
		return false
	}
	return true
}

// stepPlane flies the plane by the simulated time since the last frame
// (pause and slow motion included) and adds it to the frame.
func (s *server) stepPlane(w *world.World, in *flyInput, resp map[string]any) {
	p := s.plane
	if p == nil {
		return
	}
	now := w.SimTime()
	dt := Clamp(now-s.planeT, 0, 0.25)
	s.planeT = now
	if s.flying && in != nil && !p.Crashed {
		p.In = aircraft.Controls{
			Throttle: Clamp(in.Throttle, 0, 1), Elevator: Clamp(in.Elevator, -1, 1),
			Aileron: Clamp(in.Aileron, -1, 1), Rudder: Clamp(in.Rudder, -1, 1), Brake: Clamp(in.Brake, 0, 1),
		}
	}
	wasCrashed, wasOut := p.Crashed, p.EngineOut
	p.Step(dt, w.Env)
	switch {
	case p.Crashed && !wasCrashed && s.flying:
		s.say("💥 " + p.Why + " · R to put a new plane on the runway, Enter to climb out")
	case p.EngineOut && !wasOut && s.flying:
		s.say("⚠ Engine failure (" + p.Why + "): glide it down")
	}
	// The Aviator achievement: off the ground, up, and back down in one piece.
	alt := p.Altitude(w.Env)
	if alt > 30 && !p.Crashed {
		s.planeFlown = true
	}
	if s.planeFlown && p.OnGround && p.Airspeed() < 2 && !p.Crashed {
		s.planeFlown = false
		if first, _ := s.ach.Unlock(achievements.Aviator.ID); first {
			s.newAch = append(s.newAch, achievementJSON(achievements.Aviator))
		}
	}
	f := p.Forward()
	health := map[string]float64{}
	for i, h := range p.Health {
		if i == aircraft.PartEngineL || i == aircraft.PartEngineR {
			continue // the Skylark has one engine, in the nose
		}
		health[aircraft.PartNames[i]] = math.Round(h*100) / 100
	}
	resp["plane"] = map[string]any{
		"type": p.Type.ID, "pos": f3(p.Pos), "rot": f4(p.Rot), "prop": p.Prop, "flying": s.flying,
		"nodes": p.Nodes(), "vis": p.Visible(),
		"speed": p.Airspeed(), "alt": alt, "vz": p.Vel.Z, "throttle": p.In.Throttle,
		"heading":  math.Mod(math.Atan2(-f.Y, f.X)*180/math.Pi+450, 360), // compass: 0 = +Y (north), clockwise
		"onGround": p.OnGround, "stall": p.Stall, "crashed": p.Crashed, "why": p.Why, "edge": p.Edge < 2,
		"engineOut": p.EngineOut, "fire": p.Fire, "damage": p.Damage(), "health": health,
	}
}

// stepAir runs the map's air traffic and adds it to the frame: cruising
// flights as poses, a stricken one or a wreck as its soft body.
func (s *server) stepAir(w *world.World, resp map[string]any) {
	if s.air == nil {
		return
	}
	now := w.SimTime()
	dt := Clamp(now-s.airT, 0, 0.25)
	s.airT = now
	player, _, ok := s.playerPose()
	switch {
	case s.walker != nil:
		player, ok = s.walker.Pos, true
	case s.flying && s.plane != nil:
		player, ok = s.plane.Pos, true
	}
	if !ok {
		return
	}
	for _, ev := range s.air.Step(dt, w.Env, player) {
		kind, title := "mayday", "MAYDAY"
		if ev.Kind == "crash" {
			kind, title = "aircrash", "PLANE DOWN"
		}
		prev, _ := resp["missionEvents"].([]missions.Event)
		resp["missionEvents"] = append(prev, missions.Event{Kind: kind, Title: title, Text: ev.Text})
	}
	var out []map[string]any
	for _, f := range s.air.Flights {
		fl := map[string]any{"id": f.ID, "type": f.Type.ID, "pos": f3(f.Pos), "rot": f4(f.Rot()), "prop": f.Prop}
		// Every flight is a soft body; its nodes are sent when its shape
		// matters (in trouble, a wreck, or near you), else its pose is enough.
		if p := f.Plane; p != nil && (f.Failure != "" || p.Crashed || math.Hypot(f.Pos.X-player.X, f.Pos.Y-player.Y) < 800) {
			fl["nodes"], fl["vis"] = p.Nodes(), p.Visible()
			fl["fire"], fl["crashed"] = p.Fire || p.EngineOut, p.Crashed
		}
		out = append(out, fl)
	}
	resp["air"] = out
}

// handleAircraft serves the aircraft types' structures for the renderer.
func handleAircraft(rw http.ResponseWriter, _ *http.Request) {
	writeJSON(rw, map[string]aircraft.Topology{
		aircraft.Skylark.ID: aircraft.TopologyOf(aircraft.Skylark),
		aircraft.Heron.ID:   aircraft.TopologyOf(aircraft.Heron),
	})
}
