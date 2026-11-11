package aircraft

import (
	"fmt"
	"math"
	"math/rand"

	"openroad/sim/env"
	. "openroad/sim/mathx"
)

// Air traffic: now and then an aircraft (a Skylark or a Heron) crosses the
// map high up, each on its own course, height and speed. Every one is a
// full soft-body aircraft (the same airframe and flight physics as the
// player's plane) flown by its crew: an autopilot holds its course, height
// and speed. High in clear air its contact search is skipped, so it costs
// little. Very rarely one of them has a
// real failure (an engine fire, a wing or a tail giving way) as it passes
// near the player: from then on it is a full soft-body aircraft with that
// damage, spiralling down, and it hits the ground somewhere nearby and
// breaks up. Failures are random in kind, place and time, and kept rare:
// at most one in CrashChance of the flights, never two within CrashGap.

// Flight is one aircraft of the traffic.
type Flight struct {
	ID      int
	Type    Type
	Pos     Vec3 // the airframe's origin
	Dir     Vec3 // unit, horizontal
	Speed   float64
	Prop    float64
	Plane   *Plane  // the aircraft: a full soft body from the moment it appears
	Failure string  // what went wrong ("" while cruising)
	Alt     float64 // the height it cruises at
	bank    float64
	fails   bool    // this flight will have a failure near the player
	age     float64 // seconds since the wreck came down (or since spawn)
	down    bool
}

// Rot is the flight's attitude.
func (f *Flight) Rot() Quat { return f.Plane.Rot }

// TrafficEvent is something to tell the player.
type TrafficEvent struct {
	Kind string // mayday | crash
	Text string
	Pos  Vec3
}

// Traffic tuning.
const (
	CrashChance = 18.0  // about one flight in this many has a failure ...
	CrashGap    = 600.0 // ... and never within this many seconds of the last
	maxFlights  = 3
	wreckLife   = 600.0 // a wreck stays this long
)

// Traffic is a map's air traffic.
type Traffic struct {
	Flights   []*Flight
	rng       *rand.Rand
	next      float64 // seconds to the next flight
	sinceFail float64
	ids       int
	Force     bool // tests: the next flight fails
}

// NewTraffic starts a map's traffic.
func NewTraffic(seed int64) *Traffic {
	r := rand.New(rand.NewSource(seed))
	return &Traffic{rng: r, next: 15 + r.Float64()*30, sinceFail: CrashGap * 0.5}
}

// Step advances the traffic; player is where the player is.
func (t *Traffic) Step(dt float64, e *env.Environment, player Vec3) []TrafficEvent {
	var ev []TrafficEvent
	t.sinceFail += dt
	t.next -= dt
	cruising := 0
	for _, f := range t.Flights {
		if f.Failure == "" {
			cruising++
		}
	}
	if t.next <= 0 && cruising < maxFlights {
		t.spawn(e, player)
		t.next = 25 + t.rng.Float64()*50
	}
	minX, minY, maxX, maxY := e.Terrain.Bounds()
	keep := t.Flights[:0]
	for _, f := range t.Flights {
		if f.Failure == "" {
			t.cruise(f, dt, e)
			centre := V((minX+maxX)/2, (minY+maxY)/2, 0)
			leaving := f.Dir.Dot(V(f.Pos.X-centre.X, f.Pos.Y-centre.Y, 0)) > 0
			out := leaving && (f.Pos.X < minX-500 || f.Pos.X > maxX+500 || f.Pos.Y < minY-500 || f.Pos.Y > maxY+500)
			if out {
				continue // gone over the horizon
			}
			inside := f.Pos.X > minX+300 && f.Pos.X < maxX-300 && f.Pos.Y > minY+300 && f.Pos.Y < maxY-300
			if f.fails && inside && math.Hypot(f.Pos.X-player.X, f.Pos.Y-player.Y) < 700 {
				ev = append(ev, t.fail(f, e))
			}
		} else {
			t.fly(f, dt, e)
			if f.Plane.Crashed && !f.down && f.Plane.OnGroundish(e) {
				f.down, f.age = true, 0
				d := math.Hypot(f.Pos.X-player.X, f.Pos.Y-player.Y)
				ev = append(ev, TrafficEvent{Kind: "crash", Pos: f.Pos,
					Text: fmt.Sprintf("The %s came down %.0f m from you", f.Type.Name, d)})
			}
			f.age += dt
			if f.down && f.age > wreckLife {
				continue
			}
		}
		keep = append(keep, f)
	}
	t.Flights = keep
	return ev
}

// roll decides whether a new flight will have a failure: rarely, and
// never soon after the last one.
func (t *Traffic) roll() bool {
	if t.Force {
		return true
	}
	if t.sinceFail > CrashGap && t.rng.Float64() < 1/CrashChance {
		t.sinceFail = 0 // counted from the decision (the failure itself comes later)
		return true
	}
	return false
}

// cruise flies a healthy flight: the crew hold its heading, height and
// speed with the controls, like a pilot would.
func (t *Traffic) cruise(f *Flight, dt float64, e *env.Environment) {
	p := f.Plane
	if !p.Crashed {
		fw := p.Forward()
		herr := math.Remainder(math.Atan2(f.Dir.Y, f.Dir.X)-math.Atan2(fw.Y, fw.X), 2*math.Pi)
		wantBank := -Clamp(herr*1.2, -0.4, 0.4) // + right wing down: turn left for a positive error
		bank := math.Asin(Clamp(p.Rot.Rotate(V(0, 1, 0)).Z, -1, 1))
		pitch := math.Asin(Clamp(fw.Z, -1, 1))
		wantVz := Clamp((f.Alt-p.Pos.Z)*0.08, -4, 4)
		wantPitch := Clamp(0.03+(wantVz-p.Vel.Z)*0.03, -0.2, 0.25)
		p.In.Aileron = Clamp((wantBank-bank)*3-p.W.X*0.6, -1, 1)
		p.In.Elevator = Clamp((wantPitch-pitch)*4+p.W.Y*0.8, -1, 1)
		p.In.Rudder = Clamp(-math.Asin(Clamp(p.Rot.Conj().Rotate(p.Vel).Y/math.Max(p.Airspeed(), 1), -1, 1))*3, -1, 1)
		p.In.Throttle = Clamp(0.6+(f.Speed-p.Airspeed())*0.08, 0.2, 1)
	}
	p.Step(dt, e)
	f.Pos, f.Prop = p.Pos, p.Prop
}

// spawn starts a flight across the map: in at one edge, out at the other,
// through a point not far from the player, high above the ground.
func (t *Traffic) spawn(e *env.Environment, player Vec3) {
	minX, minY, maxX, maxY := e.Terrain.Bounds()
	r := t.rng
	typ := Skylark
	speed := 42 + r.Float64()*8
	if r.Float64() < 0.5 {
		typ, speed = Heron, 85+r.Float64()*20
	}
	// A flight that will be in trouble passes close to the player; the
	// others anywhere within 900 m. From a random direction.
	fails := t.roll()
	spread := 1800.0
	if fails {
		spread = 500
	}
	aim := V(player.X+(r.Float64()-0.5)*spread, player.Y+(r.Float64()-0.5)*spread, 0)
	h := r.Float64() * 2 * math.Pi
	dir := V(math.Cos(h), math.Sin(h), 0)
	start := aim.Sub(dir.Scale(math.Max(maxX-minX, maxY-minY)*0.75 + 400))
	// High above the highest ground along the way.
	top := -math.MaxFloat64
	for s := 0.0; s < 4000; s += 100 {
		p := start.Add(dir.Scale(s))
		if p.X > minX && p.X < maxX && p.Y > minY && p.Y < maxY {
			top = math.Max(top, e.Terrain.Height(p.X, p.Y))
		}
	}
	if top == -math.MaxFloat64 {
		top = 0
	}
	start.Z = top + 250 + r.Float64()*300
	t.ids++
	f := &Flight{ID: t.ids, Type: typ, Pos: start, Dir: dir, Speed: speed, Alt: start.Z}
	f.Plane = NewOf(typ, e, start, h)
	f.Plane.SetState(start, QuatFromYaw(h), dir.Scale(speed))
	f.Plane.NoEdge = true // it flies off the map and away
	f.fails = fails
	t.Force = false
	t.Flights = append(t.Flights, f)
}

// fail turns a cruising flight into a stricken soft-body aircraft.
func (t *Traffic) fail(f *Flight, e *env.Environment) TrafficEvent {
	t.sinceFail = 0
	f.fails = false
	p := f.Plane // the same soft body: the failure is damage to its parts
	r := t.rng
	f.bank = 0.8 + r.Float64()*0.4
	if r.Float64() < 0.5 {
		f.bank = -f.bank
	}
	switch k := r.Intn(3); k {
	case 0: // an engine fire: power lost, the crew can't hold it
		f.Failure = "an engine fire"
		p.EngineOut, p.Fire = true, true
		if f.Type.Twin {
			p.Health[PartEngineL] = 0.2
		} else {
			p.Health[PartEngine] = 0.25
		}
	case 1: // a wing failure: it rolls towards the weak side
		f.Failure = "a wing failure"
		if f.bank > 0 {
			p.Health[PartWingR] = 0.5
		} else {
			p.Health[PartWingL] = 0.5
		}
	default: // a tail failure: pitch control gone
		f.Failure = "a tail failure"
		p.Health[PartTail] = 0.35
		p.Health[PartFin] = 0.4
	}
	return TrafficEvent{Kind: "mayday", Pos: f.Pos,
		Text: fmt.Sprintf("Mayday! A %s overhead has %s", f.Type.Name, f.Failure)}
}

// fly flies a stricken aircraft down: the crew fights it, but it spirals
// in (banked hard, nose down) until it hits the ground.
func (t *Traffic) fly(f *Flight, dt float64, e *env.Environment) {
	p := f.Plane
	if !p.Crashed {
		bank := math.Asin(Clamp(p.Rot.Rotate(V(0, 1, 0)).Z, -1, 1)) // + right wing down
		pitch := math.Asin(Clamp(p.Forward().Z, -1, 1))
		p.In.Aileron = Clamp((f.bank-bank)*2-p.W.X*0.5, -1, 1)
		p.In.Elevator = Clamp((-0.3-pitch)*2+p.W.Y*0.6, -1, 1)
	}
	p.Step(dt, e)
	f.Pos = p.Pos
	f.Prop = p.Prop
	if p.Altitude(e) < 1.5 && !p.Crashed { // down without breaking up: still a wreck
		p.Impact = math.Max(p.Impact, p.Vel.Len())
		p.crash("Crashed")
	}
}

// OnGroundish reports whether a wreck is down on the ground.
func (p *Plane) OnGroundish(e *env.Environment) bool {
	return p.OnGround || p.Altitude(e) < 3
}
