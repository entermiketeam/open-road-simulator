package vehicle

import (
	"math"

	"openroad/sim/env"
	. "openroad/sim/mathx"
	pt "openroad/sim/powertrain"
	"openroad/sim/softbody"
)

// Input holds raw driver controls.
type Input struct {
	Throttle  float64 // 0..1
	Brake     float64 // 0..1
	Steer     float64 // -1 (right) .. 1 (left)
	Clutch    float64 // 0..1 (manual mode only)
	Handbrake float64 // 0..1
}

// Ignition is a gameplay override of the engine. The zero value is a
// normal running engine.
type Ignition struct {
	Off     bool    // engine stopped: no combustion, it spins down
	Power   float64 // 0 = normal, else scales available torque (0..1)
	Misfire float64 // minimum misfire roughness (0..1)
}

// Assists are driver aids, all switchable at runtime.
type Assists struct {
	ABS           bool `json:"abs"`
	TCS           bool `json:"tcs"`
	ArcadeReverse bool `json:"arcade_reverse"` // automatic: hold brake at a stop to reverse
	SteerAssist   bool `json:"steer_assist"`   // reduce steering lock at speed
	ESC           bool `json:"esc"`            // stability control: brakes single wheels against a spin or plough
}

// Vehicle is one simulated vehicle.
type Vehicle struct {
	ID      int32
	Def     *Def
	Body    *softbody.Body
	Frame   *softbody.Frame
	Wheels  []*Wheel
	PT      *pt.Powertrain
	Assists Assists
	Input   Input

	build    *BodyBuild
	diffLock bool

	detached     []DetachedPiece
	lastBroken   int
	shockPeak    []float64
	inertiaCache Vec3
	// BoundaryHit is set when the body touches the world boundary barrier.
	BoundaryHit bool
	// Exploded is set if the simulation of this vehicle became non-finite.
	Exploded bool
	// Ignition lets gameplay switch the engine off or weaken it.
	Ignition Ignition
	// KeyOff is the driver's ignition switch (I key): while off the engine
	// cannot run, whatever gameplay allows; switching it on cranks the
	// starter. It survives Reset, like a key left in the off position.
	KeyOff bool
	// Lights is the driver's light switch (headlights, high beams). Each
	// vehicle keeps its own; it survives Reset like the ignition key.
	Lights LightSwitch
	// Fuel in the tank (L), and FuelScale: how fast this vehicle uses it
	// (1 realistic, 0 none: traffic, or fuel turned off in the settings).
	Fuel, FuelScale float64
	FuelRate        float64 // current consumption (L/s, smoothed)
	fuelPeakKW      float64
	ignOff          bool
	// Coupled is set by the world while a trailer is on a truck's hitch;
	// uncoupled, a trailer stands on its jockey wheel with the brake on.
	Coupled bool
	// Resets counts repairs (Reset): gameplay uses it to notice recovery.
	Resets   int
	ptWheels []pt.Wheel
	steer    float64 // rack position -1..1
	reverseT float64 // arcade reverse timer
	absOn    []bool
	tcsCut   float64
	escT     [8]float64 // stability-control brake torque per wheel (N·m)
	escAct   bool
	absAct   bool
	tcsAct   bool
	time     float64
	steps    int

	// Damage-derived state.
	Damage     DamageReport
	coolant    float64
	EngineTemp float64

	// Telemetry helpers.
	Odometer float64
	prevVel  Vec3
	accel    Vec3 // body-frame acceleration (filtered)
	spawnPos Vec3
	spawnYaw float64
	restCOM  Vec3

	// Components removed by the configuration (remove.go).
	removedPart                   [NumParts]bool
	noBattery                     bool // battery removed: no electrics (lights)
	tip                           tipperState
	motor                         motorState     // engine block state (enginephys.go)
	partBeamCount                 [NumParts]float64
	partBeamN                     int // len(Body.Beams) when partBeamCount was taken
	bendBase                      map[int32]Vec3 // settled frame shape (structure.go)
	doorBase                      map[Part][4]float64
	settled                       bool           // bendBase / doorBase are the settled shape
	preBroken                     map[int32]bool // beams broken by removing components (not damage)
	noEngine, noSteer, noRadiator bool
	rough, noSeats                bool
	NoExhaust                     bool // exhaust removed: renderers play it louder
	nitro                         nitroState
	cfgOff                        []int32 // nodes removed by the configuration
}

// New builds a vehicle from a definition at pos (ground level) and yaw.
func New(def *Def, pos Vec3, yaw float64) *Vehicle {
	v := &Vehicle{Def: def, Assists: Assists{ABS: true, TCS: true, ArcadeReverse: true, SteerAssist: true, ESC: true}}
	v.build = buildFor(def)
	v.Body = v.build.Body
	v.applyRemovals()
	for i := range v.Body.Nodes {
		if v.Body.Nodes[i].Disabled {
			v.cfgOff = append(v.cfgOff, int32(i))
		}
	}
	v.Frame = softbody.NewFrame(v.Body, v.build.RefNodes)
	v.restCOM = v.Body.CenterOfMass() // body is still in rest pose here
	v.PT = pt.New(&def.Powertrain)    // starts in neutral
	v.setupWheels()
	v.removeWheels()
	v.place(pos, yaw)
	v.spawnPos, v.spawnYaw = pos, yaw
	v.coolant, v.EngineTemp = 1, 85
	if v.noRadiator {
		v.coolant = 0
	}
	v.Fuel, v.FuelScale = def.Tank(), 1
	if def.Category == CategoryTrailer {
		v.Input.Handbrake = 1 // parked until a truck takes it
	}
	return v
}

func buildFor(def *Def) *BodyBuild {
	unsprung := 2 * (def.Front.WheelMass + def.Rear.WheelMass)
	arch := math.Max(def.Front.Radius, def.Rear.Radius) + 0.1
	sprung := def.Mass - unsprung - removedDecorMass(def) // removed seats, dashboard... take their weight
	bb := BuildBody(def.Shape, BaseStructure(def.Stiffness, def.Strength),
		sprung, def.EngineMass, def.EngineX, arch)
	bb.paint = def.Color
	bb.addParts(def)
	bb.liners(def)
	if def.Tipper != nil {
		bb.buildTipper(def)
	}
	if def.Category != CategoryTrailer {
		bb.interior(def)
		bb.engineBay(def)
	}
	bb.towGear(def)
	bb.finalize(sprung, def.EngineMass)
	return bb
}

func (v *Vehicle) setupWheels() {
	def := v.Def
	// Static axle loads from the sprung centre of mass.
	b := v.Body
	var com Vec3
	m := 0.0
	for i := range b.Nodes {
		if b.Nodes[i].Disabled { // removed components carry nothing
			continue
		}
		com = com.MulAdd(b.Nodes[i].Rest, b.Nodes[i].Mass)
		m += b.Nodes[i].Mass
	}
	com = com.Scale(1 / m)
	wb := def.Shape.Wheelbase
	frontShare := Clamp((com.X+wb/2)/wb, 0.2, 0.8)
	if def.FrontShare > 0 {
		frontShare = def.FrontShare
	}
	g := 9.81
	for axle, ad := range []*AxleDef{&def.Front, &def.Rear} {
		share := frontShare
		x := wb / 2
		if axle == 1 {
			share, x = 1-frontShare, -wb/2
		}
		sprungW := m * g * share / 2
		for side := 0; side < 2; side++ {
			ss := 1.0
			if side == 1 {
				ss = -1
			}
			w := &Wheel{Def: ad, Axle: axle, Side: side, sideSign: ss}
			if lb := v.build.Liner; lb != nil {
				w.liner = lb.nodes[[2]int{axle, side}]
			}
			w.frame = softbody.NewFrame(b, v.build.Clusters[[2]int{axle, side}])
			w.staticLoad = sprungW + ad.WheelMass*g
			w.staticS = ad.StaticFrac * ad.Travel
			w.preload = math.Max(0, sprungW-ad.SpringK*w.staticS)
			designS := w.staticS // the wheel mounts where the factory springs would hold it
			if ad.SpringK <= 0 { // springs removed: the axle sinks onto its bump stops
				w.preload = 0
				x := 0.015 * (math.Sqrt(1+4*sprungW/(ad.BumpStopK*0.03)) - 1)
				w.staticS = math.Min(ad.Travel, ad.Travel-0.03+math.Min(x, 0.03))
			} else if w.preload == 0 {
				w.staticS = sprungW / ad.SpringK
				designS = w.staticS
			}
			tireDefl := w.staticLoad / ad.Tire.VerticalK
			hub := V(x, ss*ad.HalfTrack, ad.Radius-tireDefl)
			if ad.Single { // both halves of a centre wheel on the centreline
				hub.Y = 0
			}
			w.mountLocal = hub.Add(V(0, 0, ad.Travel-designS))
			w.S = w.staticS
			v.Wheels = append(v.Wheels, w)
			v.ptWheels = append(v.ptWheels, pt.Wheel{
				Inertia: 0.5 * ad.WheelMass * ad.Radius * ad.Radius * 0.85,
				Axle:    axle, Side: side,
			})
		}
	}
	v.absOn = make([]bool, len(v.Wheels))
}

// place puts the vehicle at rest at a ground position.
func (v *Vehicle) place(pos Vec3, yaw float64) {
	q := QuatFromYaw(yaw)
	v.Body.Transform(pos.Add(V(0, 0, 0.05)), q)
	v.Frame.Q = q
	v.Frame.Update(v.Body)
	for i, w := range v.Wheels {
		w.frame.Q = q
		w.frame.Update(v.Body)
		w.S, w.SVel, w.VAx, w.Omega = w.staticS, 0, 0, 0
		v.ptWheels[i].Omega = 0
	}
	v.prevVel = Vec3{}
}

// Reset rebuilds the vehicle (fully repaired). If atSpawn is false it is
// placed upright where it currently is, keeping its heading.
func (v *Vehicle) Reset(e *env.Environment, atSpawn bool) {
	v.Resets++
	pos, yaw := v.spawnPos, v.spawnYaw
	if !atSpawn {
		v.Frame.Update(v.Body)
		c := v.Frame.C
		f := v.Frame.Dir(V(1, 0, 0))
		if c.IsFinite() && f.IsFinite() && !v.Exploded {
			pos = c
			yaw = math.Atan2(f.Y, f.X)
			pos = v.clearSpot(e, pos, yaw)
			pos.Z = e.Ground(V(pos.X, pos.Y, pos.Z+50)).Point.Z + 0.3
		}
	}
	id, assists, auto, lock, keyOff, lights := v.ID, v.Assists, v.PT.Automatic, v.diffLock, v.KeyOff, v.Lights
	fuel, fuelScale := v.Fuel, v.FuelScale // recovering is not a free refill
	spawnPos, spawnYaw := v.spawnPos, v.spawnYaw
	*v = *New(v.Def, pos, yaw)
	v.ID, v.Assists = id, assists
	v.Fuel, v.FuelScale = fuel, fuelScale
	v.Lights = lights
	if keyOff { // the key stays off: the repaired car comes back with the engine stopped
		v.KeyOff, v.ignOff = true, true
		v.PT.Engine.Omega = 0
	}
	v.PT.Automatic = auto
	v.SetDiffLock(lock)
	if !atSpawn {
		v.spawnPos, v.spawnYaw = spawnPos, spawnYaw // keep the original spawn
	}
}

// clearSpot finds where a recovered vehicle can stand at heading yaw near
// pos without overlapping a wall, barrier or building: recovering a wreck
// that stopped against a wall used to rebuild the car half inside it, and
// the collision threw it out and damaged it again at once (or on top of
// a wall it had been thrown onto, to fall off). The car's footprint is
// sampled a little above the ground; if anything solid is there or the
// ground under it is not level, the nearest clear spot stepped back, forward or sideways (up to
// 8 m) is used, else pos as before.
func (v *Vehicle) clearSpot(e *env.Environment, pos Vec3, yaw float64) Vec3 {
	sh := v.Def.Shape
	front, rear := sh.Wheelbase/2+sh.FrontOverhang, -(sh.Wheelbase/2 + sh.RearOverhang)
	f, l := V(math.Cos(yaw), math.Sin(yaw), 0), V(-math.Sin(yaw), math.Cos(yaw), 0)
	var buf []softbody.Contact
	blocked := func(c Vec3) bool {
		lo, hi := math.Inf(1), math.Inf(-1)
		for x := rear; x <= front+1e-9; x += (front - rear) / 6 {
			for _, y := range []float64{-sh.HalfWidth, 0, sh.HalfWidth} {
				p := c.Add(f.Scale(x)).Add(l.Scale(y))
				g := e.Ground(V(p.X, p.Y, p.Z+50)).Point.Z
				lo, hi = math.Min(lo, g), math.Max(hi, g)
				for _, h := range []float64{0.35, 0.8, 1.3} {
					if buf = e.SideContacts(V(p.X, p.Y, g+h), 0.15, buf[:0]); len(buf) > 0 {
						return true
					}
				}
			}
		}
		return hi-lo > 0.4 // straddling a ledge (a wreck thrown onto a wall top): it would fall off
	}
	if !blocked(pos) {
		return pos
	}
	for d := 0.5; d <= 8; d += 0.5 {
		for _, dir := range []Vec3{f.Scale(-1), f, l, l.Scale(-1)} {
			if c := pos.Add(dir.Scale(d)); !blocked(c) {
				return c
			}
		}
	}
	return pos
}

// EngineSettling reports whether the engine is still changing state after
// the ignition was switched: spinning with the ignition off, or stopped
// with it on (about to crank). A sleeping vehicle must wake for it.
func (v *Vehicle) EngineSettling() bool {
	off := v.engineOff()
	if off != v.ignOff {
		return true
	}
	rpm := v.PT.Engine.RPM()
	return off && rpm > 1 || !off && v.PT.Engine.Health > 0 && rpm < 0.5*v.Def.Powertrain.Engine.IdleRPM
}

// SetSpawn changes where Reset(atSpawn) returns the vehicle to.
func (v *Vehicle) SetSpawn(pos Vec3, yaw float64) { v.spawnPos, v.spawnYaw = pos, yaw }

// BeginSubstep clears forces and applies gravity. Inter-vehicle contact
// forces are added between BeginSubstep and Substep.
func (v *Vehicle) BeginSubstep(g Vec3) {
	v.Body.ClearForces(g)
}

// Substep advances the vehicle by dt.
func (v *Vehicle) Substep(dt float64, e *env.Environment, g Vec3) {
	b := v.Body
	v.Frame.Update(b)
	for _, w := range v.Wheels {
		w.frame.Update(b)
	}
	b.AccumulateBeams()
	v.panelAero()
	v.engineStep(dt)

	// Aerodynamics: drag on all nodes, downforce through the axles.
	vel := v.Frame.V
	b.ApplyDrag(vel, 0.5*1.225*v.Def.DragArea)
	if la := v.Def.LiftArea; la != 0 {
		down := v.Frame.Dir(V(0, 0, -1)).Scale(0.5 * 1.225 * la * vel.LenSq() / 4)
		for _, w := range v.Wheels {
			w.frame.ApplyForce(b, w.frame.C, down)
		}
	}

	if v.Def.Category == CategoryTrailer {
		v.trailerStep(dt, e)
	}
	v.updateControls(dt)
	v.tipperStep(dt)

	// Wheels and suspension.
	we := &wheelEnv{env: e, body: b, gravity: g, dt: dt}
	for i, w := range v.Wheels {
		partner := v.Wheels[i^1] // wheels are stored as L,R pairs per axle
		w.Omega = v.ptWheels[i].Omega
		ext, res := w.step(we, partner)
		ext += w.linerContact(b) // the tyre against its arch liner
		pw := &v.ptWheels[i]
		pw.ExtTorque, pw.Resist = ext, res
		pw.Ground = w.GroundOmega
		pw.Seized = w.Broken && w.Contact && w.Def.Type == Independent
		pw.BrakeScale = 1
		if v.absOn[i] {
			pw.BrakeScale = 0.25
		}
		if i < len(v.escT) && v.escT[i] > 0 && w.Contact { // stability control brakes this wheel
			pw.Resist += v.escT[i] // acts like extra brake torque on that wheel only
		}
	}

	// Powertrain.
	in := v.effectiveInputs()
	// Gameplay overrides (ignition off, reduced power, extra misfire) act
	// only on this step, so the damage model's engine state is untouched.
	health, misfire := v.PT.Engine.Health, v.PT.Engine.Misfire
	off := v.engineOff()
	if v.ignOff && !off && health > 0 { // starter: crank it back to idle
		idle := v.Def.Powertrain.Engine.IdleRPM * pt.RPMToRad
		v.PT.Engine.Omega = math.Max(v.PT.Engine.Omega, idle)
	}
	v.ignOff = off
	if off {
		v.PT.Engine.Health = 0
	} else if v.Ignition.Power > 0 {
		v.PT.Engine.Health *= v.Ignition.Power
	}
	v.PT.Engine.Misfire = math.Max(math.Max(misfire, v.Ignition.Misfire), v.fuelMisfire())
	if v.rough { // no air intake
		v.PT.Engine.Misfire = math.Max(v.PT.Engine.Misfire, 0.25)
	}
	v.nitroStep(dt, off) // nitro adds engine torque for this step (nitro.go)
	v.PT.Step(dt, v.ptWheels, in)
	v.PT.Engine.Boost = 0
	if !off {
		v.burnFuel(dt)
	} else {
		v.FuelRate = 0
	}
	v.PT.Engine.Health, v.PT.Engine.Misfire = health, misfire
	for i, w := range v.Wheels {
		w.Omega = v.ptWheels[i].Omega
		w.Angle = math.Mod(w.Angle+w.Omega*dt, 2*math.Pi)
	}

	v.applyWater(e, g)
	b.Integrate(dt)
	if _, tags := b.CollideStatic(e); tags&env.TagBoundary != 0 {
		v.BoundaryHit = true
	}
	v.partShock(dt)
	v.engineShock(dt)

	v.time += dt
	v.steps++
	v.Odometer += vel.Len() * dt
	if v.steps%20 == 0 { // 100 Hz bookkeeping
		v.slowUpdate(20 * dt)
	}
}

// updateControls handles steering rate, ABS/TCS and arcade reverse.
func (v *Vehicle) updateControls(dt float64) {
	def := v.Def
	speed := v.Frame.V.Len()
	target := Clamp(v.Input.Steer, -1, 1)
	if v.noSteer || v.Damage.Structure.SteeringLost { // steering wheel removed, or the column torn loose: nothing turns the rack
		target = 0
	}
	if v.Assists.SteerAssist {
		target *= 1 / (1 + speed*speed/900) // ~50% lock at 30 m/s
		// Vehicles that roll over easily also cap the steering angle at the
		// lock that would ask for more than AssistLatG of cornering. The
		// tyres need their slip angle on top of the geometric angle to make
		// that grip, so it is added (without it the cap left a three-wheeler
		// barely turning at town speeds).
		if g := def.AssistLatG; g > 0 && speed > 2 {
			slip := 0.6 * def.Front.Tire.PeakSlipAngle / (1 + speed*speed/100) // most needed at town speeds
			lim := (math.Atan(g*9.81*def.Shape.Wheelbase/(speed*speed)) + slip) / def.MaxSteer
			target = Clamp(target, -lim, lim)
			// Roll-over mitigation: the geometric cap can't know how far
			// the tail steps out, so the cornering actually measured is
			// fed back too, and the lock eased off past the limit.
			if latA := speed * v.Frame.W.Z; math.Abs(latA) > g*9.81 && latA*target > 0 {
				target *= Clamp(g*9.81/math.Abs(latA), 0.25, 1)
			}
			// ... and so is the lean: past 6° of roll towards the outside of
			// the turn, the lock comes off further.
			if roll := math.Asin(Clamp(v.Frame.Dir(V(0, 1, 0)).Z, -1, 1)); roll*target > 0 && math.Abs(roll) > 0.1 {
				target *= Clamp(1-(math.Abs(roll)-0.1)/0.15, 0.1, 1)
			}
		}
	}
	v.steer = MoveTowards(v.steer, target, def.SteerSpeed/def.MaxSteer*dt)
	delta := v.steer * def.MaxSteer * (1 - 0.45*v.Damage.Structure.Rack) // a bent rack loses lock
	// Ackermann geometry: inner wheel steers more.
	wb := def.Shape.Wheelbase
	for _, w := range v.Wheels {
		if !w.Def.Steered {
			continue
		}
		if math.Abs(delta) < 1e-6 {
			w.Steer = 0
			continue
		}
		r := wb / math.Tan(math.Abs(delta))
		inner := (w.sideSign > 0) == (delta > 0)
		ht := w.Def.HalfTrack * def.Ackermann
		if inner {
			r -= ht
		} else {
			r += ht
		}
		w.Steer = Sign(delta) * math.Atan(wb/r)
	}

	// ABS: release a wheel that is locking up.
	braking := v.Input.Brake > 0.05 && v.PT.Gear >= 0
	v.absAct = false
	for i, w := range v.Wheels {
		on := false
		if v.Assists.ABS && braking && w.Contact && speed > 3 {
			s := w.Result.SlipRatio
			if v.absOn[i] {
				on = s < -0.08
			} else {
				on = s < -0.16
			}
		}
		v.absOn[i] = on
		v.absAct = v.absAct || on
	}

	// TCS: cut throttle when driven wheels spin. Pulling away, the slip
	// ratio (divided by a ground speed near zero) reads enormous for any
	// tyre working normally, and TCS cut the throttle by 80 % at every
	// launch; below 5 m/s it now looks at how fast the tyre actually spins
	// over the ground.
	v.tcsAct = false
	if v.Assists.TCS {
		maxSlip := 0.0
		lowSpeed := math.Min(1, math.Max(speed, 1)/5)
		for i, w := range v.Wheels {
			if v.ptWheels[i].DriveTorque != 0 && w.Contact {
				maxSlip = math.Max(maxSlip, w.Result.SlipRatio*lowSpeed)
			}
		}
		// Cut while a driven tyre spins beyond its grip, restore when it
		// grips again (the ramp keeps cutting until the spin stops: at
		// speed a rear-drive car must not hold 30 % wheelspin).
		if maxSlip > 0.18 && speed > 1 {
			v.tcsCut = math.Min(0.8, v.tcsCut+3*dt)
			v.tcsAct = true
		} else {
			v.tcsCut = math.Max(0, v.tcsCut-2*dt)
		}
	} else {
		v.tcsCut = 0
	}

	v.stability(delta, speed)

	// Arcade reverse for the automatic: hold brake at a standstill.
	if v.PT.Automatic && v.Assists.ArcadeReverse && !v.PT.Shifting {
		fwdSpeed := v.Frame.V.Dot(v.Frame.Dir(V(1, 0, 0)))
		stopped := math.Abs(fwdSpeed) < 0.6
		switch {
		case v.PT.Gear >= 1 && stopped && v.Input.Brake > 0.1 && v.Input.Throttle < 0.05:
			v.reverseT += dt
			if v.reverseT > 0.35 {
				v.PT.RequestGear(-1)
				v.reverseT = 0
			}
		case v.PT.Gear == -1 && stopped && v.Input.Throttle > 0.1 && v.Input.Brake < 0.05:
			v.reverseT += dt
			if v.reverseT > 0.35 {
				v.PT.RequestGear(1)
				v.reverseT = 0
			}
		case v.PT.Gear == 0 && v.Input.Throttle > 0.1:
			v.PT.RequestGear(1)
		case v.PT.Gear == 0 && v.Input.Brake > 0.1 && stopped:
			v.reverseT += dt
			if v.reverseT > 0.35 {
				v.PT.RequestGear(-1)
				v.reverseT = 0
			}
		default:
			v.reverseT = 0
		}
	}
}

// effectiveInputs maps driver input to powertrain input (arcade reverse
// swaps pedals in reverse).
func (v *Vehicle) effectiveInputs() pt.Inputs {
	in := pt.Inputs{Throttle: v.Input.Throttle, Brake: v.Input.Brake,
		Clutch: v.Input.Clutch, Handbrake: v.Input.Handbrake}
	if v.PT.Automatic && v.Assists.ArcadeReverse && v.PT.Gear == -1 {
		in.Throttle, in.Brake = v.Input.Brake, v.Input.Throttle
	}
	in.Throttle *= 1 - v.tcsCut
	return in
}

// ShiftUp / ShiftDown are sequential shift commands. In automatic mode
// they select drive/neutral/reverse.
func (v *Vehicle) ShiftUp() {
	if v.PT.Automatic {
		if v.PT.Gear < 1 {
			v.PT.RequestGear(v.PT.Gear + 1)
		}
		return
	}
	v.PT.ShiftUp()
}

func (v *Vehicle) ShiftDown() {
	if v.PT.Automatic {
		if v.PT.Gear > 1 {
			v.PT.RequestGear(0)
		} else if v.PT.Gear > -1 {
			v.PT.RequestGear(v.PT.Gear - 1)
		}
		return
	}
	v.PT.ShiftDown()
}

// SetAutomatic switches transmission mode.
func (v *Vehicle) SetAutomatic(auto bool) { v.PT.Automatic = auto }

// slowUpdate runs damage, temperature and telemetry filters at 100 Hz.
func (v *Vehicle) slowUpdate(dt float64) {
	if !v.Body.Finite() {
		v.Exploded = true
		return
	}
	v.shearFasteners()
	v.splitCheck()
	for i, w := range v.Wheels {
		if w.detachReq && !w.Detached {
			v.detachWheel(i)
		}
	}
	v.Body.UpdateAABB()
	vel := v.Frame.V
	a := vel.Sub(v.prevVel).Scale(1 / dt)
	v.prevVel = vel
	local := v.Frame.Q.Conj().Rotate(a)
	v.accel = v.accel.Lerp(local, 0.15)
	for _, w := range v.Wheels {
		w.measureAlignment(v.Frame)
	}
	v.updateDamage(dt)
}

// ForwardSpeed is the speed along the vehicle's heading (m/s).
func (v *Vehicle) ForwardSpeed() float64 {
	return v.Frame.V.Dot(v.Frame.Dir(V(1, 0, 0)))
}

// Telemetry is a snapshot for UIs.
type Telemetry struct {
	Pos, Vel                 Vec3
	Rot                      Quat
	Speed                    float64 // forward m/s
	RPM, RedlineRPM          float64
	Gear, NumGears           int
	Automatic                bool
	Throttle, Brake, Clutch  float64
	SteerAngle               float64 // rad at the wheels (average front)
	EngineTorque             float64
	EngineHealth, EngineTemp float64
	Coolant                  float64
	Damage                   float64
	LatG, LongG              float64
	ABSActive, TCSActive     bool
	Odometer                 float64
}

// Telemetry returns the current state.
func (v *Vehicle) Telemetry() Telemetry {
	t := Telemetry{
		Pos: v.Body.CenterOfMass(), Vel: v.Frame.V, Rot: v.Frame.Q,
		Speed: v.ForwardSpeed(), RPM: v.PT.Engine.RPM(), RedlineRPM: v.Def.Powertrain.Engine.RedlineRPM,
		Gear: v.PT.Gear, NumGears: v.PT.NumGears(), Automatic: v.PT.Automatic,
		Throttle: v.PT.Engine.Throttle, Brake: v.Input.Brake, Clutch: 1 - v.PT.ClutchEngage,
		EngineTorque: v.PT.Engine.Torque, EngineHealth: v.PT.Engine.Health,
		EngineTemp: v.EngineTemp, Coolant: v.coolant, Damage: v.Damage.Overall,
		LatG: v.accel.Y / 9.81, LongG: v.accel.X / 9.81,
		ABSActive: v.absAct, TCSActive: v.tcsAct, Odometer: v.Odometer,
	}
	n := 0.0
	for _, w := range v.Wheels {
		if w.Def.Steered {
			t.SteerAngle += w.Steer
			n++
		}
	}
	if n > 0 {
		t.SteerAngle /= n
	}
	return t
}

// SkinMesh exposes the render mesh topology.
func (v *Vehicle) SkinMesh() []softbody.Tri { return v.Body.Tris }

// Launch gives the whole vehicle a forward speed (m/s) with rolling wheels.
// Used by tests and scenario tools.
func (v *Vehicle) Launch(speed float64) {
	v.Frame.Update(v.Body)
	vel := v.Frame.Dir(V(1, 0, 0)).Scale(speed)
	for i := range v.Body.Nodes {
		v.Body.Nodes[i].Vel = vel
	}
	for i, w := range v.Wheels {
		w.VAx = vel.Dot(w.frame.Dir(V(0, 0, 1)))
		v.ptWheels[i].Omega = speed / w.Def.Radius
	}
	v.Frame.Update(v.Body)
	if v.PT.Automatic && v.PT.Gear <= 0 {
		v.PT.Gear = 1
	}
	if r := v.PT.Ratio(v.PT.Gear); r != 0 {
		e := &v.Def.Powertrain.Engine
		v.PT.Engine.Omega = Clamp(math.Abs(r*speed/v.Def.Rear.Radius), e.IdleRPM*pt.RPMToRad, e.RedlineRPM*pt.RPMToRad)
		v.PT.ClutchEngage = 1
	}
}
