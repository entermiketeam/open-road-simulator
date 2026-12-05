package powertrain

import (
	"math"

	. "openroad/sim/mathx"
)

// Layout is the drivetrain layout.
type Layout int

const (
	FWD Layout = iota
	RWD
	AWD
)

func (l Layout) String() string { return [...]string{"FWD", "RWD", "AWD"}[l] }

// DiffType selects differential behaviour.
type DiffType int

const (
	Open   DiffType = iota // equal torque, free speed difference
	Locked                 // equal speed
	LSD                    // clutch-type limited slip: preload + torque-sensing lock
)

func (d DiffType) String() string { return [...]string{"open", "locked", "lsd"}[d] }

// DiffSpec configures one differential.
type DiffSpec struct {
	Type      DiffType
	Preload   float64 // N·m of locking torque at zero input
	LockRatio float64 // extra locking torque per N·m of input torque
}

// Spec is the full powertrain description of a vehicle.
type Spec struct {
	Engine       EngineSpec
	Gears        []float64 // forward ratios
	Reverse      float64   // reverse ratio magnitude
	FinalDrive   float64
	ShiftTime    float64 // seconds the clutch is open during a shift
	Automatic    bool    // default transmission mode
	Layout       Layout
	FrontSplit   float64 // AWD: fraction of torque to the front axle
	FrontDiff    DiffSpec
	RearDiff     DiffSpec
	CenterDiff   DiffSpec
	ClutchTorque float64 // clutch / converter torque capacity, N·m
	BrakeFront   float64 // max brake torque per front wheel, N·m
	BrakeRear    float64 // max brake torque per rear wheel, N·m
	Handbrake    float64 // handbrake torque per rear wheel, N·m
}

// Wheel is the driveline view of a wheel. The vehicle fills Omega,
// Inertia, ExtTorque and Resist before Step and reads Omega back.
type Wheel struct {
	Omega      float64
	Inertia    float64
	Axle       int     // 0 = front, 1 = rear
	Side       int     // 0 = left, 1 = right
	ExtTorque  float64 // tire reaction torque etc. (N·m, + accelerates forward)
	Resist     float64 // rolling resistance torque magnitude
	BrakeScale float64 // ABS modulation (1 = full)
	Seized     bool    // wheel bearing destroyed: acts as a full brake
	// Ground is the spin the wheel would have rolling over the ground
	// without slip (rad/s); 0 when unknown. The automatic shifts on it, so
	// wheelspin does not read as road speed.
	Ground float64

	// Outputs.
	DriveTorque float64
	BrakeTorque float64

	weight  float64 // share of driveshaft torque
	accB    float64 // accumulated brake impulse
	brakeMx float64
}

// Inputs are driver controls in 0..1.
type Inputs struct {
	Throttle, Brake, Clutch, Handbrake float64
}

// Powertrain is the runtime state.
type Powertrain struct {
	Spec         *Spec
	Engine       Engine
	Automatic    bool
	AutoClutch   bool
	Gear         int // -1 = reverse, 0 = neutral, 1..n
	ClutchEngage float64
	ClutchTorque float64 // last transmitted torque at the clutch (N·m)
	// Decoupled is how much of the clutch's capacity a damaged bellhousing
	// or gearbox mount loses (0 intact .. 1 no drive at all): a cracked,
	// misaligned bellhousing makes the clutch slip, a torn-off one
	// transmits nothing (set by the vehicle's damage model).
	Decoupled    float64
	Shifting     bool
	Refused      int // downshifts refused because they would over-rev the engine

	lastShaft   float64 // driveshaft speed at the last step (over-rev check)
	shiftTimer  float64
	pendingGear int
	sinceShift  float64
	accClutch   float64
	accDiff     [3]float64
	lockTorque  [3]float64
}

// New creates a powertrain at idle in neutral.
func New(spec *Spec) *Powertrain {
	p := &Powertrain{Spec: spec, Automatic: spec.Automatic, AutoClutch: true}
	p.Engine = Engine{Spec: &spec.Engine, Omega: spec.Engine.IdleRPM * RPMToRad, Health: 1}
	return p
}

// Ratio returns the overall ratio (gear × final drive) for a gear.
func (p *Powertrain) Ratio(g int) float64 {
	s := p.Spec
	switch {
	case g < 0:
		return -s.Reverse * s.FinalDrive
	case g == 0:
		return 0
	}
	return s.Gears[g-1] * s.FinalDrive
}

// NumGears returns the number of forward gears.
func (p *Powertrain) NumGears() int { return len(p.Spec.Gears) }

// RequestGear starts a shift to gear g (clamped to the valid range).
func (p *Powertrain) RequestGear(g int) {
	if g < -1 {
		g = -1
	}
	if g > p.NumGears() {
		g = p.NumGears()
	}
	if g == p.Gear && !p.Shifting {
		return
	}
	// Over-rev protection: a downshift that would spin the engine past its
	// limiter at this road speed is refused (the gearbox stays put), as
	// modern gearboxes do. Engaging first at motorway speed used to drive
	// the engine to tens of thousands of rpm and wreck it.
	if g > 0 && p.lastShaft != 0 && !p.Spec.Engine.Electric {
		if rpm := math.Abs(p.Ratio(g)*p.lastShaft) / RPMToRad; rpm > p.Spec.Engine.LimiterRPM*1.02 && g < p.target() {
			p.Refused++
			return
		}
	}
	p.pendingGear = g
	p.Shifting = true
	p.shiftTimer = p.Spec.ShiftTime
	p.sinceShift = 0
}

// ShiftUp / ShiftDown are sequential shift commands.
func (p *Powertrain) ShiftUp()   { p.RequestGear(p.target() + 1) }
func (p *Powertrain) ShiftDown() { p.RequestGear(p.target() - 1) }

func (p *Powertrain) target() int {
	if p.Shifting {
		return p.pendingGear
	}
	return p.Gear
}

// assignWeights distributes driveshaft torque across wheels by layout.
func (p *Powertrain) assignWeights(w []Wheel) {
	split := [2]float64{}
	switch p.Spec.Layout {
	case FWD:
		split = [2]float64{1, 0}
	case RWD:
		split = [2]float64{0, 1}
	case AWD:
		split = [2]float64{p.Spec.FrontSplit, 1 - p.Spec.FrontSplit}
	}
	var count [2]int
	for i := range w {
		count[w[i].Axle]++
	}
	for i := range w {
		a := w[i].Axle
		w[i].weight = 0
		if count[a] > 0 {
			w[i].weight = split[a] / float64(count[a])
		}
	}
}

// shaftOmega is the driveshaft speed seen at the gearbox output.
func shaftOmega(w []Wheel) float64 {
	s := 0.0
	for i := range w {
		s += w[i].weight * w[i].Omega
	}
	return s
}

// Step advances the powertrain by dt.
func (p *Powertrain) Step(dt float64, w []Wheel, in Inputs) {
	s := p.Spec
	p.assignWeights(w)
	p.sinceShift += dt
	p.lastShaft = shaftOmega(w)

	// --- Gear changes.
	if p.Shifting {
		p.shiftTimer -= dt
		if p.shiftTimer <= s.ShiftTime*0.5 {
			p.Gear = p.pendingGear
		}
		if p.shiftTimer <= 0 {
			p.Shifting = false
		}
	}
	if p.Automatic && !p.Shifting && p.Gear > 0 {
		p.autoShift(w, in.Throttle)
	}

	// --- Clutch engagement.
	ratio := p.Ratio(p.Gear)
	engage := 1.0
	if p.AutoClutch || p.Automatic {
		engage = p.autoClutch(w, ratio, in.Throttle)
	}
	if !p.Automatic {
		engage = math.Min(engage, 1-Clamp(in.Clutch, 0, 1))
	}
	if p.Gear == 0 || p.Shifting {
		engage = 0
	}
	rate := 8.0
	if engage < p.ClutchEngage {
		rate = 30
	}
	p.ClutchEngage = MoveTowards(p.ClutchEngage, engage, rate*dt)

	// --- Engine.
	throttle := Clamp(in.Throttle, 0, 1)
	if p.Shifting && p.Automatic {
		throttle *= 0.3
	}
	p.Engine.step(dt, throttle)

	// --- Free wheel integration with external (tire) torques.
	for i := range w {
		wh := &w[i]
		wh.Omega += wh.ExtTorque / wh.Inertia * dt
		bs := wh.BrakeScale
		if bs == 0 {
			bs = 1
		}
		mx := in.Brake * bs
		if wh.Axle == 0 {
			mx *= s.BrakeFront
		} else {
			mx = mx*s.BrakeRear + in.Handbrake*s.Handbrake
		}
		if wh.Seized {
			mx = 1e5
		}
		wh.brakeMx = (mx + wh.Resist) * dt
		wh.accB = 0
	}

	// --- Constraint solve.
	p.accClutch = 0
	p.accDiff = [3]float64{}
	p.updateLockTorques()
	ie := s.Engine.Inertia
	capC := s.ClutchTorque * p.ClutchEngage * (1 - Clamp(p.Decoupled, 0, 1)) * dt
	// Slipper clutch: if the wheels drag the engine past its limiter (down
	// a hill in a low gear, or landing from a jump), the clutch slips
	// instead of spinning the engine apart.
	if over := p.Engine.RPM() - s.Engine.LimiterRPM*1.08; over > 0 && !s.Engine.Electric {
		capC *= Clamp(1-over/(s.Engine.LimiterRPM*0.1), 0.05, 1)
	}
	coupled := ratio != 0 && capC > 0
	for it := 0; it < 8; it++ {
		if coupled {
			// Clutch: ω_e = ratio · ω_shaft.
			c := p.Engine.Omega - ratio*shaftOmega(w)
			inv := 1 / ie
			for i := range w {
				g := ratio * w[i].weight
				inv += g * g / w[i].Inertia
			}
			lam := c / inv
			old := p.accClutch
			p.accClutch = Clamp(old+lam, -capC, capC)
			lam = p.accClutch - old
			p.Engine.Omega -= lam / ie
			for i := range w {
				w[i].Omega += ratio * w[i].weight * lam / w[i].Inertia
			}
		}
		p.solveDiffs(w, dt)
		// Brakes and rolling resistance: drive ω towards zero.
		for i := range w {
			wh := &w[i]
			if wh.brakeMx <= 0 {
				continue
			}
			lam := -wh.Omega * wh.Inertia
			old := wh.accB
			wh.accB = Clamp(old+lam, -wh.brakeMx, wh.brakeMx)
			wh.Omega += (wh.accB - old) / wh.Inertia
		}
	}
	if p.Engine.Omega < 0 && !s.Engine.Electric {
		p.Engine.Omega = 0
	}
	p.ClutchTorque = p.accClutch / dt
	for i := range w {
		w[i].DriveTorque = ratio * w[i].weight * p.ClutchTorque
		w[i].BrakeTorque = w[i].accB / dt
	}
}

// diffGroups returns wheel indices for the left/right of an axle.
func axleWheels(w []Wheel, axle int) (l, r []int) {
	for i := range w {
		if w[i].Axle == axle {
			if w[i].Side == 0 {
				l = append(l, i)
			} else {
				r = append(r, i)
			}
		}
	}
	return
}

func (p *Powertrain) diffSpec(k int) DiffSpec {
	switch k {
	case 0:
		return p.Spec.FrontDiff
	case 1:
		return p.Spec.RearDiff
	}
	return p.Spec.CenterDiff
}

// updateLockTorques computes each diff's locking torque from the last
// clutch torque (torque-sensing LSD).
func (p *Powertrain) updateLockTorques() {
	in := math.Abs(p.ClutchTorque * p.Ratio(p.Gear))
	share := [3]float64{}
	switch p.Spec.Layout {
	case FWD:
		share = [3]float64{1, 0, 0}
	case RWD:
		share = [3]float64{0, 1, 0}
	case AWD:
		share = [3]float64{p.Spec.FrontSplit, 1 - p.Spec.FrontSplit, 1}
	}
	for k := 0; k < 3; k++ {
		d := p.diffSpec(k)
		switch d.Type {
		case Open:
			p.lockTorque[k] = 0
		case Locked:
			p.lockTorque[k] = math.Inf(1)
		case LSD:
			p.lockTorque[k] = d.Preload + d.LockRatio*in*share[k]
		}
	}
}

func (p *Powertrain) solveDiffs(w []Wheel, dt float64) {
	for axle := 0; axle < 2; axle++ {
		lt := p.lockTorque[axle]
		if lt == 0 || (axle == 0 && p.Spec.Layout == RWD) || (axle == 1 && p.Spec.Layout == FWD) {
			continue
		}
		l, r := axleWheels(w, axle)
		if len(l) == 0 || len(r) == 0 {
			continue
		}
		a, b := &w[l[0]], &w[r[0]]
		c := a.Omega - b.Omega
		mu := c / (1/a.Inertia + 1/b.Inertia)
		old := p.accDiff[axle]
		p.accDiff[axle] = Clamp(old+mu, -lt*dt, lt*dt)
		mu = p.accDiff[axle] - old
		a.Omega -= mu / a.Inertia
		b.Omega += mu / b.Inertia
	}
	if p.Spec.Layout != AWD || p.lockTorque[2] == 0 {
		return
	}
	// Centre diff: mean front speed vs mean rear speed.
	var wf, wr, inv float64
	var nf, nr float64
	for i := range w {
		if w[i].Axle == 0 {
			wf += w[i].Omega
			nf++
		} else {
			wr += w[i].Omega
			nr++
		}
	}
	if nf == 0 || nr == 0 {
		return
	}
	for i := range w {
		k := 1 / nf
		if w[i].Axle == 1 {
			k = 1 / nr
		}
		inv += k * k / w[i].Inertia
	}
	c := wf/nf - wr/nr
	mu := c / inv
	lt := p.lockTorque[2]
	old := p.accDiff[2]
	p.accDiff[2] = Clamp(old+mu, -lt*dt, lt*dt)
	mu = p.accDiff[2] - old
	for i := range w {
		if w[i].Axle == 0 {
			w[i].Omega -= mu / nf / w[i].Inertia
		} else {
			w[i].Omega += mu / nr / w[i].Inertia
		}
	}
}

// autoClutch models a launch clutch / torque converter: it slips at low
// shaft speed and locks once the gearbox input turns faster than idle.
func (p *Powertrain) autoClutch(w []Wheel, ratio, throttle float64) float64 {
	if p.Spec.Engine.Electric {
		return 1 // the motor is permanently coupled to the wheels
	}
	e := &p.Spec.Engine
	shaftRPM := math.Abs(ratio*shaftOmega(w)) / RPMToRad
	rpm := p.Engine.RPM()
	if shaftRPM > e.IdleRPM*1.15 {
		return 1
	}
	launch := Smoothstep(e.IdleRPM+150, e.IdleRPM+1400, rpm)
	if throttle < 0.02 {
		launch = 0
	}
	if p.Automatic {
		launch = math.Max(launch, 0.04) // converter creep
	}
	// Re-engage progressively as the shaft approaches engine speed.
	sync := Smoothstep(e.IdleRPM*0.6, e.IdleRPM*1.15, shaftRPM)
	return math.Max(launch, sync*Smoothstep(0, 0.05, throttle+0.01))
}

// autoShift implements a simple throttle-dependent shift schedule.
func (p *Powertrain) autoShift(w []Wheel, throttle float64) {
	if p.sinceShift < 0.9 {
		return
	}
	e := &p.Spec.Engine
	// Shift on road speed, not on the driven wheels' spin: spinning them up
	// at a launch used to shift into second at walking pace, bog down,
	// shift back, and leave the car without drive through every shift.
	shaft := math.Abs(shaftOmega(w))
	ground, known := 0.0, false
	for i := range w {
		ground += w[i].weight * w[i].Ground
		known = known || w[i].Ground != 0
	}
	if known {
		shaft = math.Min(shaft, math.Abs(ground))
	}
	rpmIn := func(g int) float64 { return math.Abs(p.Ratio(g)) * shaft / RPMToRad }
	up := Lerp(0.50, 0.94, Clamp(throttle, 0, 1)) * e.RedlineRPM
	down := Lerp(0.28, 0.55, Clamp(throttle, 0, 1)) * e.RedlineRPM
	g := p.Gear
	if g < p.NumGears() && rpmIn(g) > up && rpmIn(g+1) > e.IdleRPM*1.3 {
		p.RequestGear(g + 1)
	} else if g > 1 && rpmIn(g) < down && rpmIn(g-1) < e.RedlineRPM*0.88 {
		p.RequestGear(g - 1)
	}
}
