package powertrain

import (
	"math"
	"testing"
)

func testSpec() *Spec {
	return &Spec{
		Engine: EngineSpec{
			IdleRPM: 800, RedlineRPM: 6000, LimiterRPM: 6300, Inertia: 0.2,
			Torque:       []CurvePoint{{1000, 180}, {3000, 250}, {5000, 240}, {6500, 180}},
			FrictionBase: 12, FrictionPerK: 6, ThrottleSpeed: 12,
		},
		Gears: []float64{3.5, 2.1, 1.4, 1.0, 0.8}, Reverse: 3.4, FinalDrive: 3.9,
		ShiftTime: 0.2, Layout: RWD,
		ClutchTorque: 450, BrakeFront: 2000, BrakeRear: 1200, Handbrake: 2500,
	}
}

func wheels() []Wheel {
	return []Wheel{
		{Inertia: 1.2, Axle: 0, Side: 0}, {Inertia: 1.2, Axle: 0, Side: 1},
		{Inertia: 1.2, Axle: 1, Side: 0}, {Inertia: 1.2, Axle: 1, Side: 1},
	}
}

const dt = 0.0005

func TestEngineIdlesAndRevLimits(t *testing.T) {
	p := New(testSpec())
	w := wheels()
	for i := 0; i < 4000; i++ {
		p.Step(dt, w, Inputs{})
	}
	if rpm := p.Engine.RPM(); math.Abs(rpm-800) > 150 {
		t.Fatalf("idle rpm %.0f", rpm)
	}
	maxRPM := 0.0
	for i := 0; i < 6000; i++ {
		p.Step(dt, w, Inputs{Throttle: 1})
		maxRPM = math.Max(maxRPM, p.Engine.RPM())
	}
	if maxRPM < 6200 || maxRPM > 6700 {
		t.Fatalf("limiter peak %.0f rpm", maxRPM)
	}
}

func TestLockedClutchKinematics(t *testing.T) {
	p := New(testSpec())
	p.Automatic = false
	p.Gear = 2
	w := wheels()
	for i := range w {
		w[i].Omega = 30
	}
	p.Engine.Omega = 30 * p.Ratio(2)
	p.ClutchEngage = 1
	for i := 0; i < 2000; i++ {
		p.Step(dt, w, Inputs{Throttle: 0.5})
	}
	shaft := (w[2].Omega + w[3].Omega) / 2
	if d := math.Abs(p.Engine.Omega - p.Ratio(2)*shaft); d > 0.5 {
		t.Fatalf("clutch slipping when it should be locked: %.3f rad/s", d)
	}
	if w[0].Omega != 30 || w[1].Omega != 30 {
		t.Fatal("RWD must not drive front wheels")
	}
	if shaft <= 30 {
		t.Fatal("throttle should accelerate the driven wheels")
	}
}

// A wheel in the air (no tire torque) with an open diff spins up while its
// partner (held back by tire grip) barely moves; a locked diff keeps both
// equal.
func runSplitTraction(d DiffType) (free, grip float64) {
	s := testSpec()
	s.RearDiff = DiffSpec{Type: d, Preload: 350, LockRatio: 0.3}
	p := New(s)
	p.Automatic = false
	p.Gear = 1
	w := wheels()
	for i := 0; i < 2000; i++ {
		// Rear right on grippy ground: strong resisting torque.
		w[3].ExtTorque = -800 * math.Tanh(w[3].Omega)
		p.Step(dt, w, Inputs{Throttle: 1})
	}
	return w[2].Omega, w[3].Omega
}

func TestDifferentials(t *testing.T) {
	f, g := runSplitTraction(Open)
	openDelta, openGrip := f-g, g
	if f < 5*math.Abs(g)+20 {
		t.Fatalf("open diff: free %.1f grip %.1f", f, g)
	}
	f, g = runSplitTraction(Locked)
	if math.Abs(f-g) > 0.5 {
		t.Fatalf("locked diff: free %.1f grip %.1f", f, g)
	}
	fl, gl := runSplitTraction(LSD)
	if !(fl-gl < 0.8*openDelta && gl > openGrip+1) {
		t.Fatalf("lsd: free %.1f grip %.1f", fl, gl)
	}
}

func TestBrakesStopWheel(t *testing.T) {
	p := New(testSpec())
	w := wheels()
	for i := range w {
		w[i].Omega = 50
	}
	for i := 0; i < 400; i++ { // 0.2 s
		p.Step(dt, w, Inputs{Brake: 1})
	}
	for i := range w {
		if w[i].Omega != 0 {
			t.Fatalf("wheel %d still turning %.2f", i, w[i].Omega)
		}
	}
	// Must stop, not reverse.
	for i := 0; i < 400; i++ {
		p.Step(dt, w, Inputs{Brake: 1})
	}
	if w[0].Omega != 0 {
		t.Fatal("brake reversed wheel")
	}
}

// Simulated quarter-vehicle acceleration with the automatic gearbox: the
// transmission must upshift through the gears.
func TestAutomaticUpshifts(t *testing.T) {
	s := testSpec()
	s.Automatic = true
	p := New(s)
	p.RequestGear(1)
	w := wheels()
	r, mass := 0.31, 1300.0
	v := 0.0
	maxGear := 0
	for i := 0; i < 40000; i++ { // 20 s
		// Rigid road coupling: driven wheels roll; force accelerates car.
		f := 0.0
		for k := 2; k < 4; k++ {
			slip := w[k].Omega*r - v
			fx := math.Max(-4000, math.Min(4000, slip*8000))
			w[k].ExtTorque = -fx * r
			f += fx
		}
		for k := 0; k < 2; k++ {
			w[k].Omega = v / r
		}
		v += (f - 0.4*v*v) / mass * dt
		p.Step(dt, w, Inputs{Throttle: 1})
		if p.Gear > maxGear {
			maxGear = p.Gear
		}
	}
	if maxGear < 4 {
		t.Fatalf("only reached gear %d, v=%.1f m/s", maxGear, v)
	}
	if v < 40 {
		t.Fatalf("car too slow after 20 s: %.1f m/s", v)
	}
}

func TestElectricMotorInstantTorque(t *testing.T) {
	s := &Spec{
		Engine: EngineSpec{IdleRPM: 0, RedlineRPM: 16000, LimiterRPM: 16500, Inertia: 0.05, Electric: true,
			Torque: []CurvePoint{{1, 600}, {6000, 600}, {16500, 220}}, FrictionBase: 2, FrictionPerK: 1, ThrottleSpeed: 30},
		Gears: []float64{1}, Reverse: 1, FinalDrive: 9, ShiftTime: 0.05, Automatic: true, Layout: RWD,
		ClutchTorque: 2000, BrakeFront: 2000, BrakeRear: 1500,
	}
	p := New(s)
	p.Gear = 1
	w := wheels()
	// Parked: no creep (no idle controller).
	for i := 0; i < 2000; i++ {
		w[2].ExtTorque, w[3].ExtTorque = 0, 0
		p.Step(dt, w, Inputs{})
	}
	if math.Abs(w[2].Omega) > 0.5 {
		t.Fatalf("electric car crept: %.2f rad/s", w[2].Omega)
	}
	// Full torque immediately from standstill (wheels held by the road).
	for i := 0; i < 200; i++ {
		w[2].ExtTorque, w[3].ExtTorque = -3000*math.Tanh(w[2].Omega), -3000*math.Tanh(w[3].Omega)
		p.Step(dt, w, Inputs{Throttle: 1})
	}
	if p.Engine.Torque < 580 || w[2].DriveTorque < 1500 {
		t.Fatalf("expected full torque at 0 rpm: motor %.0f N·m, wheel %.0f N·m", p.Engine.Torque, w[2].DriveTorque)
	}
}
