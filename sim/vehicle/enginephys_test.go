package vehicle

import (
	"testing"

	. "openroad/sim/mathx"
)

// The engine block is part of the soft body and much stronger than the
// body panels around it, the aluminium head weaker than the iron block,
// and both are brittle: they crack rather than fold.
func TestEngineBlockIsStiff(t *testing.T) {
	d, _ := Lookup("sedan")
	v := New(d, Vec3{}, 0)
	st := BaseStructure(d.Stiffness, d.Strength)
	eb := v.build.Eng
	block := v.Body.Beams[eb.blockBeams[0]]
	head := v.Body.Beams[eb.headBeams[0]]
	corners := 0
	for _, n := range eb.block {
		if v.Body.Nodes[n].Collide {
			corners++
		}
	}
	t.Logf("block yield %.0f kN, head %.0f kN, panel %.0f kN, frame %.0f kN, %d colliding block nodes",
		block.Deform/1000, head.Deform/1000, st.Panel.Deform/1000, st.Frame.Deform/1000, corners)
	if block.Deform < 5*st.Panel.Deform || head.Deform >= block.Deform || corners < 8 {
		t.Fatalf("engine block not a strong colliding casting: block %.0f N, head %.0f N", block.Deform, head.Deform)
	}
	if block.CrushStrain <= 0 || head.CrushStrain <= 0 {
		t.Fatal("engine castings never crack")
	}
}

// Engine damage follows the crash: light knocks leave it alone, a heavy
// frontal impact on a long-hood truck wrecks it, makes it smoke and stops it.
func TestEngineDamageFromCrashes(t *testing.T) {
	v := crash(t, "sedan", 30)
	if v.Damage.Engine > 0.02 {
		t.Fatalf("30 km/h: engine damaged %.2f", v.Damage.Engine)
	}
	if _, k, _ := v.EngineSmoke(); k > 0 {
		t.Fatal("30 km/h: an undamaged engine smokes")
	}
	v = crash(t, "truck_conventional", 75)
	run(v, provingGround(), 2, nil)
	_, k, kind := v.EngineSmoke()
	t.Logf("truck 75 km/h: engine %.2f health %.2f misfire %.2f, smoke %.2f %s", v.Damage.Engine, v.PT.Engine.Health, v.PT.Engine.Misfire, k, kind)
	if v.Damage.Engine < 0.5 || v.PT.Engine.Health > 0.5 || k < 0.2 {
		t.Fatalf("heavy crash: engine %.2f, health %.2f, smoke %.2f", v.Damage.Engine, v.PT.Engine.Health, k)
	}
}

// A healthy engine never smokes, even hot and flat out; the running state
// follows the ignition; a repair clears everything.
func TestEngineStateFollowsCondition(t *testing.T) {
	e := provingGround()
	v := spawn(t, "sedan", V(-120, -85, 0), 0)
	run(v, e, 1, nil)
	if !v.EngineRunning() {
		t.Fatal("a fresh engine is not running")
	}
	v.EngineTemp = 104
	run(v, e, 5, func(float64) { v.Input.Throttle = 1 })
	if _, k, kind := v.EngineSmoke(); k > 0 {
		t.Fatalf("healthy engine smokes (%s %.2f)", kind, k)
	}
	v.KeyOff = true
	run(v, e, 2, nil)
	if v.EngineRunning() {
		t.Fatal("engine still running with the ignition off")
	}
	v.KeyOff = false
	run(v, e, 2, nil)
	if !v.EngineRunning() {
		t.Fatal("engine did not restart")
	}
	// A cracked block: the oil leaks away, the engine smokes blue-grey,
	// wears and finally seizes.
	v.motor.shock = 0.6
	run(v, e, 0.5, nil)
	_, k, kind := v.EngineSmoke()
	oil0 := v.OilLevel()
	run(v, e, 75, func(float64) { v.Input.Throttle = 0.5 })
	t.Logf("cracked block: smoke %s %.2f, oil %.2f -> %.2f, wear %.2f, health %.2f", kind, k, oil0, v.OilLevel(), v.motor.wear, v.PT.Engine.Health)
	if kind != SmokeOil || v.OilLevel() > 0.05 || v.motor.wear < 0.1 || v.PT.Engine.Health > 0.35 {
		t.Fatalf("cracked block: smoke %s, oil %.2f, wear %.2f, health %.2f", kind, v.OilLevel(), v.motor.wear, v.PT.Engine.Health)
	}
	// Run dry long enough, it seizes: no health, never restarts. (A stalled
	// engine is cranked again after 1.5 s, so allow for one restart.)
	v.motor.wear = 0.99
	run(v, e, 5, func(float64) { v.Input.Throttle = 0.5 })
	if v.PT.Engine.Health > 0 || v.EngineRunning() {
		t.Fatalf("a dry, worn-out engine still runs (health %.2f)", v.PT.Engine.Health)
	}
	v.Reset(e, false) // repaired
	run(v, e, 2, nil)
	if _, k, _ := v.EngineSmoke(); k > 0 || v.OilLevel() < 1 || v.Damage.Engine > 0 || !v.EngineRunning() {
		t.Fatalf("repair left engine damage %.2f, oil %.2f, smoke %.2f, running %v", v.Damage.Engine, v.OilLevel(), k, v.EngineRunning())
	}
}

// Fuel use rises with engine load: idling < cruising < flat out.
func TestFuelUseFollowsLoad(t *testing.T) {
	e := provingGround()
	v := spawn(t, "sedan", V(-120, -85, 0), 0)
	run(v, e, 1, nil)
	f := v.Fuel
	run(v, e, 10, nil)
	idle := (f - v.Fuel) / 10
	v.Launch(14)
	f = v.Fuel
	run(v, e, 10, func(float64) { v.Input.Throttle = Clamp((14-v.ForwardSpeed())*0.4+0.1, 0, 1) })
	cruise := (f - v.Fuel) / 10
	v2 := spawn(t, "sedan", V(-120, -85, 0), 0)
	run(v2, e, 1, nil)
	f = v2.Fuel
	run(v2, e, 8, func(float64) { v2.Input.Throttle = 1 })
	full := (f - v2.Fuel) / 8
	t.Logf("L/h: idle %.1f, 50 km/h %.1f, flat out %.1f", idle*3600, cruise*3600, full*3600)
	if !(idle > 0 && cruise > 2*idle && full > 3*cruise) {
		t.Fatal("fuel use does not follow load")
	}
}
