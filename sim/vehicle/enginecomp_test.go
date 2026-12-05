package vehicle

import (
	"fmt"
	"math"
	"testing"

	"openroad/sim/env"
	. "openroad/sim/mathx"
)

// combustion lists the vehicles with an engine bay (not electric, not trailers).
func combustion() []string {
	var out []string
	for _, id := range IDs() {
		d, _ := Lookup(id)
		if d.Category != CategoryTrailer && !d.Powertrain.Engine.Electric {
			out = append(out, id)
		}
	}
	return out
}

// Every combustion vehicle's engine is built from separate physical
// components sized to its own engine: a block, one head per bank, an oil
// pan below and an intake, with the engine's mass spread over them.
func TestEngineComponentsEveryVehicle(t *testing.T) {
	sizes := map[string]bool{}
	for _, id := range combustion() {
		d, _ := Lookup(id)
		v := New(d, Vec3{}, 0)
		eb := v.build.Eng
		if eb == nil {
			t.Fatalf("%s: no physical engine", id)
		}
		b := v.Body
		banks := 1
		if eb.style == "v8" || eb.style == "v6tt" {
			banks = 2
		}
		if len(eb.block) != 8 || len(eb.heads) != banks || len(eb.pan) != 4 || len(eb.intake) != 4 || len(v.build.RadCore) != 4 ||
			len(eb.exhaust) != banks || len(eb.acc) != 4 || len(eb.gearbox) != 4 {
			t.Fatalf("%s (%s): block %d heads %d pan %d intake %d exhaust %d accessories %d gearbox %d radiator core %d", id, eb.style,
				len(eb.block), len(eb.heads), len(eb.pan), len(eb.intake), len(eb.exhaust), len(eb.acc), len(eb.gearbox), len(v.build.RadCore))
		}
		for _, hn := range eb.heads {
			if len(hn) != 8 {
				t.Fatalf("%s: head with %d nodes", id, len(hn))
			}
		}
		if len(eb.headBeams) == 0 || len(eb.gasketBeams) == 0 || len(eb.panBeams) == 0 || len(eb.flangeBeams) == 0 || len(eb.intakeBeams) == 0 ||
			len(eb.exhaustBeams) == 0 || len(eb.studBeams) == 0 || len(eb.accBeams) == 0 || len(eb.bracketBeams) == 0 ||
			len(eb.gearboxBeams) == 0 || len(eb.bellBeams) == 0 {
			t.Fatalf("%s: a component has no beams", id)
		}
		mass, lowest, panZ := 0.0, math.Inf(1), math.Inf(1)
		for i, n := range b.Nodes {
			if !engineComponent(Part(n.Part)) {
				continue
			}
			mass += n.Mass
			if Part(n.Part) == PartOilPan {
				panZ = math.Min(panZ, n.Rest.Z)
			} else {
				lowest = math.Min(lowest, b.Nodes[i].Rest.Z)
			}
		}
		if math.Abs(mass-d.EngineMass) > 0.01*d.EngineMass {
			t.Errorf("%s: engine components weigh %.1f kg, engine is %.1f kg", id, mass, d.EngineMass)
		}
		if panZ >= lowest || panZ < 0.08 {
			t.Errorf("%s: oil pan at %.2f m (rest of the engine from %.2f m)", id, panZ, lowest)
		}
		x0, x1 := math.Inf(1), math.Inf(-1)
		for _, n := range eb.block {
			x0, x1 = math.Min(x0, b.Nodes[n].Rest.X), math.Max(x1, b.Nodes[n].Rest.X)
		}
		sizes[fmt.Sprintf("%s %.2f", eb.style, x1-x0)] = true
	}
	if len(sizes) < 5 {
		t.Fatalf("engines are not individual: only %d distinct layouts %v", len(sizes), sizes)
	}
}

// Damage follows where the engine is hit: a frontal crash wrecks the
// radiator first and leaves the oil pan alone at moderate speed; landing
// the underbody on a concrete block dents the pan and nothing else.
func TestEngineDamageFollowsImpact(t *testing.T) {
	v := crash(t, "pickup", 60)
	run(v, provingGround(), 1, nil)
	ep := v.Damage.EngineParts
	t.Logf("pickup 60 km/h: %+v", ep)
	if ep.Radiator < 0.3 || ep.OilPan > 0.05 || ep.Head > 0.05 || ep.Radiator < ep.Block {
		t.Fatalf("frontal: radiator %.2f, pan %.2f, head %.2f, block %.2f", ep.Radiator, ep.OilPan, ep.Head, ep.Block)
	}

	d, _ := Lookup("sedan")
	probe := New(d, Vec3{}, 0)
	pan := probe.Body.Nodes[probe.build.Eng.pan[0]].Rest
	e := env.ProvingGround()
	pos := V(-120, -85, 0)
	gz := e.Ground(pos.Add(V(0, 0, 3))).Point.Z
	e.AddBox(V(pos.X+pan.X-0.1, pos.Y, gz+pan.Z*0.5), V(0.2, 0.25, pan.Z*0.5+0.03), QuatIdent, env.Concrete, 0)
	e.Finalize()
	v = New(d, pos.Add(V(0, 0, gz+0.6)), 0)
	run(v, e, 2, nil)
	ep = v.Damage.EngineParts
	t.Logf("sedan dropped onto a block: %+v", ep)
	if ep.OilPan < 0.05 || ep.Radiator > 0.02 || ep.Head > 0.02 || ep.Intake > 0.02 || ep.Gasket > 0.02 {
		t.Fatalf("underbody: pan %.2f, radiator %.2f, head %.2f, intake %.2f, gasket %.2f", ep.OilPan, ep.Radiator, ep.Head, ep.Intake, ep.Gasket)
	}
}

// Each component's damage has its own consequence: a torn-off pan drains
// the oil in seconds, a blown head gasket costs compression (misfire and
// power) and coolant (steam, heat), a broken intake costs power.
func TestEngineComponentConsequences(t *testing.T) {
	e := provingGround()
	fresh := func() *Vehicle {
		v := spawn(t, "sedan", V(-120, -85, 0), 0)
		run(v, e, 1, nil)
		return v
	}
	breakAll := func(v *Vehicle, ids []int32) {
		for _, id := range ids {
			v.Body.Beams[id].Broken = true
		}
	}

	v := fresh()
	breakAll(v, v.build.Eng.flangeBeams)
	run(v, e, 8, func(float64) { v.Input.Throttle = 0.3 })
	t.Logf("pan torn off: oil %.2f, %+v", v.OilLevel(), v.Damage.EngineParts)
	if v.OilLevel() > 0.05 {
		t.Fatalf("torn-off oil pan: oil still %.2f after 8 s", v.OilLevel())
	}

	v = fresh()
	breakAll(v, v.build.Eng.gasketBeams[:len(v.build.Eng.gasketBeams)/2])
	c0, t0 := v.coolant, v.EngineTemp
	run(v, e, 20, func(float64) { v.Input.Throttle = 0.6 })
	_, k, kind := v.EngineSmoke()
	ep := v.Damage.EngineParts
	t.Logf("blown gasket: compression %.2f, health %.2f, misfire %.2f, coolant %.2f -> %.2f, temp %.0f -> %.0f, smoke %s %.2f",
		ep.Compression, v.PT.Engine.Health, v.PT.Engine.Misfire, c0, v.coolant, t0, v.EngineTemp, kind, k)
	if ep.Compression < 0.5 || v.PT.Engine.Misfire < 0.4 || v.PT.Engine.Health > 0.8 || v.coolant > c0-0.05 || kind != SmokeSteam {
		t.Fatalf("blown gasket: compression %.2f, misfire %.2f, health %.2f, coolant %.2f, smoke %s", ep.Compression, v.PT.Engine.Misfire, v.PT.Engine.Health, v.coolant, kind)
	}

	v = fresh()
	breakAll(v, v.build.Eng.intakeBeams)
	run(v, e, 1, nil)
	ep = v.Damage.EngineParts
	t.Logf("broken intake: intake %.2f, health %.2f, misfire %.2f", ep.Intake, v.PT.Engine.Health, v.PT.Engine.Misfire)
	if ep.Intake < 0.9 || v.PT.Engine.Health > 0.7 || v.PT.Engine.Misfire < 0.3 {
		t.Fatalf("broken intake: intake %.2f, health %.2f, misfire %.2f", ep.Intake, v.PT.Engine.Health, v.PT.Engine.Misfire)
	}

	// A repair restores every component.
	v.Reset(e, false)
	run(v, e, 1, nil)
	if ep := v.Damage.EngineParts; ep.Intake > 0 || ep.Gasket > 0 || ep.OilPan > 0 || v.PT.Engine.Health < 1 {
		t.Fatalf("repair left engine damage %+v", ep)
	}
}
