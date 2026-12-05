package vehicle

import (
	"math"
	"testing"

	"openroad/sim/env"
	. "openroad/sim/mathx"
)

// Engine deformation: the engine's castings and fittings are soft-body
// components (enginephys.go) whose decor deforms with them (Lattice).
// These tests drive every combustion vehicle into things from several
// directions and check that the engine really bends, breaks and moves,
// that light knocks leave it alone, and that what breaks has its effect.

// engineCentre is the rest centre of the engine block.
func engineCentre(v *Vehicle) Vec3 {
	var c Vec3
	for _, n := range v.build.Eng.block {
		c = c.Add(v.Body.Nodes[n].Rest.Scale(1.0 / 8))
	}
	return c
}

// sidePole drives a vehicle sideways (right side first) into the crash
// zone's pole, centred on its engine.
func sidePole(t *testing.T, id string, kmh float64) *Vehicle {
	d, _ := Lookup(id)
	c := engineCentre(New(d, Vec3{}, 0))
	e := provingGround()
	v := New(d, V(110-0.15-2.7, -30-c.X, 0), math.Pi/2)
	run(v, e, 0.5, nil)
	for i := range v.Body.Nodes {
		v.Body.Nodes[i].Vel = V(kmh/3.6, 0, 0)
	}
	run(v, e, 2, nil)
	assertFinite(t, v)
	return v
}

// latticeMotion is how far the engine decor is deformed: the largest
// distance between a cage node and where its item's rigid motion alone
// would put it, as the renderer draws it (only whole cages on parts still
// on the vehicle, at most 0.3 m).
func latticeMotion(v *Vehicle) float64 {
	b := v.Body
	bb := v.build
	frame := func(p0, p1, p2 Vec3) (Vec3, [3]Vec3) {
		e1 := p1.Sub(p0).Norm()
		e3 := e1.Cross(p2.Sub(p0)).Norm()
		return p0, [3]Vec3{e1, e3.Cross(e1), e3}
	}
	worst := 0.0
	for _, dc := range bb.Decor {
		if dc.L == 0 {
			continue
		}
		a := bb.Anchors[dc.A]
		lat := bb.Lattices[dc.L-1].N
		whole := true
		for _, n := range append(append([]int32{}, a[:]...), lat[:]...) {
			whole = whole && !b.Nodes[n].Disabled
		}
		if !whole {
			continue
		}
		ro, rb := frame(b.Nodes[a[0]].Rest, b.Nodes[a[1]].Rest, b.Nodes[a[2]].Rest)
		co, cb := frame(b.Nodes[a[0]].Pos, b.Nodes[a[1]].Pos, b.Nodes[a[2]].Pos)
		for _, n := range lat {
			d := b.Nodes[n].Rest.Sub(ro)
			p := co.Add(cb[0].Scale(d.Dot(rb[0]))).Add(cb[1].Scale(d.Dot(rb[1]))).Add(cb[2].Scale(d.Dot(rb[2])))
			worst = math.Max(worst, math.Min(0.3, b.Nodes[n].Pos.Dist(p)))
		}
	}
	return worst
}

// Every combustion vehicle, existing or added later, gets the whole
// engine: every component, its deformation cages and decor drawn on them.
// A vehicle defined from scratch (a copy with a new engine) gets it too.
func TestEveryEngineIsDeformable(t *testing.T) {
	check := func(id string, v *Vehicle) {
		eb := v.build.Eng
		if eb == nil {
			t.Fatalf("%s: no physical engine", id)
		}
		cages := map[int]bool{}
		for _, dc := range v.build.Decor {
			if dc.L > 0 {
				cages[dc.L-1] = true
			}
		}
		// block, pan, intake, accessory drive and gearbox, plus a head and
		// an exhaust manifold per bank (the gearbox of a longitudinal engine
		// is hidden in the tunnel: no decor).
		if len(cages) < 6 {
			t.Errorf("%s: only %d engine components are drawn deformable", id, len(cages))
		}
		for _, l := range v.build.Lattices {
			seen := map[int32]bool{}
			for _, n := range l.N {
				if seen[n] || !engineComponent(Part(v.Body.Nodes[n].Part)) {
					t.Fatalf("%s: malformed cage %v", id, l.N)
				}
				seen[n] = true
			}
		}
		if m := latticeMotion(v); m > 1e-9 {
			t.Fatalf("%s: engine decor deformed at rest (%.3g m)", id, m)
		}
	}
	for _, id := range combustion() {
		d, _ := Lookup(id)
		check(id, New(d, Vec3{}, 0))
	}
	// A new vehicle: an existing body with a different engine and mass.
	d, _ := Lookup("hatchback")
	nd := *d
	nd.ID, nd.Name = "test_new_car", "Test Car"
	nd.Powertrain.Engine.Name = "4.2 L V8"
	nd.EngineMass = 210
	v := New(&nd, Vec3{}, 0)
	if v.build.Eng.style != "v8" || len(v.build.Eng.heads) != 2 {
		t.Fatalf("new vehicle: engine %q with %d heads", v.build.Eng.style, len(v.build.Eng.heads))
	}
	check(nd.ID, v)
}

// The hardest hit toward each vehicle's engine (frontal for an engine in
// front, rear for one behind the cabin, and a side pole into the bay)
// bends its castings, wrecks components and shows on the decor; a light
// knock leaves the engine of a car alone.
func TestEngineDeformsInEveryVehicle(t *testing.T) {
	if testing.Short() {
		t.Skip("crashes every vehicle")
	}
	for _, id := range combustion() {
		t.Run(id, func(t *testing.T) {
			t.Parallel()
			d, _ := Lookup(id)
			var deform, damage, shown, light float64
			how := ""
			heavy := func(v *Vehicle, kind string) {
				ep := v.Damage.EngineParts
				if ep.Deform > deform {
					deform, how = ep.Deform, kind
				}
				damage = math.Max(damage, v.Damage.Engine)
				shown = math.Max(shown, latticeMotion(v))
			}
			rear := d.EngineX < 0
			if rear {
				heavy(crashFrom(t, id, 70, true), "rear 70")
			} else {
				heavy(crashFrom(t, id, 90, false), "frontal 90")
			}
			heavy(sidePole(t, id, 80), "side pole 80")
			if d.Mass < 3000 { // trucks and buses carry far more energy at the same speed
				light = crashFrom(t, id, 25, rear).Damage.Engine
			}
			t.Logf("%-18s worst %s: castings bent %.1f cm, engine damage %.2f, decor deformed %.1f cm; 25 km/h: %.2f",
				id, how, deform*100, damage, shown*100, light)
			if deform < 0.005 || damage < 0.3 || shown < 0.02 {
				t.Errorf("heavy crashes leave the engine nearly intact (bent %.3f m, damage %.2f, decor %.3f m)", deform, damage, shown)
			}
			if light > 0.15 {
				t.Errorf("a 25 km/h knock damages the engine %.2f", light)
			}
		})
	}
}

// Where the engine is hit decides what breaks: a side hit bends the
// block's side and its fittings but not the radiator, a load crushing the
// hood bends the heads and blows the gasket but leaves the pan alone, and
// a hit from below dents the pan but leaves the head alone.
func TestEngineDamageByDirection(t *testing.T) {
	v := sidePole(t, "sedan", 80)
	ep := v.Damage.EngineParts
	t.Logf("sedan side pole 80: %+v", ep)
	if ep.Block < 0.1 || ep.Deform < 0.01 || ep.Radiator > 0.05 {
		t.Errorf("side: block %.2f, bent %.3f m, radiator %.2f", ep.Block, ep.Deform, ep.Radiator)
	}

	d, _ := Lookup("sedan")
	probe := New(d, Vec3{}, 0)
	hood, x0, x1 := 0.0, math.Inf(1), math.Inf(-1)
	for _, n := range probe.build.HoodNodes {
		p := probe.Body.Nodes[n].Rest
		hood, x0, x1 = math.Max(hood, p.Z), math.Min(x0, p.X), math.Max(x1, p.X)
	}
	e := env.ProvingGround()
	pos := V(-120, -70, 0)
	gz := e.Ground(pos.Add(V(0, 0, 3))).Point.Z
	// A narrow beam over the hood; the car is thrown up into it (as if the
	// beam fell onto the hood).
	e.AddBox(V(pos.X+(x0+x1)/2, pos.Y, gz+2.6), V((x1-x0)/2, 0.3, 0.5), QuatIdent, env.Concrete, 0)
	e.Finalize()
	v = New(d, pos.Add(V(0, 0, gz+2.1-0.15-hood)), 0)
	for i := range v.Body.Nodes {
		v.Body.Nodes[i].Vel = V(0, 0, 9)
	}
	run(v, e, 1, nil)
	ep = v.Damage.EngineParts
	t.Logf("sedan hood crushed from above: %+v", ep)
	if ep.Head < 0.05 || ep.Gasket < 0.5 || ep.OilPan > 0.02 || !(v.PT.Engine.Misfire > 0.3) {
		t.Errorf("top: head %.2f, gasket %.2f, pan %.2f, misfire %.2f", ep.Head, ep.Gasket, ep.OilPan, v.PT.Engine.Misfire)
	}

	// From below, a rock taller than the clearance under the pan.
	pan := math.Inf(1)
	for _, n := range probe.build.Eng.pan {
		pan = math.Min(pan, probe.Body.Nodes[n].Rest.Z)
	}
	c := engineCentre(probe)
	e = env.ProvingGround()
	pos = V(-120, -85, 0)
	gz = e.Ground(pos.Add(V(0, 0, 3))).Point.Z
	e.AddBox(V(pos.X, pos.Y, gz+(pan+0.03)/2), V(0.25, 0.3, (pan+0.03)/2), QuatIdent, env.Concrete, 0)
	e.Finalize()
	v = New(d, V(pos.X-c.X, pos.Y-c.Y, gz+0.25), 0)
	for i := range v.Body.Nodes {
		v.Body.Nodes[i].Vel = V(0, 0, -5)
	}
	run(v, e, 1.5, nil)
	ep = v.Damage.EngineParts
	t.Logf("sedan landing on a rock: %+v", ep)
	if ep.OilPan < 0.1 || ep.Head > 0.02 || ep.Gasket > 0.02 {
		t.Errorf("bottom: pan %.2f, head %.2f, gasket %.2f", ep.OilPan, ep.Head, ep.Gasket)
	}
}

// Each new component's damage has its consequence: torn hoses or a thrown
// belt overheat the engine, a torn-off bellhousing drives nothing, a torn
// exhaust manifold costs a little power, and an engine wrecked in a heavy
// crash stops and cannot be restarted.
func TestEngineFittingConsequences(t *testing.T) {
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

	// Coolant hoses torn: the coolant pours out and the engine overheats.
	v := fresh()
	if len(v.build.Eng.hoseBeams) == 0 {
		t.Fatal("sedan: no coolant hoses")
	}
	breakAll(v, v.build.Eng.hoseBeams)
	c0 := v.coolant
	run(v, e, 40, func(float64) { v.Input.Throttle = 0.7 })
	t.Logf("hoses torn: cooling %.2f, coolant %.2f -> %.2f, temp %.0f, health %.2f", v.Damage.EngineParts.Cooling, c0, v.coolant, v.EngineTemp, v.PT.Engine.Health)
	if v.Damage.EngineParts.Cooling < 0.9 || v.coolant > c0-0.3 || v.EngineTemp < 110 {
		t.Errorf("torn hoses: cooling %.2f, coolant %.2f, temp %.0f", v.Damage.EngineParts.Cooling, v.coolant, v.EngineTemp)
	}

	// Belt drive torn off its brackets: no water pump.
	v = fresh()
	breakAll(v, v.build.Eng.bracketBeams)
	run(v, e, 40, func(float64) { v.Input.Throttle = 0.7 })
	ep := v.Damage.EngineParts
	t.Logf("belt drive torn off: drive %.2f belt off %v, temp %.0f", ep.Drive, ep.BeltOff, v.EngineTemp)
	if !ep.BeltOff || ep.Cooling < 0.8 || v.EngineTemp < 110 {
		t.Errorf("belt drive: belt off %v, cooling %.2f, temp %.0f", ep.BeltOff, ep.Cooling, v.EngineTemp)
	}

	// Bellhousing torn off the block: the engine revs, the car goes nowhere.
	v = fresh()
	breakAll(v, v.build.Eng.bellBeams)
	run(v, e, 6, func(float64) { v.Input.Throttle = 1 })
	t.Logf("bellhousing torn off: decoupled %.2f, speed %.1f m/s, rpm %.0f", v.Damage.EngineParts.Decoupled, v.Frame.V.Len(), v.PT.Engine.RPM())
	if v.Damage.EngineParts.Decoupled < 1 || v.Frame.V.Len() > 0.5 {
		t.Errorf("no drive: decoupled %.2f, speed %.2f m/s", v.Damage.EngineParts.Decoupled, v.Frame.V.Len())
	}

	// Exhaust manifold off its studs: a little power, no more.
	v = fresh()
	breakAll(v, v.build.Eng.studBeams)
	run(v, e, 1, nil)
	t.Logf("exhaust off: exhaust %.2f, health %.2f", v.Damage.EngineParts.Exhaust, v.PT.Engine.Health)
	if v.Damage.EngineParts.Exhaust < 0.9 || v.PT.Engine.Health > 0.95 || v.PT.Engine.Health < 0.7 {
		t.Errorf("exhaust: %.2f, health %.2f", v.Damage.EngineParts.Exhaust, v.PT.Engine.Health)
	}

	// A heavy crash wrecks the engine: it stops and stays stopped.
	v = crash(t, "truck_conventional", 60)
	run(v, provingGround(), 1, nil)
	running := false
	run(v, provingGround(), 4, func(float64) {
		v.Input.Throttle = 0.5
		running = running || v.EngineRunning()
	})
	t.Logf("truck 60 km/h: engine %.2f, health %.2f, bent %.1f cm, running %v", v.Damage.Engine, v.PT.Engine.Health, v.Damage.EngineParts.Deform*100, running)
	if v.PT.Engine.Health > 0 || running {
		t.Errorf("wrecked engine: health %.2f, running %v", v.PT.Engine.Health, running)
	}
}
