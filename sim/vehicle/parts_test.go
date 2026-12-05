package vehicle

import (
	"math"
	"testing"

	. "openroad/sim/mathx"
)

// partDrift returns the largest displacement (m) of any bolt-on part node
// from its designed position, measured in the body frame.
func partDrift(v *Vehicle) (float64, string) {
	v.Frame.Update(v.Body)
	inv := v.Frame.Q.Conj()
	worst, which := 0.0, ""
	gate := map[int32]bool{}
	if tb := v.build.Tip; tb != nil {
		for _, n := range tb.gate {
			gate[n] = true
		}
	}
	for i, n := range v.Body.Nodes {
		if !v.build.attached[int32(i)] || n.Disabled {
			continue
		}
		if Part(n.Part) == PartTipper || gate[int32(i)] {
			// A 2 t body resting on the frame (and the gate hanging from it)
			// follows the frame's flex; TestDumpTruckTipper checks it sits flat.
			continue
		}
		local := inv.Rotate(n.Pos.Sub(v.Frame.C)).Add(v.Frame.RestC)
		if d := local.Dist(n.Rest); d > worst {
			worst, which = d, Part(n.Part).String()
		}
	}
	return worst, which
}

func TestPartsStayMounted(t *testing.T) {
	for _, id := range IDs() {
		e := provingGround()
		v := spawn(t, id, V(-130, 0, 0), 0)
		run(v, e, 2, nil)
		if d, p := partDrift(v); d > 0.03 {
			t.Fatalf("%s: %s sags %.3f m when parked", id, p, d)
		}
		v.Launch(14)
		run(v, e, 5, func(float64) { v.Input.Throttle = 0.3 }) // washboard + bumps
		if d, p := partDrift(v); d > 0.06 {
			t.Fatalf("%s: %s moved %.3f m after rough road", id, p, d)
		}
		if v.Body.BrokenCount > 0 {
			t.Fatalf("%s: %d beams broke on a rough road", id, v.Body.BrokenCount)
		}
	}
}

func TestEveryVehicleHasUniqueStyling(t *testing.T) {
	grilles := map[string]string{}
	interiors := map[string]string{}
	for _, id := range IDs() {
		d, _ := Lookup(id)
		v := New(d, Vec3{}, 0)
		tags := map[string]int{}
		for _, dc := range v.build.Decor {
			if dc.T != "" {
				tags[dc.T]++
			}
		}
		need := []string{"steer", "pedal_throttle", "pedal_brake"}
		if !d.Powertrain.Engine.Electric { // EVs use a screen instead of analog gauges
			need = append(need, "needle_rpm", "needle_speed")
		}
		for _, need := range need {
			if tags[need] == 0 {
				t.Fatalf("%s interior lacks %s", id, need)
			}
		}
		// Grille signature: the decor items on the grille's anchor.
		sig := ""
		for _, dc := range v.build.Decor {
			a := v.build.Anchors[dc.A]
			if Part(v.Body.Nodes[a[0]].Part) == PartGrille {
				sig += dc.S
			}
		}
		if sig == "" {
			t.Fatalf("%s has no grille", id)
		}
		if other, dup := grilles[d.Look.Grille]; dup {
			t.Fatalf("%s and %s share a grille design", id, other)
		}
		grilles[d.Look.Grille] = id
		if other, dup := interiors[d.Look.Interior]; dup {
			t.Fatalf("%s and %s share an interior", id, other)
		}
		interiors[d.Look.Interior] = id
		for _, p := range []Part{PartGrille, PartHeadlightL, PartTaillightR, PartMirrorL, PartDoorFL, PartHood, PartTrunk, PartFrontBumper} {
			found := false
			for _, n := range v.Body.Nodes {
				if Part(n.Part) == p {
					found = true
					break
				}
			}
			if !found {
				t.Fatalf("%s is missing part %s", id, p)
			}
		}
	}
	_ = math.Pi
}

// Explicit integration is only stable while the highest vibration
// frequency of the node/beam network satisfies ω·dt < 2. Gershgorin's
// theorem bounds ω² for node i by Σ_j k_ij (1/m_i + 1/√(m_i m_j)).
func TestNodeStiffnessIsStable(t *testing.T) {
	const limit = 9e6 // s⁻²: ω·dt ≤ 1.5 at 2000 Hz
	for _, id := range IDs() {
		d, _ := Lookup(id)
		v := New(d, Vec3{}, 0)
		bound := make([]float64, len(v.Body.Nodes))
		for _, b := range v.Body.Beams {
			ma, mb := v.Body.Nodes[b.A].Mass, v.Body.Nodes[b.B].Mass
			cross := b.K / math.Sqrt(ma*mb)
			bound[b.A] += b.K/ma + cross
			bound[b.B] += b.K/mb + cross
		}
		bad := 0
		for i, n := range v.Body.Nodes {
			if bound[i] > limit {
				if bad < 8 {
					t.Errorf("%s node %d (%s, %.2f kg): ω² bound %.3g", id, i, Part(n.Part), n.Mass, bound[i])
				}
				bad++
			}
		}
	}
}

func TestNoDegenerateBeams(t *testing.T) {
	for _, id := range IDs() {
		d, _ := Lookup(id)
		v := New(d, Vec3{}, 0)
		for i, b := range v.Body.Beams {
			if b.Rest0 < 0.03 {
				t.Errorf("%s beam %d (%s) is only %.3f m long", id, i, Part(b.Part), b.Rest0)
			}
		}
	}
}

// stepPieces simulates detached pieces on their own (as the world does).
func stepPieces(ps []DetachedPiece, seconds float64) {
	e := provingGround()
	for i := 0; i < int(seconds/dt); i++ {
		for _, p := range ps {
			p.Body.ClearForces(gravity)
			p.Body.AccumulateBeams()
			p.Body.Integrate(dt)
			p.Body.CollideStatic(e)
		}
	}
}

func TestHardCrashDetachesParts(t *testing.T) {
	v := crash(t, "sedan", 75)
	ps := v.TakeDetached()
	names := map[string]bool{}
	for _, p := range ps {
		names[p.Name] = true
	}
	t.Logf("detached: %v", names)
	if len(ps) == 0 {
		t.Fatal("a 75 km/h wall impact detached nothing")
	}
	if !names["front_bumper"] && !names["grille"] && !names["headlight_l"] && !names["headlight_r"] {
		t.Fatalf("expected front parts to come off, got %v", names)
	}
	// Detached nodes are gone from the vehicle...
	for _, p := range ps {
		for _, o := range p.Orig {
			if !v.Body.Nodes[o].Disabled {
				t.Fatal("detached node still active in the vehicle")
			}
		}
	}
	// ...and the pieces are independent bodies that fall and come to rest.
	stepPieces(ps, 4)
	for _, p := range ps {
		if !p.Body.Finite() {
			t.Fatalf("%s blew up", p.Name)
		}
		p.Body.UpdateAABB()
		mn, _ := p.Body.AABB()
		if mn.Z < -0.3 || mn.Z > 2.5 || p.Body.AverageVelocity().Len() > 0.5 {
			t.Fatalf("%s did not settle on the ground: minZ %.2f v %.2f", p.Name, mn.Z, p.Body.AverageVelocity().Len())
		}
	}
	// The damaged car keeps simulating stably and can drive.
	run(v, provingGround(), 2, func(float64) { v.Input.Brake = 0 })
	assertFinite(t, v)
	if v.Exploded {
		t.Fatal("vehicle exploded after detaching parts")
	}
}

func TestSideImpactTearsOffDoor(t *testing.T) {
	e := provingGround()
	// Right side, centred on the doors, towards the pole at (110, -30).
	// Whether one exact hit tears a door off is a knife edge (about two
	// hits in three do), so three hits a few centimetres apart are tried.
	var doors []string
	var fr, rr float64
	for _, dx := range []float64{0, -0.05, 0.05} {
		v := spawn(t, "sedan", V(110+dx, -27.2, 0), 0)
		run(v, e, 0.5, nil)
		for i := range v.Body.Nodes {
			v.Body.Nodes[i].Vel = V(0, -22, 0) // 80 km/h
		}
		run(v, e, 2, nil)
		assertFinite(t, v)
		for _, p := range v.TakeDetached() {
			if len(p.Name) > 4 && p.Name[:4] == "door" {
				doors = append(doors, p.Name)
			}
		}
		fr, rr = math.Max(fr, v.Damage.Parts[PartDoorFR]), math.Max(rr, v.Damage.Parts[PartDoorRR])
		if len(doors) > 0 {
			break
		}
	}
	if len(doors) == 0 {
		t.Fatalf("80 km/h side impacts on a pole did not tear off a door (door_fr %.2f door_rr %.2f damage)", fr, rr)
	}
	t.Logf("doors torn off: %v", doors)
}

func TestWheelDetachesAndRolls(t *testing.T) {
	e := provingGround()
	v := spawn(t, "pickup", V(-120, -60, 0), 0)
	run(v, e, 0.5, nil)
	v.Launch(10)
	v.Wheels[0].detachReq = true // as after a destroyed suspension
	run(v, e, 0.1, nil)
	ps := v.TakeDetached()
	if len(ps) != 1 || ps[0].Wheel == nil || ps[0].Name != "wheel_fl" {
		t.Fatalf("expected the front-left wheel to come off, got %+v", ps)
	}
	if !v.Wheels[0].Detached {
		t.Fatal("wheel not marked detached")
	}
	// The free wheel keeps rolling forward on its own.
	x0 := ps[0].Body.CenterOfMass().X
	stepPieces(ps, 1.5)
	if dx := ps[0].Body.CenterOfMass().X - x0; dx < 3 || !ps[0].Body.Finite() {
		t.Fatalf("detached wheel only travelled %.2f m", dx)
	}
	// The car now rests on that corner.
	run(v, e, 3, func(float64) { v.Input.Brake = 1 })
	assertFinite(t, v)
	fl := v.Frame.ToWorld(v.Wheels[0].mountLocal).Z
	fr := v.Frame.ToWorld(v.Wheels[1].mountLocal).Z
	if fl > fr-0.08 {
		t.Fatalf("corner without a wheel should drop: left %.2f right %.2f", fl, fr)
	}
}

func TestDetachmentScalesWithSeverity(t *testing.T) {
	count := func(kmh float64) (int, bool) {
		v := crash(t, "sedan", kmh)
		ps := v.TakeDetached()
		hood := false
		for _, p := range ps {
			hood = hood || p.Name == "hood"
		}
		return len(ps), hood
	}
	n30, hood30 := count(30)
	n80, hood80 := count(80)
	if n30 >= n80 || hood30 || !hood80 {
		t.Fatalf("30 km/h: %d parts (hood %v), 80 km/h: %d parts (hood %v)", n30, hood30, n80, hood80)
	}
	// Normal driving never loses parts.
	v := spawn(t, "suv", V(-130, 0, 0), 0)
	run(v, provingGround(), 0.5, nil)
	v.Launch(16)
	run(v, provingGround(), 6, func(float64) { v.Input.Throttle = 0.4 })
	if ps := v.TakeDetached(); len(ps) > 0 {
		t.Fatalf("rough-road driving detached %s", ps[0].Name)
	}
}
