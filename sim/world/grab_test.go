package world

import (
	"math"
	"testing"
	"time"

	. "openroad/sim/mathx"
	"openroad/sim/vehicle"
)

func steps(w *World, seconds float64) {
	for i := 0; i < int(seconds*100); i++ {
		w.Step(0.01)
	}
}

// nodeOfPart finds a node belonging to the named bolted part.
func nodeOfPart(t *testing.T, v *vehicle.Vehicle, part string) int32 {
	t.Helper()
	for i := range v.Body.Nodes {
		if _, label, ok := v.PartAt(int32(i)); ok && label == part {
			return int32(i)
		}
	}
	t.Fatalf("%s has no part %s", v.Def.ID, part)
	return -1
}

func TestGrabWholeVehicleLiftAndDrop(t *testing.T) {
	w := mustWorld(t)
	id, _ := w.SpawnAt("sports", V(-100, -60, 0), 0)
	steps(w, 0.5)
	v := w.Vehicle(id)
	node := v.Build().RefNodes[3]
	start := v.Body.Nodes[node].Pos
	target := start.Add(V(0, 0, 3))
	g, ok := w.StartGrab(GrabRequest{Kind: GrabVehicle, ID: id, Node: node, Wheel: -1, Whole: true}, target, 1)
	if !ok || g.Kind != GrabVehicle {
		t.Fatal("could not grab the car")
	}
	steps(w, 3)
	p := v.Body.Nodes[node].Pos
	if p.Dist(target) > 0.6 {
		t.Fatalf("grabbed point %.2f m from target", p.Dist(target))
	}
	// Grabbed off-centre, the car hangs and swings (it is not held level).
	if up := v.Frame.Dir(V(0, 0, 1)); up.Z > 0.995 {
		t.Log("note: car hangs nearly level")
	}
	// Spin it.
	w.UpdateGrab(target, 1, 1)
	yaw0 := heading(v)
	steps(w, 1)
	if math.Abs(math.Remainder(heading(v)-yaw0, 2*math.Pi)) < 0.3 {
		t.Fatal("spin input did not rotate the held car")
	}
	w.EndGrab()
	steps(w, 3)
	if z := v.Frame.C.Z - w.Env.Terrain.Height(v.Frame.C.X, v.Frame.C.Y); z > 1.2 || !v.Body.Finite() {
		t.Fatalf("released car should fall back to the ground: %.2f m up", z)
	}
}

func heading(v *vehicle.Vehicle) float64 {
	f := v.Frame.Dir(V(1, 0, 0))
	return math.Atan2(f.Y, f.X)
}

// Pull off a bolted part, then keep holding (and moving) the detached piece.
func pullOff(t *testing.T, def, part string, strength float64) {
	pullOffAt(t, def, part, strength, 2.5)
}

func pullOffAt(t *testing.T, def, part string, strength, reach float64) {
	w := mustWorld(t)
	id, _ := w.SpawnAt(def, V(-100, -60, 0), 0)
	steps(w, 0.5)
	v := w.Vehicle(id)
	node := nodeOfPart(t, v, part)
	p := v.Body.Nodes[node].Pos
	away := p.Sub(v.Frame.C)
	away.Z = 0
	target := p.Add(away.Norm().Scale(reach)).Add(V(0, 0, 0.8))
	g, ok := w.StartGrab(GrabRequest{Kind: GrabVehicle, ID: id, Node: node, Wheel: -1}, target, strength)
	if !ok || g.Kind != GrabPart {
		t.Fatalf("%s %s: expected a part grab, got %+v", def, part, g)
	}
	steps(w, 3)
	cur := w.CurrentGrab()
	if cur == nil || cur.Kind != GrabDebris {
		t.Fatalf("%s %s: pulling did not tear the part off (grab %+v)", def, part, cur)
	}
	found := false
	for _, d := range w.Debris() {
		if d.ID == cur.ID {
			found = true
			// The detached piece follows the hand (carried further away).
			hand := target.Add(away.Norm().Scale(3)).Add(V(0, 0, 1))
			w.UpdateGrab(hand, 0, strength)
			steps(w, 3)
			if c := d.Body.Nodes[cur.Node].Pos; c.Dist(hand) > 1.0 {
				t.Fatalf("%s %s: held piece %.2f m from hand", def, part, c.Dist(hand))
			}
		}
	}
	if !found {
		t.Fatal("grabbed debris missing")
	}
	// Release: it falls and settles on the ground as an independent body.
	w.EndGrab()
	steps(w, 4)
	for _, d := range w.Debris() {
		if !d.Body.Finite() {
			t.Fatal("debris blew up")
		}
		if d.ID == cur.ID {
			mn, _ := d.Body.AABB()
			if mn.Z-w.Env.Terrain.Height(d.Body.CenterOfMass().X, d.Body.CenterOfMass().Y) > 0.5 {
				t.Fatalf("%s did not fall to the ground", d.Name)
			}
		}
	}
	if !v.Body.Finite() {
		t.Fatal("vehicle blew up")
	}
}

func TestPullOffSedanFrontBumper(t *testing.T) { pullOff(t, "sedan", "front_bumper", DefaultStrength) }
func TestPullOffPickupHood(t *testing.T)       { pullOff(t, "pickup", "hood", DefaultStrength) }
func TestPullOffSedanDoor(t *testing.T)        { pullOff(t, "sedan", "door_fl", DefaultStrength) }
func TestPullOffPickupMirror(t *testing.T)     { pullOff(t, "pickup", "mirror_r", DefaultStrength) }
func TestPullOffVanTrunk(t *testing.T)         { pullOff(t, "van", "trunk", DefaultStrength) }
func TestPullOffSportsTaillight(t *testing.T)  { pullOff(t, "sports", "taillight_l", DefaultStrength) }
func TestPullOffSUVSpare(t *testing.T)         { pullOff(t, "suv", "spare_wheel", DefaultStrength) }
func TestPullOffVanGrille(t *testing.T)        { pullOff(t, "van", "grille", DefaultStrength) }

func TestPullOffWheel(t *testing.T) {
	w := mustWorld(t)
	id, _ := w.SpawnAt("pickup", V(-100, -60, 0), 0)
	steps(w, 0.5)
	v := w.Vehicle(id)
	hub, _ := v.WheelHub(1)
	g, ok := w.StartGrab(GrabRequest{Kind: GrabVehicle, ID: id, Node: -1, Wheel: 1}, hub.Add(V(0, -3, 1)), 3)
	if !ok || g.Kind != GrabWheel {
		t.Fatal("could not grab the wheel")
	}
	steps(w, 3)
	cur := w.CurrentGrab()
	if !v.Wheels[1].Detached || cur == nil || cur.Kind != GrabDebris {
		t.Fatalf("wheel not pulled off (grab %+v)", cur)
	}
	w.EndGrab()
	steps(w, 2)
}

func TestDragDummy(t *testing.T) {
	w := mustWorld(t)
	w.SpawnAt("sedan", V(0, 0, 0), 0)
	d := w.SpawnDummy(V(-100, -60, 0), 0)
	steps(w, 0.5)
	dm := w.Dummies()[0]
	hand := dm.Body.Nodes[6].Pos
	target := hand.Add(V(4, 0, 0.5))
	if _, ok := w.StartGrab(GrabRequest{Kind: GrabDummy, ID: d, Node: 6, Wheel: -1}, target, 1); !ok {
		t.Fatal("could not grab dummy")
	}
	steps(w, 3)
	if dm.Body.CenterOfMass().X-hand.X < 2 || !dm.Body.Finite() {
		t.Fatal("dummy was not dragged")
	}
	w.EndGrab()
}

// Yanking a wrecked car hard must stay stable and fast.
func TestGrabHeavilyDamagedVehicleIsStable(t *testing.T) {
	w := mustWorld(t)
	id, _ := w.SpawnAt("sedan", V(80, 20, 0), 0)
	steps(w, 0.3)
	w.Vehicle(id).Launch(110 / 3.6)
	steps(w, 3)
	v := w.Vehicle(id)
	var node int32 = -1
	for i, n := range v.Body.Nodes {
		if !n.Disabled {
			node = int32(i)
		}
	}
	t0 := time.Now()
	w.StartGrab(GrabRequest{Kind: GrabVehicle, ID: id, Node: node, Wheel: -1, Whole: true}, v.Frame.C.Add(V(-6, 4, 6)), 10)
	for k := 0; k < 4; k++ { // shake it around
		w.UpdateGrab(v.Frame.C.Add(V(float64(k%2)*8-4, 0, 5)), 1, 10)
		steps(w, 0.75)
	}
	w.EndGrab()
	steps(w, 2)
	if !v.Body.Finite() || v.Exploded {
		t.Fatal("wrecked car blew up while being yanked")
	}
	if el := time.Since(t0); el > 20*time.Second {
		t.Fatalf("simulation too slow while yanking: %v", el)
	}
	// Recovery still works afterwards.
	w.Reset(id, false)
	steps(w, 2)
	if v := w.Vehicle(id); v.Damage.Overall > 0.02 || !v.Body.Finite() {
		t.Fatal("recovery failed after interaction")
	}
}

func TestPullOffRearBumpers(t *testing.T) {
	// Rear bumpers are bolted strongly (and to the roof pillars on the
	// SUV/van), so drag the hand further away.
	for _, d := range []string{"sedan", "pickup", "suv", "van", "sports"} {
		pullOffAt(t, d, "rear_bumper", DefaultStrength, 4)
	}
}

// Grabbing any bolted part and holding the mouse still must not tear it off:
// the pull is measured from the grabbed point's own seat, even at the far end
// of a long part such as a bumper.
func TestGrabPartHoldStillKeepsItOn(t *testing.T) {
	for _, def := range vehicle.IDs() {
		w := mustWorld(t)
		id, _ := w.SpawnAt(def, V(-100, -60, 0), 0)
		v := w.Vehicle(id)
		if v.HasTipper() {
			steps(w, 2) // a loaded dump truck is still settling under its rock at 0.5 s
		} else {
			steps(w, 0.5)
		}
		// The node of each part farthest from that part's centroid.
		far := map[string]int32{}
		for i := range v.Body.Nodes {
			nodes, label, ok := v.PartAt(int32(i))
			if !ok {
				continue
			}
			var c Vec3
			for _, n := range nodes {
				c = c.Add(v.Body.Nodes[n].Pos)
			}
			c = c.Scale(1 / float64(len(nodes)))
			if j, seen := far[label]; !seen || v.Body.Nodes[i].Pos.Dist(c) > v.Body.Nodes[j].Pos.Dist(c) {
				far[label] = int32(i)
			}
		}
		for label, node := range far {
			g, ok := w.StartGrab(GrabRequest{Kind: GrabVehicle, ID: id, Node: node, Wheel: -1}, v.Body.Nodes[node].Pos, DefaultStrength)
			if !ok || g.Kind != GrabPart {
				t.Fatalf("%s: could not grab %s", def, label)
			}
			steps(w, 0.6)
			var torn []string // pieces of the vehicle (a dump truck's rock load doesn't count)
			for _, d := range w.Debris() {
				if !d.Cargo {
					torn = append(torn, d.Name)
				}
			}
			if len(torn) > 0 {
				t.Fatalf("%s: holding %s still tore off %d piece(s), first %s", def, label, len(torn), torn[0])
			}
			w.EndGrab()
			steps(w, 0.2)
		}
	}
}

// Recovering (R) a car that stopped against a wall brings it back beside
// the wall, not half inside it (the collision used to throw it out and
// damage it again at once).
func TestRecoverAgainstAWall(t *testing.T) {
	w := mustWorld(t)
	id, _ := w.SpawnAt("sedan", V(100, 20, 0), 0)
	steps(w, 0.3)
	w.Vehicle(id).Launch(25 / 3.6) // into the crash-test wall at x = 109
	steps(w, 3)
	w.Reset(id, false)
	steps(w, 2)
	v := w.Vehicle(id)
	if v.Damage.Overall > 0.02 || !v.Body.Finite() {
		t.Fatalf("recovered against the wall: damage %.2f", v.Damage.Overall)
	}
	t.Logf("recovered at x %.1f (wall face at 109)", v.Frame.C.X)
}
