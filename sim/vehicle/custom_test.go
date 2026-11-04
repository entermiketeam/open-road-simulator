package vehicle

import (
	"encoding/json"
	"math/rand"
	"testing"

	. "openroad/sim/mathx"
)

func fingerprint(d *Def) string {
	c := *d
	c.ID, c.Name, c.Upgrade = "", "", nil
	b, _ := json.Marshal(c)
	return string(b)
}

// Every vehicle has a customizer; every option, fitted alone, builds a
// working vehicle that differs from stock.
func TestEveryOptionBuilds(t *testing.T) {
	total := 0
	for _, id := range IDs() {
		g := KXGenOf(id)
		if g == nil || len(g.Slots) < 6 {
			t.Fatalf("%s has no customizer (or too few slots)", id)
		}
		stock, err := Lookup(g.VariantID(g.Stock()))
		if err != nil {
			t.Fatal(err)
		}
		base := fingerprint(stock)
		for _, s := range g.Slots {
			for _, o := range s.Options[1:] {
				cfg := g.Stock()
				cfg[s.Key] = o.Key
				if g.Check(cfg) != "" {
					continue // needs another part first (e.g. off-road tyres need the lift)
				}
				d, err := Lookup(g.VariantID(cfg))
				if err != nil {
					t.Fatalf("%s %s=%s: %v", id, s.Key, o.Key, err)
				}
				if fingerprint(d) == base {
					t.Fatalf("%s %s=%s changes nothing", id, s.Key, o.Key)
				}
				New(d, Vec3{}, 0)
				total++
			}
		}
	}
	t.Logf("%d single-part builds", total)
}

// A random full build of every vehicle settles on its wheels and drives.
func TestRandomBuildsDrive(t *testing.T) {
	e := provingGround()
	r := rand.New(rand.NewSource(29))
	for _, id := range IDs() {
		g := KXGenOf(id)
		var cfg map[string]string
		for try := 0; try < 50; try++ {
			cfg = g.Stock()
			for _, s := range g.Slots {
				cfg[s.Key] = s.Options[r.Intn(len(s.Options))].Key
			}
			if g.Check(cfg) == "" {
				break
			}
		}
		if g.Check(cfg) != "" {
			cfg = g.Stock()
		}
		vid := g.VariantID(cfg)
		d, err := Lookup(vid)
		if err != nil {
			t.Fatalf("%s: %v", vid, err)
		}
		v := New(d, V(-130, -85, 0), 0)
		run(v, e, 1.5, nil)
		assertFinite(t, v)
		for _, w := range v.Wheels {
			if !w.Contact {
				t.Fatalf("%s: a wheel is off the ground at rest", vid)
			}
		}
		if !v.PT.Automatic { // the manual gearbox option: select first gear
			v.ShiftUp()
		}
		v.Input.Throttle = 1
		run(v, e, 4, nil)
		assertFinite(t, v)
		if v.ForwardSpeed() < 5 {
			t.Fatalf("%s does not drive (%.1f m/s)", vid, v.ForwardSpeed())
		}
	}
}

// The Tora bodies are different structures, and the pickup behaves like a
// pickup: an open bed with a detachable tailgate, a leaf-sprung rear axle,
// and a payload that loads the rear and slows it down.
func TestToraFamily(t *testing.T) {
	e := provingGround()
	nodes := map[string]int{}
	for _, id := range []string{"tora_hatch", "tora_wagon", "tora_pickup", "tora_offroad"} {
		d, _ := Lookup(id)
		v := New(d, Vec3{}, 0)
		nodes[id] = len(v.Body.Nodes)
		doors := 0
		for _, g := range v.build.groups {
			if g.part >= PartDoorFL && g.part <= PartDoorRR {
				doors++
			}
		}
		want := map[string]int{"tora_hatch": 2, "tora_wagon": 4, "tora_pickup": 2, "tora_offroad": 2}[id]
		if doors != want {
			t.Fatalf("%s has %d doors, want %d", id, doors, want)
		}
		if (id == "tora_pickup") != d.Shape.OpenBed {
			t.Fatalf("%s: only the pickup has an open bed", id)
		}
	}
	if nodes["tora_hatch"] == nodes["tora_wagon"] || nodes["tora_wagon"] == nodes["tora_pickup"] {
		t.Fatalf("body structures should differ: %v", nodes)
	}
	pick, _ := Lookup("tora_pickup")
	if pick.Rear.Type != SolidAxle || pick.Powertrain.Layout.String() != "RWD" {
		t.Fatal("the pickup should be rear-drive on a solid rear axle")
	}
	empty := New(pick, V(-130, -85, 0), 0)
	run(empty, e, 1.5, nil)
	tailgate := false
	for _, g := range empty.build.groups {
		tailgate = tailgate || g.part == PartTrunk
	}
	if !tailgate {
		t.Fatal("the pickup's tailgate should be a detachable part")
	}
	loaded, err := Lookup("tora_pickup@cargo=load")
	if err != nil {
		t.Fatal(err)
	}
	lv := New(loaded, V(-130, -85, 0), 0)
	run(lv, e, 1.5, nil)
	if lv.Wheels[2].S <= empty.Wheels[2].S+0.01 {
		t.Fatalf("a 350 kg payload should compress the rear springs (%.3f vs %.3f m)", lv.Wheels[2].S, empty.Wheels[2].S)
	}
	accel := func(v *Vehicle) float64 {
		v.Input.Throttle = 1
		run(v, e, 5, nil)
		return v.ForwardSpeed()
	}
	if se, sl := accel(empty), accel(lv); sl >= se {
		t.Fatalf("the loaded pickup should be slower (%.1f vs %.1f m/s)", sl, se)
	}
	off, _ := Lookup("tora_offroad")
	hatch, _ := Lookup("tora_hatch")
	if off.Shape.FloorZ < hatch.Shape.FloorZ+0.2 || off.Front.Tire.LooseBias < 1 {
		t.Fatal("the off-roader should sit much higher on all-terrain tyres")
	}
}
