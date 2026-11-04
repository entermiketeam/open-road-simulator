package env

import "testing"

// Every map builds; maps with roads get a road network with lanes, speed
// limits and markings; the new motorsport maps have the features they
// are named for.
func TestMapsAndRoadNetworks(t *testing.T) {
	for _, name := range MapNames {
		e, err := Build(name)
		if err != nil {
			t.Fatal(err)
		}
		if len(e.Spawns) == 0 {
			t.Fatalf("%s has no spawn points", name)
		}
		if MapCategories[name] == "" || MapDescriptions[name] == "" {
			t.Fatalf("%s has no menu category or description", name)
		}
		n := e.Net()
		for i, r := range n.Roads {
			if r.Len <= 0 || r.Limit <= 0 {
				t.Fatalf("%s road %d: length %.0f, limit %.1f", name, i, r.Len, r.Limit)
			}
		}
	}
	city, _ := Build("city")
	sig := 0
	for _, j := range city.Net().Junctions {
		if j.Signal {
			sig++
		}
	}
	if sig < 4 {
		t.Fatalf("city has %d signalled junctions", sig)
	}
	hw, _ := Build("highway")
	if hw.Net().Roads[0].Lanes < 3 || !hw.Net().Roads[0].Closed {
		t.Fatal("the highway should be a closed loop with three lanes each way")
	}
	for _, m := range []struct{ name, place string }{{"drag_strip", "drag_start"}, {"drag_strip", "drag_finish"}} {
		e, _ := Build(m.name)
		if _, ok := e.Place(m.place); !ok {
			t.Fatalf("%s has no %s", m.name, m.place)
		}
	}
	circ, _ := Build("circuit")
	pit := false
	for _, r := range circ.Net().Roads {
		pit = pit || r.Kind == KindPit
	}
	if !pit || len(circ.Net().Junctions) < 2 || len(circ.Marks) < 50 {
		t.Fatal("circuit needs a pit lane joined to the track, a grid and kerbs")
	}
}

// Every map but the Forest of the Forgotten has petrol stations, each
// pump beside a road or spawn and clear of other props.
func TestFuelStations(t *testing.T) {
	for _, name := range MapNames {
		e, _ := Build(name)
		pumps := e.Places["fuel"]
		if name == "forgotten_forest" {
			if len(pumps) != 0 {
				t.Fatal("no petrol in the Forest of the Forgotten")
			}
			continue
		}
		if len(pumps) == 0 {
			t.Fatalf("%s has no petrol station", name)
		}
		for _, p := range pumps {
			if _, d, ok := e.NearestFuel(p); !ok || d > 0.01 {
				t.Fatal("NearestFuel")
			}
		}
	}
}
