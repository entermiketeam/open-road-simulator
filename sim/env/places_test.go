package env

import (
	"testing"

	. "openroad/sim/mathx"
)

func TestOpenWorldMissionPlaces(t *testing.T) {
	e := OpenWorld()
	for _, name := range []string{"courier_contact", "courier_drop", "alley_course"} {
		if _, ok := e.Place(name); !ok {
			t.Fatalf("missing place %s", name)
		}
	}
	// Main roads: highways and avenues; side streets are not.
	hw := e.RoadByName("highway_west")
	if hw < 0 || !e.Roads[hw].Main {
		t.Fatal("highway_west missing or not a main road")
	}
	if p, _ := e.RoadPoint(hw, 0.5); !e.OnMainRoad(p.X, p.Y) {
		t.Fatal("middle of the highway is not on a main road")
	}
	if !e.OnMainRoad(412.5, -100) { // downtown avenue
		t.Fatal("avenue should be a main road")
	}
	if e.OnMainRoad(337.5, -100) {
		t.Fatal("side street should not be a main road")
	}
	drop, _ := e.Place("courier_drop")
	if i, _ := e.RoadAt(drop.X, drop.Y); i < 0 || e.Roads[i].Main {
		t.Fatal("courier drop should be on a side street")
	}
	// The contact and drop are clear of buildings.
	for _, name := range []string{"courier_contact", "courier_drop"} {
		p, _ := e.Place(name)
		if c := e.SphereContacts(p.Add(V(0, 0, 1.8)), 1.5, nil); len(c) > 0 {
			t.Fatalf("%s is inside a prop", name)
		}
	}
	// Alley course: start and finish at street level, rooftop gates are on
	// solid roof (a sphere just above them rests on something).
	gates := e.Places["alley_course"]
	if len(gates) != 8 {
		t.Fatalf("alley course has %d gates", len(gates))
	}
	for k, gt := range gates {
		ground := e.Terrain.Height(gt.X, gt.Y)
		elevated := gt.Z-ground > 1.5
		if (k >= 3 && k <= 5) != elevated {
			t.Fatalf("gate %d elevation %.2f m is wrong", k, gt.Z-ground)
		}
		if elevated && len(e.SphereContacts(gt.Add(V(0, 0, 0.1)), 0.3, nil)) == 0 {
			t.Fatalf("rooftop gate %d floats in the air", k)
		}
		if len(e.SphereContacts(gt.Add(V(0, 0, 1.2)), 0.6, nil)) > 0 {
			t.Fatalf("gate %d is blocked by a prop", k)
		}
	}
}
