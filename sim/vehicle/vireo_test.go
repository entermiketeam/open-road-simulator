package vehicle

import (
	"testing"

	. "openroad/sim/mathx"
)

// The Arden Vireo's three bodies are separate structures with their own
// boot, lamps, cabin and lighting, locked until the Arden missions are won,
// and they drive and crumple like the other cars.
func TestVireoFamily(t *testing.T) {
	e := provingGround()
	nodes := map[string]int{}
	sig := map[string][2]float64{}
	for _, id := range []string{"vireo_sedan", "vireo_wagon", "vireo_hatch"} {
		d, err := Lookup(id)
		if err != nil {
			t.Fatal(err)
		}
		if !LockedFor(id, func(string) bool { return false }) || LockedFor(id, func(u string) bool { return u == UnlockVireo }) {
			t.Fatalf("%s should be locked until %s", id, UnlockVireo)
		}
		if LockHint(id) == "" {
			t.Fatalf("%s: no hint for how it is earned", id)
		}
		v := New(d, V(-130, 0, 0), 0)
		nodes[id] = len(v.Body.Nodes)
		// The body's signature: its rearmost point and the roof height there.
		minX, roofBack := 0.0, 0.0
		for _, n := range v.Body.Nodes {
			minX = min(minX, n.Rest.X)
		}
		for _, n := range v.Body.Nodes {
			if n.Rest.X < minX+0.6 {
				roofBack = max(roofBack, n.Rest.Z)
			}
		}
		sig[id] = [2]float64{minX, roofBack}
		doors, lamps := 0, map[string]int{}
		for _, g := range v.build.groups {
			if g.part >= PartDoorFL && g.part <= PartDoorRR {
				doors++
			}
		}
		for _, dc := range v.build.Decor {
			if dc.M == "emit" {
				switch {
				case dc.T == "lamp_head":
					lamps["head"]++
				case dc.T == "lamp_rear":
					lamps["rear"]++
				case dc.Col == colAmber:
					lamps["signal"]++
				}
			}
		}
		if doors != 4 || lamps["head"] < 2 || lamps["rear"] < 2 || lamps["signal"] < 4 {
			t.Fatalf("%s: %d doors, lamps %v", id, doors, lamps)
		}
		interior := map[Part]bool{}
		for _, n := range v.Body.Nodes {
			if p := Part(n.Part); p >= PartDash && p <= PartConsole {
				interior[p] = true
			}
		}
		if len(interior) < 4 {
			t.Fatalf("%s: interior parts %v", id, interior)
		}
		run(v, e, 1.5, nil)
		v.Input.Throttle = 1
		run(v, e, 6, nil)
		if s := v.ForwardSpeed(); s < 10 {
			t.Fatalf("%s: only %.1f m/s after 6 s", id, s)
		}
		t.Logf("%s: %d nodes, %.0f km/h after 6 s, lamps %v", id, nodes[id], v.ForwardSpeed()*3.6, lamps)
	}
	// The estate's tail is long and tall (roof to the back), the hatchback's
	// short and tall, the sedan's long and low (a boot).
	sd, wg, hb := sig["vireo_sedan"], sig["vireo_wagon"], sig["vireo_hatch"]
	t.Logf("tail (rearmost x, height there): sedan %.2f, estate %.2f, hatch %.2f", sd, wg, hb)
	if !(hb[0] > sd[0]+0.2 && hb[0] > wg[0]+0.2) || !(wg[1] > sd[1]+0.2 && hb[1] > sd[1]+0.05) {
		t.Fatalf("the three bodies should have their own tails: %v", sig)
	}
}

// The black Vireo V6 "Shadow" is a quicker sedan, locked until Escape is won.
func TestVireoShadow(t *testing.T) {
	e := provingGround()
	if !LockedFor("vireo_shadow", func(string) bool { return false }) || LockedFor("vireo_shadow", func(u string) bool { return u == UnlockShadow }) {
		t.Fatal("the Shadow should be locked until Escape is won")
	}
	speed := func(id string) float64 {
		d, _ := Lookup(id)
		v := New(d, V(-130, 0, 0), 0)
		run(v, e, 1.5, nil)
		v.Input.Throttle = 1
		run(v, e, 12, nil)
		return v.ForwardSpeed()
	}
	sh, base := speed("vireo_shadow"), speed("vireo_sedan")
	t.Logf("after 12 s: Shadow %.0f km/h, sedan %.0f km/h", sh*3.6, base*3.6)
	if sh <= base {
		t.Fatal("the V6 should be quicker than the 1.8")
	}
}
