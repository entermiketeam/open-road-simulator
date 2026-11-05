package vehicle

import (
	"math"
	"testing"

	. "openroad/sim/mathx"
)

// Every Aoba configuration builds, settles on its wheels and drives, and
// the configurations really differ in mass, power, layout and pace.
func TestAobaConfigurations(t *testing.T) {
	g := KXGenOf("aoba")
	if g == nil || len(g.Presets) != 14 {
		t.Fatalf("want 14 Aoba configurations, got %v", g)
	}
	e := provingGround()
	t100 := map[string]float64{}
	mass := map[string]float64{}
	floor := map[string]float64{}
	for _, p := range g.Presets {
		cfg := g.Stock()
		for k, v := range p.Config {
			cfg[k] = v
		}
		d, err := Lookup(g.VariantID(cfg))
		if err != nil {
			t.Fatalf("%s: %v", p.Key, err)
		}
		mass[p.Key] = d.Mass
		floor[p.Key] = d.Shape.FloorZ
		v := New(d, V(-120, -85, 0), 0)
		run(v, e, 1.5, nil)
		if dmg := v.Damage.Overall; dmg > 0.03 {
			t.Fatalf("%s: %.0f%% damage just standing", p.Key, dmg*100)
		}
		tm := -1.0
		run(v, e, 16, func(s float64) {
			v.Input.Throttle = 1
			if tm < 0 && v.ForwardSpeed() > 100/3.6 {
				tm = s
			}
		})
		assertFinite(t, v)
		if v.Frame.Dir(V(0, 0, 1)).Z < 0.8 {
			t.Fatalf("%s: not upright after the run", p.Key)
		}
		if tm < 0 {
			tm = math.Inf(1)
		}
		t100[p.Key] = tm
		t.Logf("%-8s %5.0f kg  %-26s %s  0-100 %.1f s", p.Key, d.Mass, d.Powertrain.Engine.Name, d.Powertrain.Layout, tm)
	}
	if !(t100["drag"] < t100["sport"] && t100["sport"] < t100["stock"] && t100["stock"] < t100["taxi"]) {
		t.Fatalf("pace order wrong: drag %.1f sport %.1f stock %.1f taxi %.1f", t100["drag"], t100["sport"], t100["stock"], t100["taxi"])
	}
	if t100["sleeper"] >= t100["stock"]-2 {
		t.Fatalf("the sleeper (%.1f s) should be much quicker than stock (%.1f s)", t100["sleeper"], t100["stock"])
	}
	if !(mass["luxury"] > mass["stock"] && mass["track"] < mass["stock"] && floor["offroad"] > floor["stock"]+0.1 && floor["track"] < floor["stock"]) {
		t.Fatalf("mass/ride differences missing: %v %v", mass, floor)
	}
}
