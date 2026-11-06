package vehicle

import (
	"strings"
	"testing"

	. "openroad/sim/mathx"
)

// Every preset of both Kestrel KX generations is a working vehicle: it
// settles on its suspension, drives, and deforms and sheds parts in a
// crash. The presets differ in physics, not only in name.
func TestKXPresetsDrive(t *testing.T) {
	e := provingGround()
	for _, g := range KXGens() {
		stats := map[string][3]float64{} // 0-100 time, ride height, mass
		for _, p := range g.Presets {
			id := g.ID + "@" + p.Key
			t.Run(id, func(t *testing.T) {
				d, err := Lookup(id)
				if err != nil {
					t.Fatal(err)
				}
				v := New(d, V(-130, -85, 0), 0)
				run(v, e, 1.5, nil)
				assertFinite(t, v)
				ride := v.Frame.ToWorld(V(0, 0, d.Shape.FloorZ)).Z - e.Terrain.Height(v.Frame.C.X, v.Frame.C.Y)
				if ride < 0.04 || ride > 0.6 {
					t.Fatalf("ride height %.2f m", ride)
				}
				for _, w := range v.Wheels {
					if !w.Contact {
						t.Fatal("a wheel is off the ground at rest")
					}
				}
				v.Input.Throttle = 1
				t100 := 0.0
				// 14 s: the catalogues include the Aoba's fleet taxi (~12.3 s to 100).
				run(v, e, 14, func(tt float64) {
					if t100 == 0 && v.ForwardSpeed() > 100/3.6 {
						t100 = tt
					}
				})
				assertFinite(t, v)
				if t100 == 0 {
					t.Fatalf("never reached 100 km/h (%.0f km/h)", v.ForwardSpeed()*3.6)
				}
				stats[p.Key] = [3]float64{t100, ride, d.Mass}
				c := crash(t, id, 60)
				if c.Damage.Overall < 0.05 {
					t.Fatalf("60 km/h crash: only %.0f%% damage", c.Damage.Overall*100)
				}
			})
		}
		s := stats
		if s["drag"][0] >= s["stock"][0]*0.8 {
			t.Errorf("%s: drag 0-100 %.1f s should beat stock %.1f s clearly", g.ID, s["drag"][0], s["stock"][0])
		}
		if s["offroad"][1] < s["stock"][1]+0.12 {
			t.Errorf("%s: off-road ride height %.2f should be well above stock %.2f", g.ID, s["offroad"][1], s["stock"][1])
		}
		if s["track"][1] >= s["stock"][1] || s["track"][2] >= s["stock"][2] {
			t.Errorf("%s: track build should be lower and lighter than stock", g.ID)
		}
		t.Logf("%s: %v", g.ID, stats)
	}
}

// Custom builds: ids round-trip, options change the definition, and
// incompatible combinations are refused.
func TestKXCustomBuilds(t *testing.T) {
	g := KXGenOf("kx_classic")
	cfg := g.Stock()
	cfg["engine"], cfg["transmission"], cfg["wheels"], cfg["spoiler"] = "v8_57", "manual6", "sport17", "ducktail"
	cfg["hood"] = "scoop"
	id := g.VariantID(cfg)
	if !strings.HasPrefix(id, "kx_classic@") {
		t.Fatalf("variant id %q", id)
	}
	d, err := Lookup(id)
	if err != nil {
		t.Fatal(err)
	}
	stock, _ := Lookup("kx_classic")
	if d.Powertrain.Engine.Name == stock.Powertrain.Engine.Name || len(d.Powertrain.Gears) != 6 || d.Front.Width <= stock.Front.Width || d.LiftArea <= stock.LiftArea {
		t.Fatal("custom options did not change the definition")
	}
	if !hasExtra(d.Look, "hood_scoop") || !hasExtra(d.Look, "ducktail") {
		t.Fatal("body parts missing")
	}
	bad := g.Stock()
	bad["wheels"] = "offroad_at" // needs lifted suspension
	if _, err := Lookup(g.VariantID(bad)); err == nil {
		t.Fatal("all-terrain tyres on stock suspension should be refused")
	}
	bad = g.Stock()
	bad["engine"] = "v8_57" // needs a stronger gearbox and a scoop
	if _, err := Lookup(g.VariantID(bad)); err == nil {
		t.Fatal("V8 on the 5-speed should be refused")
	}
	if _, err := Lookup("kx_modern@headlights=popup"); err == nil {
		t.Fatal("the modern generation has no pop-up headlights")
	}
	if _, err := Lookup("kx_classic@nonsense"); err == nil {
		t.Fatal("unknown preset accepted")
	}
}

// Pop-up headlights: the Classic's pods pivot (animation tags on the
// headlight units, which are detachable parts); the Modern has none.
func TestKXHeadlights(t *testing.T) {
	count := func(id, tag string) (n int, onLamp bool) {
		d, _ := Lookup(id)
		v := New(d, V(0, 0, 0), 0)
		for _, dc := range v.build.Decor {
			if dc.T == tag {
				n++
				p := Part(v.Body.Nodes[v.build.Anchors[dc.A][0]].Part)
				onLamp = p == PartHeadlightL || p == PartHeadlightR
			}
		}
		return
	}
	if n, on := count("kx_classic", "popup_lens"); n != 2 || !on {
		t.Fatalf("classic pop-up lenses: %d (on headlight units: %v)", n, on)
	}
	if n, _ := count("kx_classic@rally", "popup_lens"); n != 4 {
		t.Fatalf("twin-lamp pods: %d lenses", n)
	}
	if n, _ := count("kx_modern", "popup"); n != 0 {
		t.Fatal("modern generation must not have pop-ups")
	}
	if n, _ := count("kx_modern", "lamp_head"); n < 2 {
		t.Fatal("modern headlights not on the headlight channel")
	}
	if n, _ := count("kx_classic@rally", "lamp_extra"); n < 4 {
		t.Fatal("rally light pods missing from the extra-lights channel")
	}
	if n, _ := count("kx_classic", "lamp_extra"); n != 0 {
		t.Fatal("stock car has no extra lights")
	}
}
