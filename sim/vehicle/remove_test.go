package vehicle

import (
	"strings"
	"testing"

	. "openroad/sim/mathx"
)

var removalTestCars = []string{"sedan", "sports", "pickup", "van", "suv", "hatchback", "wagon", "sparrow",
	"tora_hatch", "tora_wagon", "tora_pickup", "tora_offroad", "kx_classic", "kx_modern", "truck_cabover", "bus", "aoba"}

// withRemoved returns the variant of id with components removed.
func withRemoved(t *testing.T, id string, keys ...string) *Def {
	t.Helper()
	g := KXGenOf(id)
	cfg := g.Stock()
	cfg["rm"] = strings.Join(keys, ".")
	d, err := Lookup(g.VariantID(cfg))
	if err != nil {
		t.Fatal(err)
	}
	return d
}

func connected(v *Vehicle) bool {
	_, n := v.Body.Components()
	return n == 1
}

// Every removable component of every test vehicle comes off on its own:
// the vehicle builds, settles without exploding, nothing is left floating,
// and node parts take their mass with them. Removed parts are not damage.
func TestEveryComponentRemoves(t *testing.T) {
	e := provingGround()
	total := 0
	for _, id := range removalTestCars {
		stock, _ := Lookup(id)
		sv := New(stock, Vec3{}, 0)
		m0 := sv.Body.TotalMass()
		parts := RemovableParts(stock)
		if len(parts) < 25 {
			t.Fatalf("%s: only %d removable components", id, len(parts))
		}
		for _, p := range parts {
			d := withRemoved(t, id, p.Key)
			v := New(d, V(-130, -85, 0), 0)
			if !connected(v) {
				t.Fatalf("%s without %s: a piece is left floating", id, p.Key)
			}
			if p.MassKg > 1 && p.Category != "Wheels" && v.Body.TotalMass() > m0-0.5*p.MassKg {
				t.Fatalf("%s without %s: mass %.0f -> %.0f kg (part %.0f kg)", id, p.Key, m0, v.Body.TotalMass(), p.MassKg)
			}
			run(v, e, 0.6, nil)
			assertFinite(t, v)
			if v.Damage.Overall > 0.08 {
				t.Fatalf("%s without %s reports %.0f%% damage", id, p.Key, v.Damage.Overall*100)
			}
			total++
		}
	}
	t.Logf("%d single removals", total)
}

// A fully stripped car (no panels, lights, glass, trim or interior except
// the steering wheel) still drives, and weighs much less.
func TestStrippedChassisDrives(t *testing.T) {
	e := provingGround()
	for _, id := range []string{"sedan", "tora_pickup", "kx_modern", "van"} {
		stock, _ := Lookup(id)
		var keys []string
		for _, p := range RemovableParts(stock) {
			switch p.Category {
			case "Body panels", "Lights", "Glass & mirrors", "Trim & accessories", "Interior":
				if p.Key != "steering_wheel" {
					keys = append(keys, p.Key)
				}
			}
		}
		d := withRemoved(t, id, keys...)
		v := New(d, V(-130, -85, 0), 0)
		m0 := New(stock, Vec3{}, 0).Body.TotalMass()
		if m := v.Body.TotalMass(); m > 0.85*m0 {
			t.Fatalf("%s stripped of %d components still weighs %.0f of %.0f kg", id, len(keys), m, m0)
		}
		if !connected(v) {
			t.Fatalf("%s stripped: floating pieces", id)
		}
		run(v, e, 1, nil)
		v.Input.Throttle = 1
		run(v, e, 4, nil)
		assertFinite(t, v)
		if v.ForwardSpeed() < 5 {
			t.Fatalf("stripped %s does not drive (%.1f m/s)", id, v.ForwardSpeed())
		}
	}
}

func driveFor(v *Vehicle, sec float64, in Input) {
	e := provingGround()
	run(v, e, 1, nil)
	v.Input = in
	run(v, e, sec, nil)
}

// Mechanical removals change how the vehicle works.
func TestMechanicalRemovals(t *testing.T) {
	speed := func(d *Def) float64 {
		v := New(d, V(-130, -85, 0), 0)
		driveFor(v, 4, Input{Throttle: 1})
		return v.ForwardSpeed()
	}
	stock, _ := Lookup("sedan")
	base := speed(stock)
	if s := speed(withRemoved(t, "sedan", "wheel_rl", "wheel_rr")); s > 1 {
		t.Fatalf("a RWD car without rear wheels moved at %.1f m/s", s)
	}
	if s := speed(withRemoved(t, "sedan", "wheel_rl")); s > base*0.5 {
		t.Fatalf("one driven wheel missing (open diff): %.1f vs %.1f m/s", s, base)
	}
	if s := speed(withRemoved(t, "sedan", "engine")); s > 0.5 {
		t.Fatalf("no engine but moved at %.1f m/s", s)
	}
	if s := speed(withRemoved(t, "sedan", "battery")); s > 0.5 {
		t.Fatalf("no battery but moved at %.1f m/s", s)
	}
	// Steering wheel removed: full lock does nothing.
	turn := func(d *Def) float64 {
		v := New(d, V(-130, -85, 0), 0)
		driveFor(v, 3, Input{Throttle: 0.4, Steer: 1})
		f := v.Frame.Dir(V(1, 0, 0))
		return f.Y
	}
	if a, b := turn(stock), turn(withRemoved(t, "sedan", "steering_wheel")); a < 0.3 || b > 0.05 {
		t.Fatalf("steering: stock turned %.2f, without a steering wheel %.2f", a, b)
	}
	// Springs: the car sits on its bump stops.
	ride := func(d *Def) float64 {
		v := New(d, V(-130, -85, 0), 0)
		run(v, provingGround(), 2, nil)
		return v.Frame.C.Z
	}
	if a, b := ride(stock), ride(withRemoved(t, "sedan", "front_springs", "rear_springs")); b > a-0.04 {
		t.Fatalf("no springs: ride %.3f vs %.3f m", b, a)
	}
	// Radiator: overheats under sustained load.
	temp := func(d *Def) float64 {
		v := New(d, V(-130, -85, 0), 0)
		driveFor(v, 25, Input{Throttle: 1})
		return v.EngineTemp
	}
	if a, b := temp(stock), temp(withRemoved(t, "sedan", "radiator")); b < a+15 {
		t.Fatalf("no radiator: %.0f °C vs %.0f °C", b, a)
	}
}

// Visual removals: lamps lose their lighting channel, glass is hidden,
// interior groups leave the decor, removed wheels are off.
func TestVisualRemovals(t *testing.T) {
	count := func(d *Def, f func(Decor) bool) int {
		v := New(d, Vec3{}, 0)
		n := 0
		for _, dc := range v.build.Decor {
			if f(dc) {
				n++
			}
		}
		return n
	}
	stock, _ := Lookup("kx_classic")
	isLens := func(dc Decor) bool { return dc.T == "popup_lens" || dc.T == "lamp_head" }
	if count(stock, isLens) == 0 || count(withRemoved(t, "kx_classic", "headlight_l", "headlight_r"), isLens) != 0 {
		t.Fatal("removed headlights still have lenses")
	}
	if count(withRemoved(t, "kx_classic", "dashboard"), func(dc Decor) bool { return dc.T == "needle_rpm" }) != 0 {
		t.Fatal("gauges survive without a dashboard")
	}
	v := New(withRemoved(t, "sedan", "windows", "wheel_fl"), Vec3{}, 0)
	for _, tr := range v.Body.Tris {
		if tr.Material == MatGlass && !tr.Hidden {
			t.Fatal("glass left after removing the windows")
		}
	}
	if !v.Wheels[0].Detached || v.Wheels[1].Detached {
		t.Fatal("wrong wheel removed")
	}
	if len(New(withRemoved(t, "sedan", "seats"), Vec3{}, 0).Seats()) != 0 {
		t.Fatal("seats removed but dummies can still sit")
	}
}

// Removal lists survive the configuration id round trip (saving and
// loading), combine with other parts and presets, and unknown keys are
// ignored rather than breaking old saves.
func TestRemovalConfigRoundTrip(t *testing.T) {
	g := KXGenOf("kx_classic")
	p, _ := g.Preset("drift")
	cfg := g.Stock()
	for k, v := range p.Config {
		cfg[k] = v
	}
	cfg["rm"] = "roof.door_fl.windows.door_fl"
	id := g.VariantID(cfg)
	if !strings.Contains(id, "rm=door_fl.roof.windows") {
		t.Fatalf("id %q", id)
	}
	back, _, err := g.Parse(id)
	if err != nil || back["rm"] != "door_fl.roof.windows" || back["suspension"] != "drift" {
		t.Fatalf("parse %v %v", back, err)
	}
	d, err := Lookup(id)
	if err != nil || len(d.Removed) != 3 {
		t.Fatalf("lookup %v %v", d, err)
	}
	if _, err := Lookup("sedan@rm=hood.no_such_part"); err != nil {
		t.Fatalf("unknown removal keys should be ignored: %v", err)
	}
}
