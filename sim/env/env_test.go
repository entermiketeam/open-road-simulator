package env

import (
	"encoding/json"
	"math"
	"testing"
	"time"

	. "openroad/sim/mathx"
	"openroad/sim/softbody"
)

func TestHeightfieldInterpolation(t *testing.T) {
	hf := NewHeightfield(3, 3, 1, 0, 0)
	hf.Fill(func(x, y float64) float64 { return 2*x + 3*y }, func(x, y float64) SurfaceType { return Gravel })
	for _, p := range [][2]float64{{0.3, 0.7}, {1.5, 0.2}, {1.9, 1.9}} {
		z, n := hf.HeightNormal(p[0], p[1])
		if math.Abs(z-(2*p[0]+3*p[1])) > 1e-9 {
			t.Fatalf("plane height wrong at %v: %v", p, z)
		}
		want := V(-2, -3, 1).Norm()
		if n.Sub(want).Len() > 1e-9 {
			t.Fatalf("normal %v want %v", n, want)
		}
	}
	if hf.SurfaceAt(1, 1) != Gravel {
		t.Fatal("surface lookup")
	}
}

func TestRampIsDrivable(t *testing.T) {
	e := ProvingGround()
	// Kicker ramp: low edge at x=20, 11°, length 9.
	g := e.Ground(V(24, 60, 1.1))
	want := 4 * math.Tan(11*math.Pi/180)
	if math.Abs(g.Point.Z-want) > 0.05 {
		t.Fatalf("ramp height %.3f want %.3f", g.Point.Z, want)
	}
	if g.Normal.Z > 0.99 || g.Normal.X > 0 {
		t.Fatalf("ramp normal should tilt backwards: %v", g.Normal)
	}
	// Platform top.
	if g := e.Ground(V(5, -75, 1.5)); math.Abs(g.Point.Z-2) > 1e-6 {
		t.Fatalf("platform top at %.3f", g.Point.Z)
	}
}

func TestSphereContacts(t *testing.T) {
	e := ProvingGround()
	var cs []softbody.Contact
	// Sphere in the crash wall (wall face at x=109).
	cs = e.SphereContacts(V(108.95, 20, 1), 0.1, cs[:0])
	found := false
	for _, c := range cs {
		if c.Normal.X < -0.99 && math.Abs(c.Depth-0.05) < 1e-6 {
			found = true
		}
	}
	if !found {
		t.Fatalf("wall contact missing: %+v", cs)
	}
	// Ground contact.
	cs = e.SphereContacts(V(0, -10, 0.05), 0.1, cs[:0])
	if len(cs) != 1 || math.Abs(cs[0].Depth-0.05) > 1e-6 {
		t.Fatalf("ground contact: %+v", cs)
	}
	// Pole.
	cs = e.SideContacts(V(110.2, -30, 1), 0.1, cs[:0])
	if len(cs) != 1 || cs[0].Normal.X < 0.99 {
		t.Fatalf("pole contact: %+v", cs)
	}
}

func TestValleyBuildsAndIsSane(t *testing.T) {
	t0 := time.Now()
	e := Valley()
	if d := time.Since(t0); d > 5*time.Second {
		t.Fatalf("valley build too slow: %v", d)
	}
	if len(e.Cylinders) < 500 || len(e.Boxes) < 100 {
		t.Fatalf("too few props: %d trees, %d boxes", len(e.Cylinders), len(e.Boxes))
	}
	// Proving ground pad is flat at 0.
	if z := e.Terrain.Height(0, 0); math.Abs(z) > 1e-3 {
		t.Fatalf("pad height %v", z)
	}
	// All surfaces are represented.
	seen := map[SurfaceType]bool{}
	for _, s := range e.Terrain.S {
		seen[SurfaceType(s)] = true
	}
	for _, s := range []SurfaceType{Asphalt, Concrete, Dirt, Gravel, Grass, Mud} {
		if !seen[s] {
			t.Fatalf("surface %s missing", Surfaces[s].Name)
		}
	}
	// Ring road grade must be drivable (< 15%).
	for _, sp := range e.Spawns {
		if math.IsNaN(sp.Pos.Z) {
			t.Fatal("NaN spawn")
		}
	}
	var out map[string]any
	if err := json.Unmarshal(e.PropsJSON(), &out); err != nil {
		t.Fatal(err)
	}
}

func TestRoadGradesDrivable(t *testing.T) {
	e := Valley()
	// Walk the ring road and check the slope.
	maxGrade := 0.0
	prev := 0.0
	for i := 0; i <= 720; i++ {
		a := float64(i) / 720 * 2 * math.Pi
		r := 340 + 25*math.Sin(3*a) + 15*math.Cos(5*a)
		x, y := r*math.Cos(a), r*math.Sin(a)
		z := e.Terrain.Height(x, y)
		if i > 0 {
			step := 2 * math.Pi * r / 720
			maxGrade = math.Max(maxGrade, math.Abs(z-prev)/step)
		}
		prev = z
	}
	if maxGrade > 0.15 {
		t.Fatalf("ring road too steep: %.0f%%", maxGrade*100)
	}
}

func TestAllMapsBuild(t *testing.T) {
	for _, name := range MapNames {
		t0 := time.Now()
		e, err := Build(name)
		if err != nil {
			t.Fatal(err)
		}
		el := time.Since(t0)
		kinds := map[PropKind]int{}
		for _, b := range e.Boxes {
			kinds[b.Kind]++
		}
		water := 0
		for _, w := range e.Water {
			if w == w {
				water++
			}
		}
		surf := map[SurfaceType]bool{}
		for _, s := range e.Terrain.S {
			surf[SurfaceType(s)] = true
		}
		t.Logf("%-14s %5.0f m  %4d boxes  %5d cylinders  %d bridges  %d water cells  %d surfaces  %d spawns  %v",
			name, e.Terrain.Cell*float64(e.Terrain.NX-1), len(e.Boxes), len(e.Cylinders), kinds[KindBridge], water, len(surf), len(e.Spawns), el.Round(time.Millisecond))
		if el > 8*time.Second {
			t.Fatalf("%s too slow to build: %v", name, el)
		}
		if kinds[KindBoundary] != 4 {
			t.Fatalf("%s has no world boundary", name)
		}
		if e.Achievements != (name != "proving_ground") {
			t.Fatalf("%s achievements flag wrong", name)
		}
		if len(e.Spawns) < 2 {
			t.Fatalf("%s needs spawns", name)
		}
		for _, s := range e.Spawns {
			if !s.Pos.IsFinite() {
				t.Fatalf("%s spawn %s not finite", name, s.Name)
			}
			// Spawns must be on dry, drivable ground, away from props.
			if _, wet := e.WaterLevel(s.Pos.X, s.Pos.Y); wet {
				t.Fatalf("%s spawn %s is in water", name, s.Name)
			}
			var cs []softbody.Contact
			for _, dx := range []float64{-2, 0, 2} {
				cs = e.SideContacts(V(s.Pos.X+dx, s.Pos.Y, s.Pos.Z+0.8), 0.5, cs[:0])
				if len(cs) > 0 {
					t.Fatalf("%s spawn %s is inside a prop", name, s.Name)
				}
			}
		}
	}
	ow, _ := Build("open_world")
	if ow.Terrain.Cell*float64(ow.Terrain.NX-1) < 2000 {
		t.Fatal("open world should be at least 2 km across")
	}
	kinds := map[PropKind]int{}
	for _, b := range ow.Boxes {
		kinds[b.Kind]++
	}
	if kinds[KindBridge] < 2 || kinds[KindBuilding] < 80 || kinds[KindRoof] < 20 || len(ow.Cylinders) < 5000 || ow.Water == nil {
		t.Fatalf("open world lacks content: %v, %d trees", kinds, len(ow.Cylinders))
	}
}
