package vehicle

import (
	"math"
	"testing"
)

// Every combustion vehicle gets a visible engine that fits its bay: under
// the hood, above the floor, between the firewall and the nose, inside the
// body sides; a cab-over engine hangs under the floor instead.
func TestEngineBayFits(t *testing.T) {
	for _, id := range IDs() {
		def, _ := Lookup(id)
		unsprung := 2 * (def.Front.WheelMass + def.Rear.WheelMass)
		bb := BuildBody(def.Shape, BaseStructure(def.Stiffness, def.Strength), def.Mass-unsprung, def.EngineMass, def.EngineX, math.Max(def.Front.Radius, def.Rear.Radius)+0.1)
		bb.addParts(def)
		bb.interior(def)
		n0 := len(bb.Decor)
		bb.engineBay(def)
		items := bb.Decor[n0:]
		sh := def.Shape
		under := def.EngineX < sh.CabinFront
		if min := map[bool]int{true: 15, false: 30}[under]; len(items) < min {
			t.Fatalf("%s: only %d engine bay items", id, len(items))
		}
		for i, d := range items {
			c := d.C
			x, y, z := float64(c[0]), float64(c[1]), float64(c[2])
			if math.Abs(y) > sh.HalfWidth {
				t.Errorf("%s item %d (%s) outside the body sides: y %.2f", id, i, d.S, y)
			}
			if under {
				if z > sh.FloorZ || z < 0.1 {
					t.Errorf("%s item %d (%s) not under the floor: z %.2f", id, i, d.S, z)
				}
				continue
			}
			if x < sh.CabinFront || x > bb.xf {
				t.Errorf("%s item %d (%s) outside the bay lengthwise: x %.2f (%.2f..%.2f)", id, i, d.S, x, sh.CabinFront, bb.xf)
			}
			if z < sh.FloorZ || z > bb.topAt(x)+0.01 {
				t.Errorf("%s item %d (%s) pokes through the hood or floor: z %.2f (floor %.2f, top %.2f)", id, i, d.S, z, sh.FloorZ, bb.topAt(x))
			}
		}
		t.Logf("%-8s %-24s %d items", id, engineStyle(def.Powertrain.Engine.Name), len(items))
	}
}
