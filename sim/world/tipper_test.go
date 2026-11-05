package world

import "testing"

// The dump truck carries its rock load, and tipping the body dumps it
// out behind the truck.
func TestDumpTruckUnloads(t *testing.T) {
	w := mustWorld(t)
	id, err := w.Spawn("truck_dump", "start")
	if err != nil {
		t.Fatal(err)
	}
	if n := w.LoadTipper(id); n != 6 {
		t.Fatalf("loaded %d rocks", n)
	}
	for i := 0; i < 120; i++ { // settle 2 s
		w.Step(1.0 / 60)
	}
	v := w.Vehicle(id)
	rear := func() (inBed, behind int) {
		for _, d := range w.Debris() {
			if !d.Cargo {
				continue
			}
			c := d.Body.CenterOfMass()
			l := v.Frame.Q.Conj().Rotate(c.Sub(v.Frame.C)).Add(v.Frame.RestC)
			switch {
			case l.X > -3.7 && l.Z > 1.2:
				inBed++
			case l.X < -3.5:
				behind++
			}
		}
		return
	}
	if in, _ := rear(); in != 6 {
		t.Fatalf("only %d of 6 rocks rest in the body", in)
	}
	_ = v.OperateTipper(1)
	for i := 0; i < 60*16; i++ {
		w.Step(1.0 / 60)
	}
	in, behind := rear()
	t.Logf("after tipping: %d rocks in the body, %d dumped behind; body at %.0f°", in, behind, v.TipperAngle()*57.3)
	if behind < 4 {
		t.Fatalf("tipping dumped only %d rocks", behind)
	}
	far := 0.0
	for _, d := range w.Debris() { // dumped and tumbled, not fired off
		if d.Cargo {
			far = max(far, d.Body.CenterOfMass().Sub(v.Frame.C).Len())
		}
	}
	t.Logf("farthest rock %.1f m from the truck's centre", far)
	if far > 16 {
		t.Fatalf("a rock was thrown %.1f m from the truck", far)
	}
	if msg := v.OperateTipper(-1); msg != "Lowering the body" {
		t.Fatalf("lower: %q", msg)
	}
	for i := 0; i < 60*11; i++ {
		w.Step(1.0 / 60)
	}
	if a := v.TipperAngle(); a > 0.03 {
		t.Fatalf("body not down again: %.1f°", a*57.3)
	}
	if !v.Body.Finite() {
		t.Fatal("not finite")
	}
}
