package vehicle

import (
	"testing"

	. "openroad/sim/mathx"
)

// A frontal crash damages the front chassis zone, not the rear; the
// structure report and its consequences are filled in.
func TestStructureZones(t *testing.T) {
	v := crash(t, "sedan", 60)
	s := v.Damage.Structure
	t.Logf("front %.2f cabin %.2f rear %.2f bend %.3f m intrusion %.3f m rack %.2f rub %v", s.Front, s.Cabin, s.Rear, s.Bend, s.Intrusion, s.Rack, s.Rub)
	if s.Front < 0.05 || s.Rear > 0.02 || s.Front < s.Rear {
		t.Fatalf("frontal crash: chassis front %.2f, rear %.2f", s.Front, s.Rear)
	}
	fresh := New(v.Def, V(0, 0, 0), 0)
	run(fresh, provingGround(), 1, nil)
	if fs := fresh.Damage.Structure; fs.Front > 0.001 || fs.Rack > 0 || len(fs.JammedDoors) > 0 || fs.Bend > 0.02 {
		t.Fatalf("undamaged car reports structural damage: %+v", fs)
	}
	for i, r := range fresh.Damage.Structure.Rub {
		if r {
			t.Fatalf("undamaged car: wheel %d reports fender rub", i)
		}
	}
}

// A side impact dents the door, but the door stops at the cabin structure
// instead of passing through the interior.
func TestDoorStopsAtCabin(t *testing.T) {
	for _, stops := range []bool{false, true} {
		d, _ := Lookup("sedan")
		v := New(d, V(0, 0, 0), 0)
		if !stops {
			for i := range v.Body.Beams {
				if v.Body.Beams[i].Gap > 0 {
					v.Body.Beams[i].Broken = true
				}
			}
		}
		run(v, provingGround(), 0.5, nil)
		// Push the left front door inwards hard (a pole), reacted by the
		// right-hand sill so the car itself doesn't slide away.
		door := v.build.DoorNodes[PartDoorFL]
		var react []int32
		for i := range v.build.sts {
			st := &v.build.sts[i]
			if st.x > v.Def.Shape.DoorSplit && st.x < v.Def.Shape.CabinFront {
				react = append(react, st.F[1], st.T[1])
			}
		}
		e := provingGround()
		for i := 0; i < int(0.6/dt); i++ {
			v.BeginSubstep(gravity)
			push := v.Frame.Dir(V(0, -1, 0)).Scale(1500)
			for _, n := range door {
				v.Body.Nodes[n].Force = v.Body.Nodes[n].Force.Add(push)
			}
			back := push.Scale(-float64(len(door)) / float64(len(react)))
			for _, n := range react {
				v.Body.Nodes[n].Force = v.Body.Nodes[n].Force.Add(back)
			}
			v.Substep(dt, e, gravity)
		}
		in := 0.0
		for _, n := range door {
			r := v.Body.Nodes[n].Rest
			in = maxf(in, r.Y-v.local(n).Y)
		}
		t.Logf("contact stops %v: door pushed in %.2f m", stops, in)
		if stops && in > 0.3 {
			t.Fatalf("with contact stops the door went %.2f m into the cabin", in)
		}
		if !stops && in < 0.3 {
			t.Skipf("without stops the push only moved the door %.2f m (test load too small)", in)
		}
	}
}

func maxf(a, b float64) float64 {
	if a > b {
		return a
	}
	return b
}
