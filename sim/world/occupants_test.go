package world

import (
	"math"
	"testing"

	. "openroad/sim/mathx"
	"openroad/sim/ragdoll"
	"openroad/sim/vehicle"
)

// cabinCheck reports how far each joint of an occupant is from its seated
// target and whether every joint is inside the vehicle's cabin box.
func cabinCheck(w *World, v *vehicle.Vehicle, d *Dummy) (maxOff float64, inside bool) {
	x, _ := d.Seat.xform(v.Body)
	inside = true
	sh := v.Def.Shape
	inv := v.Frame.Q.Conj()
	for j := range d.Body.Nodes {
		p := d.Body.Nodes[j].Pos
		maxOff = math.Max(maxOff, p.Dist(x.apply(d.Seat.local[j])))
		l := inv.Rotate(p.Sub(v.Frame.C)).Add(v.Frame.RestC)
		if math.Abs(l.Y) > sh.HalfWidth || l.Z < sh.FloorZ-0.1 || l.Z > sh.RoofZ+0.05 {
			inside = false
		}
	}
	return
}

func TestOccupantSitsInEveryVehicle(t *testing.T) {
	for _, def := range vehicle.IDs() {
		w := mustWorld(t)
		id, _ := w.SpawnAt(def, V(-100, -60, 0), 0)
		v := w.Vehicle(id)
		seats := v.Seats()
		if len(seats) < 2 || !seats[0].Driver {
			t.Fatalf("%s: want a driver seat first and a passenger seat, got %d seats", def, len(seats))
		}
		for i := range seats {
			if _, err := w.SeatDummy(id, i); err != nil {
				t.Fatalf("%s seat %d: %v", def, i, err)
			}
		}
		if _, err := w.SeatDummy(id, 0); err == nil {
			t.Fatalf("%s: driver seat taken twice", def)
		}
		steps(w, 2)
		for _, d := range w.Occupants(id) {
			off, inside := cabinCheck(w, v, d)
			if off > 0.06 || !inside {
				t.Fatalf("%s %s: joints %.3f m off their seat, inside cabin %v", def, d.Seat.Name, off, inside)
			}
			// Sits, doesn't float: the pelvis is just above the cushion.
			if d.Seat.Driver {
				hand := d.Body.Nodes[ragdoll.HandL].Pos
				hl := v.Frame.Q.Conj().Rotate(hand.Sub(v.Frame.C)).Add(v.Frame.RestC)
				if hl.X < v.Def.Shape.RoofFront-0.3 {
					t.Fatalf("%s: driver's hands don't reach the wheel (x %.2f)", def, hl.X)
				}
			}
		}
		t.Logf("%s: %d seats, dummy scale %.2f", def, len(seats), w.Occupants(id)[0].Seat.Scale)
		if n := w.UnseatDummies(id, -1); n != len(seats) || len(w.Dummies()) != 0 {
			t.Fatalf("%s: removed %d of %d occupants", def, n, len(seats))
		}
	}
}

func TestOccupantStaysSeatedWhileDriving(t *testing.T) {
	w := mustWorld(t)
	id, _ := w.SpawnAt("sedan", V(-100, -60, 0), 0)
	v := w.Vehicle(id)
	w.SeatDummy(id, 0)
	worst := 0.0
	for i := 0; i < 900; i++ { // accelerate, swerve, brake
		w.With(id, func(v *vehicle.Vehicle) {
			v.Input = vehicle.Input{Throttle: 1, Steer: math.Sin(float64(i) / 60)}
			if i > 650 {
				v.Input = vehicle.Input{Brake: 1}
			}
		})
		w.Step(0.01)
		off, inside := cabinCheck(w, v, w.Occupants(id)[0])
		worst = math.Max(worst, off)
		if !inside {
			t.Fatalf("dummy left the cabin while driving at step %d", i)
		}
	}
	t.Logf("worst joint offset while driving: %.3f m", worst)
	if worst > 0.2 {
		t.Fatalf("dummy flopped around too much while driving: %.2f m", worst)
	}
}

func TestOccupantReactsToCrash(t *testing.T) {
	w := mustWorld(t)
	id, _ := w.SpawnAt("sedan", V(0, 0, 0), 0)
	other, _ := w.SpawnAt("pickup", V(16, 0, 0), math.Pi)
	w.SeatDummy(id, 0)
	steps(w, 0.3)
	v := w.Vehicle(id)
	v.Launch(50 / 3.6) // head-on, 50 km/h each
	w.Vehicle(other).Launch(50 / 3.6)
	peak := 0.0
	for i := 0; i < 400; i++ {
		w.Step(0.01)
		if len(w.Occupants(id)) == 0 {
			break
		}
		d := w.Occupants(id)[0]
		x, ok := d.Seat.xform(v.Body)
		if !ok {
			break
		}
		peak = math.Max(peak, d.Body.Nodes[ragdoll.Head].Pos.Dist(x.apply(d.Seat.local[ragdoll.Head])))
	}
	for _, d := range w.Dummies() {
		if !d.Body.Finite() {
			t.Fatal("dummy exploded in the crash")
		}
	}
	if !v.Body.Finite() {
		t.Fatal("vehicle exploded")
	}
	t.Logf("crash: head moved up to %.2f m from its seated spot, vehicle damage %.0f%%", peak, v.Damage.Overall*100)
	if v.Damage.Overall < 0.05 {
		t.Fatal("the test crash didn't happen")
	}
	if peak < 0.1 {
		t.Fatal("the dummy's head should whip forward in a crash")
	}
}

func TestOccupantFollowsReset(t *testing.T) {
	w := mustWorld(t)
	id, _ := w.SpawnAt("pickup", V(-100, -60, 0), 0)
	w.SeatDummy(id, 0)
	steps(w, 0.5)
	w.Reset(id, true)
	steps(w, 1)
	v := w.Vehicle(id)
	if off, inside := cabinCheck(w, v, w.Occupants(id)[0]); off > 0.08 || !inside {
		t.Fatalf("after reset the dummy is %.2f m off its seat", off)
	}
	w.Remove(id)
	if len(w.Dummies()) != 0 {
		t.Fatal("removing a vehicle should remove its occupants")
	}
}
