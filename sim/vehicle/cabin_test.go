package vehicle

import (
	"math"
	"testing"

	. "openroad/sim/mathx"
)

// interiorWork is the plastic work absorbed by a part's beams (J).
func partWork(v *Vehicle, p Part) float64 {
	w := 0.0
	for _, b := range v.Body.Beams {
		if Part(b.Part) == p {
			w += b.PlasticWork
		}
	}
	return w
}

// crashFrom drives a car into the wall at kmh: forwards, or backwards
// (rear impact) when rear is set.
func crashFrom(t *testing.T, id string, kmh float64, rear bool) *Vehicle {
	e := provingGround()
	yaw, sp := 0.0, kmh/3.6
	if rear {
		yaw, sp = math.Pi, -kmh/3.6
	}
	v := spawn(t, id, V(90, 20, 0), yaw)
	run(v, e, 0.5, nil)
	v.Launch(sp)
	run(v, e, 2.5, nil)
	assertFinite(t, v)
	return v
}

// interiorInside reports the lowest interior node relative to the cabin
// floor and the widest one relative to the body side (body frame).
func interiorInside(v *Vehicle) (minZ, maxY float64) {
	cb := v.build.Cabin
	minZ, maxY = math.Inf(1), 0
	var ns []int32
	ns = append(ns, cb.dash...)
	ns = append(ns, cb.column[:]...)
	ns = append(ns, cb.console...)
	for _, sa := range cb.seats {
		ns = append(ns, sa.base[:]...)
		ns = append(ns, sa.back[:]...)
	}
	for _, n := range ns {
		l := v.local(n)
		minZ = math.Min(minZ, l.Z-v.Def.Shape.FloorZ)
		maxY = math.Max(maxY, math.Abs(l.Y)-v.Def.Shape.HalfWidth)
	}
	return
}

// The interior takes damage by impact direction: a frontal crash loads the
// dashboard and collapses the steering column, a rear impact bends the
// seat backs (the recliners), and everything stays inside the cabin.
func TestInteriorDamageByDirection(t *testing.T) {
	f := crashFrom(t, "sedan", 120, false)
	r := crashFrom(t, "sedan", 90, true)
	f90 := crashFrom(t, "sedan", 90, false)
	seatW := func(v *Vehicle) float64 { return partWork(v, PartSeatL) + partWork(v, PartSeatR) }
	t.Logf("frontal: dash %.1f J, column %.1f J (collapse %.3f m), seats %.1f J, cabin frame %.2f; rear: dash %.1f J, seats %.1f J",
		partWork(f, PartDash), partWork(f, PartColumn), f.Damage.Structure.ColumnCollapse, seatW(f), f.Damage.Parts[PartFrame],
		partWork(r, PartDash), seatW(r))
	if partWork(f, PartDash)+partWork(f, PartColumn) < 1 {
		t.Fatal("a 120 km/h frontal crash left the dashboard and steering column untouched")
	}
	if seatW(r) <= seatW(f90) || seatW(r) < 1 {
		t.Fatalf("a 90 km/h rear impact should bend the seats more than a frontal one (rear %.1f J, front %.1f J)", seatW(r), seatW(f90))
	}
	if partWork(r, PartColumn)+partWork(r, PartDash) > partWork(f, PartColumn)+partWork(f, PartDash) {
		t.Fatal("the dash and column suffered more in the rear impact than in the frontal one")
	}
	for _, v := range []*Vehicle{f, r} {
		if z, y := interiorInside(v); z < -0.05 || y > 0.05 {
			t.Fatalf("interior left the cabin: %.2f m below the floor line, %.2f m outside the side", -z, y)
		}
	}
}

// A side pole impact (as the crash tests do: the car slid sideways into a
// pole at the driver's door at 32 km/h): the door caves in onto the cabin
// structure, the floor and its cross members deform, the intruding door
// loads the near seat more than the far one, and the driver's door jams.
func TestInteriorSideImpact(t *testing.T) {
	e := provingGround()
	// Left side towards the pole at (110, -30), level with the driver's
	// seat (as the crash test aligns it with the driver's head).
	d, _ := Lookup("sedan")
	sx := eyePoint(d.Shape).X - 0.05
	v := spawn(t, "sedan", V(108.1, -30+sx, 0), -math.Pi/2)
	run(v, e, 0.5, nil)
	side := V(32/3.6, 0, 0)
	for i := range v.Body.Nodes {
		v.Body.Nodes[i].Vel = v.Body.Nodes[i].Vel.Add(side)
	}
	run(v, e, 2, nil)
	assertFinite(t, v)
	l, r := partWork(v, PartSeatL), partWork(v, PartSeatR)
	s := v.Damage.Structure
	t.Logf("side impact: cabin frame %.2f (%.0f J), door FL %.2f, near seat %.1f J, far seat %.1f J, intrusion %.2f m, jammed %v",
		v.Damage.Parts[PartFrame], v.Body.PartWork[PartFrame], v.Damage.Parts[PartDoorFL], l, r, s.Intrusion, s.JammedDoors)
	if v.Body.PartWork[PartFrame] < 20 {
		t.Fatal("the cabin structure did not deform")
	}
	if l <= r {
		t.Fatalf("the near seat (%.1f J) should take more than the far one (%.1f J)", l, r)
	}
	jam := false
	for _, j := range s.JammedDoors {
		jam = jam || j == "door_fl"
	}
	if !jam {
		t.Fatal("the crushed driver's door is not jammed")
	}
}

// A fitted roll cage is structure, not decoration: its tubes carry load
// between the floor and the roof, so the roof deflects noticeably less
// under the same load. (This body's roof is very strong: 250 kN spread
// over it bends it only a few centimetres, elastically.)
func TestRollCageHoldsTheRoof(t *testing.T) {
	sink := func(cage bool) float64 {
		d, _ := Lookup("sedan")
		c := copyDef(d)
		if cage {
			c.Look.Extras = append(c.Look.Extras, "roll_cage")
		}
		v := New(c, V(0, 0, 0), 0)
		e := provingGround()
		run(v, e, 0.5, nil)
		var roof []int32
		for i, n := range v.Body.Nodes {
			if Part(n.Part) == PartRoof && !v.build.attached[int32(i)] {
				roof = append(roof, int32(i))
			}
		}
		z0 := 0.0
		for _, n := range roof {
			z0 += v.local(n).Z
		}
		for i := 0; i < int(0.8/dt); i++ {
			v.BeginSubstep(gravity)
			for _, n := range roof {
				v.Body.Nodes[n].Force = v.Body.Nodes[n].Force.Add(V(0, 0, -250000/float64(len(roof))))
			}
			v.Substep(dt, e, gravity)
		}
		z1 := 0.0
		for _, n := range roof {
			z1 += v.local(n).Z
		}
		return (z0 - z1) / float64(len(roof))
	}
	without, with := sink(false), sink(true)
	t.Logf("roof deflection under 250 kN: %.3f m without cage, %.3f m with", without, with)
	if with > 0.85*without {
		t.Fatalf("the roll cage carries no load: %.3f vs %.3f m", with, without)
	}
}

// A seat torn off its rails stays in the cabin under hard braking and
// bumps (caged by the structure), and the dummy seat follows the seat.
func TestLooseSeatStaysInside(t *testing.T) {
	e := provingGround()
	v := spawn(t, "sedan", V(-130, 0, 0), 0)
	run(v, e, 1, nil)
	if a := v.Seats()[0].Anchor; Part(v.Body.Nodes[a[0]].Part) != PartSeatL {
		t.Fatalf("the driver's dummy is anchored to %s, not to the seat", Part(v.Body.Nodes[a[0]].Part))
	}
	for _, id := range v.build.MountBeams[PartSeatL] {
		v.Body.Beams[id].Broken = true
		v.Body.BrokenCount++
	}
	v.Launch(20)
	run(v, e, 2, func(float64) { v.Input.Throttle = 0.3 })
	run(v, e, 2, func(float64) { v.Input.Brake = 1 })
	if len(v.TakeDetached()) > 0 {
		t.Fatal("the loose seat was shed as a separate piece")
	}
	found := false
	for _, s := range v.Damage.Structure.LooseSeats {
		found = found || s == "seat_l"
	}
	if !found {
		t.Fatal("the loose seat is not reported")
	}
	if z, y := interiorInside(v); z < -0.05 || y > 0.05 {
		t.Fatalf("the loose seat left the cabin: %.2f below the floor, %.2f outside", -z, y)
	}
}

// An undamaged car reports no structural or interior damage, and its
// steering works.
func TestNoPhantomDamage(t *testing.T) {
	e := provingGround()
	for _, id := range []string{"sedan", "sparrow", "truck_dump", "bus", "kx_modern"} {
		v := spawn(t, id, V(-130, 0, 0), 0)
		run(v, e, 1.5, nil)
		v.Launch(12)
		run(v, e, 3, func(tt float64) { v.Input.Throttle = 0.3; v.Input.Steer = math.Sin(tt) })
		s := v.Damage.Structure
		if s.Rack > 0 || len(s.JammedDoors) > 0 || s.SteeringLost || len(s.LooseSeats) > 0 || s.Interior > 0.02 {
			t.Fatalf("%s reports damage it hasn't got: %+v", id, s)
		}
	}
}
