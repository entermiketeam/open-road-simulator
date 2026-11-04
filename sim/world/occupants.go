package world

import (
	"fmt"

	. "openroad/sim/mathx"
	"openroad/sim/ragdoll"
	"openroad/sim/softbody"
	"openroad/sim/vehicle"
)

// Occupant ties a crash test dummy to a vehicle seat. Every joint is held
// near its seated position, measured from the seat's mounting structure, by
// a damped, force-limited spring:
//   - pelvis, hips and chest: the seat and the seat belt, strong (~35 g);
//   - shoulders, head and limbs: weak "muscles" (~3-6 g) that keep the
//     dummy sitting naturally through normal driving, so in a crash the
//     head whips and the arms and legs fly before being pulled back.
//
// Displacements beyond a joint's travel stiffen sharply, so nothing leaves
// the cabin. Reaction forces act on the seat mounts. The dummy does not
// collide with its own vehicle's skin (it sits inside it); it does collide
// with the ground, props and other vehicles.
type Occupant struct {
	Vehicle int32                   `json:"vehicle"`
	Seat    int                     `json:"seat"`
	Name    string                  `json:"name"`
	Driver  bool                    `json:"driver"`
	Scale   float64                 `json:"scale"`
	local   [ragdoll.NumJoints]Vec3 // seated joint positions, vehicle rest coords
	anchor  [3]int32
	restA   [3]Vec3
}

// joint spring tuning: natural frequency (rad/s), force cap (g × joint
// mass) and travel before the spring stiffens (m).
type seatSpring struct{ omega, capG, travel float64 }

var seatSprings = func() (s [ragdoll.NumJoints]seatSpring) {
	belt := seatSpring{28, 35, 0.12}
	for j := range s {
		s[j] = seatSpring{9, 4, 0.4} // limbs
	}
	for _, j := range []int{ragdoll.Pelvis, ragdoll.HipL, ragdoll.HipR, ragdoll.Chest} {
		s[j] = belt
	}
	for _, j := range []int{ragdoll.ShoulderL, ragdoll.ShoulderR, ragdoll.Neck} {
		s[j] = seatSpring{16, 10, 0.25} // the belt's shoulder strap
	}
	s[ragdoll.Head] = seatSpring{10, 5, 0.35}
	for _, j := range []int{ragdoll.HeelL, ragdoll.HeelR, ragdoll.ToeL, ragdoll.ToeR} {
		s[j] = seatSpring{12, 6, 0.3}
	}
	return
}()

// basis returns an orthonormal frame from three points.
func basis(a, b, c Vec3) (Vec3, Vec3, Vec3) {
	e1 := b.Sub(a).Norm()
	e3 := e1.Cross(c.Sub(a)).Norm()
	return e1, e3.Cross(e1), e3
}

// seatXform maps vehicle rest coordinates to world through the seat mount.
type seatXform struct {
	p0, r0                 Vec3
	w1, w2, w3, r1, r2, r3 Vec3
	vel                    Vec3
}

func (o *Occupant) xform(b *softbody.Body) (seatXform, bool) {
	var x seatXform
	n := b.Nodes
	for _, i := range o.anchor {
		if int(i) >= len(n) || n[i].Disabled {
			return x, false
		}
	}
	a, bb, c := n[o.anchor[0]], n[o.anchor[1]], n[o.anchor[2]]
	x.p0, x.r0 = a.Pos, o.restA[0]
	x.w1, x.w2, x.w3 = basis(a.Pos, bb.Pos, c.Pos)
	x.r1, x.r2, x.r3 = basis(o.restA[0], o.restA[1], o.restA[2])
	x.vel = a.Vel.Add(bb.Vel).Add(c.Vel).Scale(1.0 / 3)
	return x, true
}

func (x *seatXform) apply(local Vec3) Vec3 {
	d := local.Sub(x.r0)
	u, v, w := d.Dot(x.r1), d.Dot(x.r2), d.Dot(x.r3)
	return x.p0.Add(x.w1.Scale(u)).Add(x.w2.Scale(v)).Add(x.w3.Scale(w))
}

// seatForces applies one substep of seat forces between a dummy and its
// vehicle body.
func seatForces(o *Occupant, dummy, car *softbody.Body, g float64) {
	x, ok := o.xform(car)
	if !ok {
		return
	}
	var reaction Vec3
	for j := range dummy.Nodes {
		n := &dummy.Nodes[j]
		sp := seatSprings[j]
		k := n.Mass * sp.omega * sp.omega
		c := 2 * 0.8 * n.Mass * sp.omega
		d := x.apply(o.local[j]).Sub(n.Pos)
		f := d.Scale(k).Add(x.vel.Sub(n.Vel).Scale(c))
		if cap := n.Mass * sp.capG * g; f.Len() > cap {
			f = f.Scale(cap / f.Len())
		}
		if over := d.Len() - sp.travel; over > 0 { // end of travel: a hard stop
			f = f.Add(d.Norm().Scale(over * k * 60))
		}
		f = f.Add(V(0, 0, n.Mass*g)) // the seat carries the dummy's weight
		n.Force = n.Force.Add(f)
		reaction = reaction.Sub(f)
	}
	for _, i := range o.anchor {
		car.Nodes[i].Force = car.Nodes[i].Force.Add(reaction.Scale(1.0 / 3))
	}
}

// SeatDummy puts a crash test dummy in a seat of a vehicle and returns its
// id. It fails if the seat doesn't exist or is taken.
func (w *World) SeatDummy(vehicleID int32, seat int) (int32, error) {
	w.mu.Lock()
	defer w.mu.Unlock()
	v := w.find(vehicleID)
	if v == nil {
		return 0, fmt.Errorf("no vehicle %d", vehicleID)
	}
	seats := v.Seats()
	if seat < 0 || seat >= len(seats) {
		return 0, fmt.Errorf("%s has no seat %d", v.Def.Name, seat)
	}
	for _, d := range w.dummies {
		if d.Seat != nil && d.Seat.Vehicle == vehicleID && d.Seat.Seat == seat {
			return 0, fmt.Errorf("the %s seat is taken", seats[seat].Name)
		}
	}
	s := seats[seat]
	o := &Occupant{Vehicle: vehicleID, Seat: seat, Name: s.Name, Driver: s.Driver, Scale: s.Spec.Scale,
		local: ragdoll.SeatedPose(s.Spec), anchor: s.Anchor}
	for i, n := range s.Anchor {
		o.restA[i] = v.Body.Nodes[n].Rest
	}
	x, ok := o.xform(v.Body)
	if !ok {
		return 0, fmt.Errorf("the %s seat is gone", s.Name)
	}
	var pose [ragdoll.NumJoints]Vec3
	for j := range pose {
		pose[j] = x.apply(o.local[j])
	}
	body := ragdoll.NewSeated(pose, s.Spec.Scale)
	for i := range body.Nodes {
		body.Nodes[i].Vel = x.vel
	}
	w.nextObj++
	w.dummies = append(w.dummies, &Dummy{ID: w.nextObj, Body: body, Seat: o})
	w.sleepOf(v).wake()
	if len(w.dummies) > MaxDummies {
		w.dummies = w.dummies[1:]
	}
	return w.nextObj, nil
}

// UnseatDummies removes the dummies sitting in a vehicle (seat < 0: all).
// It returns how many were removed.
func (w *World) UnseatDummies(vehicleID int32, seat int) int {
	w.mu.Lock()
	defer w.mu.Unlock()
	return w.removeOccupants(vehicleID, seat)
}

func (w *World) removeOccupants(vehicleID int32, seat int) int {
	kept, n := w.dummies[:0], 0
	for _, d := range w.dummies {
		if d.Seat != nil && d.Seat.Vehicle == vehicleID && (seat < 0 || d.Seat.Seat == seat) {
			n++
			continue
		}
		kept = append(kept, d)
	}
	w.dummies = kept
	return n
}

// Occupants returns the dummies seated in a vehicle.
func (w *World) Occupants(vehicleID int32) []*Dummy {
	w.mu.Lock()
	defer w.mu.Unlock()
	var out []*Dummy
	for _, d := range w.dummies {
		if d.Seat != nil && d.Seat.Vehicle == vehicleID {
			out = append(out, d)
		}
	}
	return out
}

// reseat puts a vehicle's occupants back in their seats (after a reset).
func (w *World) reseat(v *vehicle.Vehicle) {
	for _, d := range w.dummies {
		o := d.Seat
		if o == nil || o.Vehicle != v.ID {
			continue
		}
		x, ok := o.xform(v.Body)
		if !ok {
			continue
		}
		for j := range d.Body.Nodes {
			d.Body.Nodes[j].Pos, d.Body.Nodes[j].Vel = x.apply(o.local[j]), Vec3{}
		}
		d.asleep, d.still = false, 0
	}
}
