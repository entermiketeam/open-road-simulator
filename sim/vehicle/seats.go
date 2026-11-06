package vehicle

import (
	"math"

	. "openroad/sim/mathx"
	"openroad/sim/ragdoll"
)

// Seat is a place a crash test dummy can sit, in the vehicle's rest
// coordinates, derived from the same geometry the interior is built from
// (seat cushions, seat backs, steering wheel and pedals; see interior.go).
type Seat struct {
	Name   string `json:"name"` // driver | passenger | rear_left | rear_right
	Driver bool   `json:"driver"`
	Spec   ragdoll.SeatSpec
	// Anchor is the body structure the seat is mounted on (three nodes):
	// an occupant follows it, including when the body deforms.
	Anchor [3]int32
}

// steering-wheel radius per interior style (matches interior.go).
var wheelRadius = map[string]float64{"vintage": 0.2, "sport": 0.17, "work": 0.21, "offroad": 0.19, "commercial": 0.23, "micro": 0.19, "cabover": 0.24, "hauler": 0.25, "tipper": 0.25, "fire": 0.24, "city": 0.18, "estate": 0.19, "bus": 0.26}

const seatRecline = 0.25 // matches the seat backs' tilt

// Seats lists the vehicle's seats, driver first. Rear seats exist only on
// four-door bodies with room for legs behind the front seats.
func (v *Vehicle) Seats() []Seat {
	def := v.Def
	if def.Category == CategoryTrailer || v.noSeats {
		return nil
	}
	sh := def.Shape
	l := def.Look
	eye := eyePoint(sh)
	floor := cabFloor(sh) + 0.06
	commercial := baseStyle(l.Interior) == "commercial"

	// A row of seats whose cushions are centred at x = cx - 0.05 (as the
	// interior's front seats are), with the head near eyeZ.
	seat := func(name string, cx, y, eyeZ float64, driver bool) Seat {
		cushionTop := floor + 0.30
		pelvis := V(cx-0.14, y, cushionTop+0.02)
		// Scale the dummy so its head sits at the eye point: cabins differ.
		scale := Clamp((eyeZ-pelvis.Z)/(0.72*math.Cos(seatRecline)), 0.7, 1)
		s := ragdoll.SeatSpec{Pelvis: pelvis, Recline: seatRecline, Scale: scale}
		for i, side := range []float64{1, -1} {
			s.Heels[i] = V(cx+0.36*scale+0.06, y+side*0.12*scale, floor+0.05*scale)
		}
		if driver { // hands on the rim at a quarter to three
			wc := V(eye.X+0.42, eye.Y, eye.Z-0.3)
			if commercial {
				wc = V(eye.X+0.38, eye.Y, eye.Z-0.38)
			}
			r := wheelRadius[l.Interior]
			if r == 0 {
				r = 0.2
			}
			wc.Y = y
			for i, side := range []float64{1, -1} {
				s.Hands[i] = wc.Add(V(-0.03, side*r*0.85, 0.02))
			}
		} else { // hands resting on the thighs
			for i, side := range []float64{1, -1} {
				s.Hands[i] = V(cx+0.12, y+side*0.12*scale, cushionTop+0.14*scale)
			}
		}
		return Seat{Name: name, Driver: driver, Spec: s, Anchor: v.seatAnchorAt(cx, y)}
	}
	passengerY := -eye.Y
	if commercial {
		passengerY = -eye.Y + 0.03
	}
	seats := []Seat{
		seat("driver", eye.X, eye.Y, eye.Z, true),
		seat("passenger", eye.X, passengerY, eye.Z, false),
	}
	if sh.FourDoor {
		rx := sh.DoorSplit - 0.45 // rear bench cushion centre (interior.go)
		frontSeatBase := eye.X - 0.46
		if frontSeatBase-(rx+0.05) > 0.55 { // legroom for knees and feet
			ez := math.Min(sh.RoofZ-0.2, sh.BeltZ+0.36)
			seats = append(seats, seat("rear_left", rx+0.05, 0.38, ez, false), seat("rear_right", rx+0.05, -0.38, ez, false))
		}
	}
	return seats
}

// seatAnchorAt is the anchor an occupant at (x, y) sits on: the rail nodes
// of the physical seat there (cabin.go), so a dummy moves with its seat
// when the seat bends or is torn off its rails.
func (v *Vehicle) seatAnchorAt(x, y float64) [3]int32 {
	if cb := v.build.Cabin; cb != nil && len(cb.seats) > 0 {
		best, bi := math.Inf(1), -1
		for i, sa := range cb.seats {
			if d := math.Hypot(sa.x-x, sa.y-y); d < best {
				best, bi = d, i
			}
		}
		return cb.seats[bi].anchor()
	}
	return v.build.seatAnchor(x - 0.1)
}

// seatAnchor returns the three body nodes of the structural station
// nearest x, without registering a decor anchor.
func (bb *BodyBuild) seatAnchor(x float64) [3]int32 {
	best, bi := math.Inf(1), 1
	for i := 1; i < len(bb.sts)-1; i++ {
		if d := math.Abs(bb.sts[i].x - x); d < best {
			best, bi = d, i
		}
	}
	s := &bb.sts[bi]
	return [3]int32{s.F[0], s.F[1], s.T[0]}
}
