package world

import (
	"math"
	"testing"

	. "openroad/sim/mathx"
	"openroad/sim/vehicle"
)

// hitchGap is the distance between a truck's hitch and its trailer's eye.
func hitchGap(w *World, truck, trailer int32) float64 {
	var h, c Vec3
	w.With(truck, func(v *vehicle.Vehicle) { h = v.Body.Nodes[v.HitchNode()].Pos })
	w.With(trailer, func(v *vehicle.Vehicle) { c = v.Body.Nodes[v.CouplingNode()].Pos })
	return h.Dist(c)
}

func pose(w *World, id int32) (yaw, speed float64, pos Vec3) {
	w.With(id, func(v *vehicle.Vehicle) {
		f := v.Frame.Dir(V(1, 0, 0))
		yaw, speed, pos = math.Atan2(f.Y, f.X), v.ForwardSpeed(), v.Frame.C
	})
	return
}

func angleDiff(a, b float64) float64 { return math.Abs(math.Remainder(a-b, 2*math.Pi)) }

// A parked trailer stands on its jockey wheel; cars cannot hitch it; every
// truck can, and the trailer then follows through driving, turning, braking
// and reversing, until it is unhitched and stays where it was left.
func TestTrucksTowTheTrailer(t *testing.T) {
	trailerID := vehicle.TrailerIDs()[0]
	for _, truck := range []string{"truck_conventional", "truck_cabover", "truck_fire"} {
		t.Run(truck, func(t *testing.T) {
			w := mustWorld(t)
			tr, err := w.SpawnAt(truck, V(-130, -85, 0), 0)
			if err != nil {
				t.Fatal(err)
			}
			steps(w, 1)
			tl, err := w.SpawnTrailer(trailerID, tr)
			if err != nil {
				t.Fatal(err)
			}
			car, _ := w.SpawnAt("sedan", V(-130, -60, 0), 0)
			steps(w, 2)
			var standZ, restZ float64
			w.With(tl, func(v *vehicle.Vehicle) {
				n := v.Body.Nodes[v.CouplingNode()]
				standZ, restZ = n.Pos.Z-w.Env.Terrain.Height(n.Pos.X, n.Pos.Y), n.Rest.Z
			})
			if math.Abs(standZ-restZ) > 0.12 {
				t.Fatalf("parked trailer: eye at %.2f m, want about %.2f (jockey wheel)", standZ, restZ)
			}
			if _, err := w.Hitch(car); err != ErrNotTruck {
				t.Fatalf("a car must not hitch the trailer (err %v)", err)
			}
			if got, err := w.Hitch(tr); err != nil || got != tl {
				t.Fatalf("hitch: %v %v", got, err)
			}
			steps(w, 2.5)
			if g := hitchGap(w, tr, tl); g > 0.05 {
				t.Fatalf("eye not on the hitch after coupling: gap %.2f m", g)
			}

			drive := func(sec float64, in vehicle.Input) (maxGap float64) {
				for i := 0; i < int(sec*100); i++ {
					w.With(tr, func(v *vehicle.Vehicle) { v.Input = in })
					w.Step(0.01)
					maxGap = math.Max(maxGap, hitchGap(w, tr, tl))
				}
				return
			}
			if g := drive(7, vehicle.Input{Throttle: 0.6}); g > 0.08 {
				t.Fatalf("hitch stretched %.2f m while pulling away", g)
			}
			ty, tsp, _ := pose(w, tr)
			ly, lsp, _ := pose(w, tl)
			if tsp < 6 || math.Abs(tsp-lsp) > 0.6 || angleDiff(ty, ly) > 0.1 {
				t.Fatalf("straight pull: truck %.1f m/s, trailer %.1f m/s, articulation %.2f rad", tsp, lsp, angleDiff(ty, ly))
			}
			if g := drive(6, vehicle.Input{Throttle: 0.3, Steer: 0.7}); g > 0.1 {
				t.Fatalf("hitch stretched %.2f m in a turn", g)
			}
			ty, _, _ = pose(w, tr)
			ly, _, _ = pose(w, tl)
			if a := angleDiff(ty, ly); a < 0.15 || a > 0.9 {
				t.Fatalf("in a steady turn the trailer should trail inside the truck's path: articulation %.2f rad", a)
			}
			// Brake to a stop (released at a standstill: holding it would engage reverse).
			for i := 0; i < 1000; i++ {
				if _, sp, _ := pose(w, tr); math.Abs(sp) < 0.2 {
					break
				}
				if g := drive(0.01, vehicle.Input{Brake: 1}); g > 0.12 {
					t.Fatalf("hitch stretched %.2f m braking", g)
				}
			}
			var trailerBrake float64
			w.With(tl, func(v *vehicle.Vehicle) { trailerBrake = v.Input.Brake })
			drive(1.5, vehicle.Input{Handbrake: 1})
			if _, sp, _ := pose(w, tl); math.Abs(sp) > 0.3 || trailerBrake < 0.5 {
				t.Fatalf("braking: trailer speed %.1f, trailer brake %.1f (should follow the truck's)", sp, trailerBrake)
			}
			// Reverse (arcade reverse: hold the brake at a standstill).
			if g := drive(4, vehicle.Input{Brake: 0.4}); g > 0.12 {
				t.Fatalf("hitch stretched %.2f m reversing", g)
			}
			if _, sp, _ := pose(w, tl); sp > -0.3 {
				t.Fatalf("trailer should be pushed backwards, speed %.2f", sp)
			}
			drive(3, vehicle.Input{Throttle: 0, Brake: 0, Handbrake: 1})
			if w.Coupled(tr) != tl {
				t.Fatal("trailer came off during normal driving")
			}
			for _, id := range []int32{tr, tl} {
				w.With(id, func(v *vehicle.Vehicle) {
					if !v.Body.Finite() || v.Exploded {
						t.Fatalf("%d exploded", id)
					}
				})
			}
			// Unhitch: the trailer stays and stands on its jockey wheel.
			if w.Unhitch(tr) != tl {
				t.Fatal("unhitch")
			}
			_, _, p0 := pose(w, tl)
			drive(4, vehicle.Input{Throttle: 0.6})
			_, _, p1 := pose(w, tl)
			if d := p1.Dist(p0); d > 0.5 {
				t.Fatalf("unhitched trailer followed the truck %.2f m", d)
			}
			if g := hitchGap(w, tr, tl); g < 5 {
				t.Fatalf("truck should have driven away from the trailer (gap %.1f m)", g)
			}
		})
	}
}

// A hitch tears loose when a crash overloads it.
func TestHitchBreaksInCrash(t *testing.T) {
	w := mustWorld(t)
	tr, _ := w.SpawnAt("truck_cabover", V(-130, -85, 0), 0)
	steps(w, 1)
	tl, _ := w.SpawnTrailer(vehicle.TrailerIDs()[0], tr)
	steps(w, 0.5)
	if _, err := w.Hitch(tr); err != nil {
		t.Fatal(err)
	}
	steps(w, 2)
	w.With(tl, func(v *vehicle.Vehicle) { // yank the trailer away violently
		for i := range v.Body.Nodes {
			v.Body.Nodes[i].Vel = V(-40, 0, 0)
		}
	})
	steps(w, 0.5)
	if w.Coupled(tr) != 0 {
		t.Fatal("hitch survived a 40 m/s yank")
	}
}
