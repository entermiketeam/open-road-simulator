package vehicle

import (
	"math"
	"testing"

	. "openroad/sim/mathx"
)

// linerWork is the plastic work absorbed by a liner's beams (J).
func linerWork(v *Vehicle, p Part) float64 {
	w := 0.0
	for _, b := range v.Body.Beams {
		if Part(b.Part) == p {
			w += b.PlasticWork
		}
	}
	return w
}

// Every vehicle has a liner in each wheel arch, carried by the body, and
// the tyre never touches it in normal driving: parked, at full steering
// lock, and over washboard and bumps.
func TestLinersClearTheTyres(t *testing.T) {
	e := provingGround()
	for _, id := range IDs() {
		v := spawn(t, id, V(-130, 0, 0), 0)
		for i, w := range v.Wheels {
			if len(w.liner) == 0 {
				t.Fatalf("%s wheel %d has no arch liner", id, i)
			}
		}
		run(v, e, 1.5, nil)
		touch := 0.0
		v.Launch(12)
		run(v, e, 4, func(tt float64) {
			v.Input.Throttle = 0.3
			v.Input.Steer = math.Sin(tt * 1.5) // lock to lock
			for _, w := range v.Wheels {
				touch = math.Max(touch, math.Abs(w.linerAx))
			}
		})
		for _, p := range []Part{PartLinerFL, PartLinerFR, PartLinerRL, PartLinerRR} {
			if v.Damage.Detached[p] && !v.removedPart[p] {
				t.Fatalf("%s: %s came off in normal driving", id, p)
			}
		}
		if touch > 300 {
			t.Fatalf("%s: the tyres press on their liners with %.0f N in normal driving", id, touch)
		}
	}
}

// A frontal crash pushes the arch structure into the front liners: they
// dent (plastic work) and press on the tyres; the rear liners are untouched.
func TestLinersDeformInACrash(t *testing.T) {
	v := crash(t, "sedan", 60)
	fl, rl := linerWork(v, PartLinerFL)+linerWork(v, PartLinerFR), linerWork(v, PartLinerRL)+linerWork(v, PartLinerRR)
	t.Logf("front liners absorbed %.1f J, rear %.2f J; damage FL %.2f FR %.2f; detached FL %v",
		fl, rl, v.Damage.Parts[PartLinerFL], v.Damage.Parts[PartLinerFR], v.Damage.Detached[PartLinerFL])
	if fl < 0.5 || v.Damage.Parts[PartLinerFL]+v.Damage.Parts[PartLinerFR] < 0.05 {
		t.Fatalf("front liners not deformed: %.2f J", fl)
	}
	if rl > fl/4 {
		t.Fatalf("rear liners damaged more than expected: %.2f J vs front %.2f J", rl, fl)
	}
}

// A corner whose suspension has collapsed lets the wheel ride up into the
// arch: the tyre hits the liner, dents it and rubs it as it turns.
func TestCollapsedCornerHitsLiner(t *testing.T) {
	e := provingGround()
	v := spawn(t, "sedan", V(-130, 0, 0), 0)
	run(v, e, 1, nil)
	v.Wheels[0].Broken = true
	peak := 0.0
	v.Launch(10)
	run(v, e, 4, func(float64) {
		v.Input.Throttle = 0.3
		peak = math.Max(peak, -v.Wheels[0].linerAx)
	})
	assertFinite(t, v)
	work := linerWork(v, PartLinerFL)
	t.Logf("collapsed FL corner: peak liner load %.0f N, liner work %.2f J, damage %.2f, other liners %.2f J",
		peak, work, v.Damage.Parts[PartLinerFL], linerWork(v, PartLinerRR))
	if peak < 50 || work < 0.05 {
		t.Fatalf("collapsed wheel did not hit its liner (peak %.0f N, %.2f J)", peak, work)
	}
	if linerWork(v, PartLinerRR) > 0.01 {
		t.Fatal("an intact corner's liner was damaged")
	}
}

// A liner whose clips have failed falls out as a loose piece, keeps its
// shape and comes to rest on the ground: it doesn't vanish, explode or
// sink through the surface.
func TestTornLinerFallsOut(t *testing.T) {
	e := provingGround()
	v := spawn(t, "sedan", V(-130, 0, 0), 0)
	run(v, e, 1, nil)
	for _, id := range v.build.MountBeams[PartLinerFL] { // the clips let go
		v.Body.Beams[id].Broken = true
		v.Body.BrokenCount++
	}
	run(v, e, 0.2, nil)
	var piece *DetachedPiece
	for _, p := range v.TakeDetached() {
		if p.Name == "liner_fl" {
			p := p
			piece = &p
		}
	}
	if piece == nil {
		t.Fatal("the unclipped liner did not come out as a piece")
	}
	if !v.Damage.Detached[PartLinerFL] {
		t.Fatal("the damage report does not show the liner as lost")
	}
	if len(piece.Body.Tris) == 0 {
		t.Fatal("the loose liner has no surface (it would be invisible)")
	}
	stepPieces([]DetachedPiece{*piece}, 3)
	for _, n := range piece.Body.Nodes {
		g := e.Terrain.Height(n.Pos.X, n.Pos.Y)
		if !n.Pos.IsFinite() || n.Pos.Z < g-0.02 || n.Pos.Z > g+1.5 {
			t.Fatalf("loose liner node at %.2f m (ground %.2f)", n.Pos.Z, g)
		}
	}
}

// A liner left hanging by one clip drops onto the spinning tyre, which
// drags it round, tears it apart and rips it out of the arch: it comes off
// as a loose piece (it doesn't vanish), without flinging anything about.
func TestHangingLinerIsRippedOut(t *testing.T) {
	e := provingGround()
	v := spawn(t, "sedan", V(-130, 0, 0), 0)
	run(v, e, 1, nil)
	for _, id := range v.build.MountBeams[PartLinerFL] { // all but the front clip fail
		if bm := &v.Body.Beams[id]; v.Body.Nodes[bm.A].Rest.X < v.Def.Shape.Wheelbase/2+0.3 {
			bm.Broken = true
		}
	}
	v.Launch(15)
	var pieces []DetachedPiece
	run(v, e, 6, func(float64) {
		v.Input.Throttle = 0.4
		pieces = append(pieces, v.TakeDetached()...)
	})
	assertFinite(t, v)
	got := false
	for _, p := range pieces {
		if p.Name == "liner_fl" {
			got = true
			for _, n := range p.Body.Nodes {
				if n.Vel.Len() > 40 {
					t.Fatalf("a liner piece flew off at %.0f m/s", n.Vel.Len())
				}
			}
		}
	}
	t.Logf("liner work %.0f J, damage %.2f, detached %v, %d pieces, speed %.0f km/h", linerWork(v, PartLinerFL), v.Damage.Parts[PartLinerFL], v.Damage.Detached[PartLinerFL], len(pieces), v.ForwardSpeed()*3.6)
	if !got || !v.Damage.Detached[PartLinerFL] {
		t.Fatal("the tyre did not rip the hanging liner out")
	}
	if v.ForwardSpeed()*3.6 < 40 {
		t.Fatalf("the car was held back to %.0f km/h", v.ForwardSpeed()*3.6)
	}
}
