package env

import (
	"math"
	"sort"

	. "openroad/sim/mathx"
)

// Road network for traffic: junctions where roads cross, meet or join,
// lanes, speed limits, traffic-light timing and painted road markings.
// Everything is derived from the roads a map was built with, so every map
// (and every future map) gets a network.
//
// Traffic keeps to the right. A road wider than LaneWidth*2 has
// floor(width/2/LaneWidth) lanes each way; narrower roads are driven as a
// single lane each way, and tracks narrower than 5 m as one shared lane
// just right of the centre.

// LaneWidth is the nominal lane width (m).
const LaneWidth = 3.5

// Road kinds (set by map builders; guessed from width and surface otherwise).
const (
	KindHighway   = "highway"
	KindBoulevard = "boulevard"
	KindAvenue    = "avenue"
	KindStreet    = "street"
	KindRural     = "rural"
	KindMountain  = "mountain"
	KindGravel    = "gravel"
	KindTrack     = "track" // dirt trail
	KindCircuit   = "circuit"
	KindPit       = "pit"
	KindStrip     = "strip" // drag strip
)

// Signal cycle (s): green, amber, then red while the crossing road has its
// green and amber.
const (
	SignalGreen = 11.0
	SignalAmber = 3.0
	SignalCycle = 2 * (SignalGreen + SignalAmber)
)

// JRef is a junction's position along one of its roads.
type JRef struct {
	Road int
	S    float64 // arc length along the road (m)
}

// Junction is a place where roads meet.
type Junction struct {
	Pos    Vec3
	Refs   []JRef
	Signal bool    // traffic lights
	Phase  float64 // signal phase offset (s)
}

// RoadNet is the traffic view of one road.
type RoadNet struct {
	Len    float64
	Cum    []float64 // arc length at each point
	Closed bool      // a loop: S wraps
	Lanes  int       // lanes per direction (0: one shared lane)
	Limit  float64   // speed limit (m/s)
	Kind   string
	Junc   []int     // junction ids along the road, by S
	JS     []float64 // their S
}

// Network is a map's road network.
type Network struct {
	Roads     []RoadNet
	Junctions []Junction
	e         *Environment
}

// Net returns the map's road network (built on first use).
func (e *Environment) Net() *Network {
	e.netOnce.Do(func() { e.net = buildNetwork(e) })
	return e.net
}

func buildNetwork(e *Environment) *Network {
	n := &Network{e: e}
	for i := range e.Roads {
		r := &e.Roads[i]
		rn := RoadNet{Cum: make([]float64, len(r.Pts)), Kind: r.Kind, Limit: r.Limit}
		for k := 1; k < len(r.Pts); k++ {
			rn.Cum[k] = rn.Cum[k-1] + r.Pts[k-1].Dist(r.Pts[k])
		}
		rn.Len = rn.Cum[len(rn.Cum)-1]
		first, last := r.Pts[0], r.Pts[len(r.Pts)-1]
		rn.Closed = math.Hypot(first.X-last.X, first.Y-last.Y) < 1
		if rn.Kind == "" {
			rn.Kind = guessKind(r)
		}
		if rn.Limit == 0 {
			rn.Limit = kindLimit[rn.Kind]
		}
		if r.Width >= 5 {
			rn.Lanes = max(1, int(r.Width/2/LaneWidth))
		}
		n.Roads = append(n.Roads, rn)
	}
	n.findJunctions()
	return n
}

var kindLimit = map[string]float64{
	KindHighway: 110 / 3.6, KindBoulevard: 60 / 3.6, KindAvenue: 50 / 3.6, KindStreet: 30 / 3.6,
	KindRural: 80 / 3.6, KindMountain: 60 / 3.6, KindGravel: 50 / 3.6, KindTrack: 30 / 3.6,
	KindCircuit: 140 / 3.6, KindPit: 60 / 3.6, KindStrip: 100 / 3.6,
}

func guessKind(r *Road) string {
	switch {
	case r.Surface == Dirt || r.Surface == Mud || r.Surface == Sand || r.Surface == Grass:
		return KindTrack
	case r.Surface == Gravel:
		return KindGravel
	case r.Width >= 16:
		return KindHighway
	case r.Width >= MainRoadWidth:
		return KindRural
	}
	return KindStreet
}

// findJunctions finds crossings, T-junctions and joined ends, merging
// those closer than 8 m into one junction.
func (n *Network) findJunctions() {
	e := n.e
	type hit struct {
		p    Vec3
		refs []JRef
	}
	var hits []hit
	add := func(p Vec3, refs ...JRef) {
		for i := range hits {
			if math.Hypot(hits[i].p.X-p.X, hits[i].p.Y-p.Y) < 8 {
				for _, r := range refs {
					dup := false
					for _, x := range hits[i].refs {
						dup = dup || (x.Road == r.Road && math.Abs(x.S-r.S) < 10)
					}
					if !dup {
						hits[i].refs = append(hits[i].refs, r)
					}
				}
				return
			}
		}
		hits = append(hits, hit{p, refs})
	}
	for i := range e.Roads {
		a := &e.Roads[i]
		for j := i + 1; j < len(e.Roads); j++ {
			b := &e.Roads[j]
			// Crossings.
			for s := 0; s+1 < len(a.Pts); s++ {
				p0, p1 := a.Pts[s], a.Pts[s+1]
				for t := 0; t+1 < len(b.Pts); t++ {
					q0, q1 := b.Pts[t], b.Pts[t+1]
					if math.Max(p0.X, p1.X) < math.Min(q0.X, q1.X) || math.Max(q0.X, q1.X) < math.Min(p0.X, p1.X) ||
						math.Max(p0.Y, p1.Y) < math.Min(q0.Y, q1.Y) || math.Max(q0.Y, q1.Y) < math.Min(p0.Y, p1.Y) {
						continue
					}
					if u, v, ok := segCross(p0, p1, q0, q1); ok {
						p := p0.Add(p1.Sub(p0).Scale(u))
						add(p, JRef{i, n.Roads[i].Cum[s] + u*p0.Dist(p1)}, JRef{j, n.Roads[j].Cum[t] + v*q0.Dist(q1)})
					}
				}
			}
			// Ends joining the other road (T-junctions, continuations).
			for _, pair := range [][2]int{{i, j}, {j, i}} {
				r, o := &e.Roads[pair[0]], &e.Roads[pair[1]]
				for _, end := range []int{0, len(r.Pts) - 1} {
					p := r.Pts[end]
					s, d := n.project(pair[1], p)
					if d < o.Width/2+5 {
						add(n.point(pair[1], s), JRef{pair[0], n.Roads[pair[0]].Cum[end]}, JRef{pair[1], s})
					}
				}
			}
		}
	}
	for _, h := range hits {
		if len(h.refs) < 2 {
			continue
		}
		id := len(n.Junctions)
		jn := Junction{Pos: h.p, Refs: h.refs, Phase: math.Mod(h.p.X*0.37+h.p.Y*0.71, SignalCycle)}
		// Lights where urban avenues and boulevards cross.
		urban := 0
		for _, r := range h.refs {
			k := n.Roads[r.Road].Kind
			if (k == KindAvenue || k == KindBoulevard) && r.S > 15 && r.S < n.Roads[r.Road].Len-15 {
				urban++
			}
		}
		jn.Signal = urban >= 2
		n.Junctions = append(n.Junctions, jn)
		for _, r := range h.refs {
			rn := &n.Roads[r.Road]
			rn.Junc = append(rn.Junc, id)
			rn.JS = append(rn.JS, r.S)
		}
	}
	for i := range n.Roads {
		rn := &n.Roads[i]
		idx := make([]int, len(rn.Junc))
		for k := range idx {
			idx[k] = k
		}
		sort.Slice(idx, func(a, b int) bool { return rn.JS[idx[a]] < rn.JS[idx[b]] })
		j, s := make([]int, len(idx)), make([]float64, len(idx))
		for k, x := range idx {
			j[k], s[k] = rn.Junc[x], rn.JS[x]
		}
		rn.Junc, rn.JS = j, s
	}
}

// segCross intersects segments p0p1 and q0q1 in plan view.
func segCross(p0, p1, q0, q1 Vec3) (float64, float64, bool) {
	rx, ry := p1.X-p0.X, p1.Y-p0.Y
	sx, sy := q1.X-q0.X, q1.Y-q0.Y
	den := rx*sy - ry*sx
	if math.Abs(den) < 1e-9 {
		return 0, 0, false
	}
	qx, qy := q0.X-p0.X, q0.Y-p0.Y
	u := (qx*sy - qy*sx) / den
	v := (qx*ry - qy*rx) / den
	return u, v, u >= 0 && u < 1 && v >= 0 && v < 1
}

// project returns the arc length of the point on road i nearest p and the
// plan distance to it.
func (n *Network) project(i int, p Vec3) (float64, float64) {
	pts := n.e.Roads[i].Pts
	best, bs := math.Inf(1), 0.0
	for k := 0; k+1 < len(pts); k++ {
		d, t := segDist(p.X, p.Y, pts[k], pts[k+1])
		if d < best {
			best, bs = d, n.Roads[i].Cum[k]+t*pts[k].Dist(pts[k+1])
		}
	}
	return bs, best
}

// Project is project for other packages.
func (n *Network) Project(i int, p Vec3) (float64, float64) { return n.project(i, p) }

// wrap brings s into the road's range (loops wrap, others clamp).
func (n *Network) wrap(i int, s float64) float64 {
	rn := &n.Roads[i]
	if rn.Closed {
		s = math.Mod(s, rn.Len)
		if s < 0 {
			s += rn.Len
		}
		return s
	}
	return Clamp(s, 0, rn.Len)
}

// point returns the centreline point at arc length s.
func (n *Network) point(i int, s float64) Vec3 {
	p, _ := n.Frame(i, s)
	return p
}

// Frame returns the centreline point and unit tangent at arc length s.
func (n *Network) Frame(i int, s float64) (Vec3, Vec3) {
	rn := &n.Roads[i]
	pts := n.e.Roads[i].Pts
	s = n.wrap(i, s)
	k := sort.SearchFloat64s(rn.Cum, s) - 1
	k = max(0, min(k, len(pts)-2))
	seg := rn.Cum[k+1] - rn.Cum[k]
	t := 0.0
	if seg > 1e-9 {
		t = Clamp((s-rn.Cum[k])/seg, 0, 1)
	}
	d := pts[k+1].Sub(pts[k])
	tan := V(d.X, d.Y, 0)
	if l := tan.Len(); l > 1e-9 {
		tan = tan.Scale(1 / l)
	} else {
		tan = V(1, 0, 0)
	}
	return pts[k].Add(d.Scale(t)), tan
}

// LaneOffset is how far right of the centreline lane l (0 = outermost
// right... counted from the centre: 0 is the lane next to the centre line)
// runs for a road.
func (n *Network) LaneOffset(i, lane int) float64 {
	rn := &n.Roads[i]
	w := n.e.Roads[i].Width
	if rn.Lanes == 0 {
		return math.Min(0.25*w, 1)
	}
	lw := w / 2 / float64(rn.Lanes)
	return lw * (float64(lane) + 0.5)
}

// LanePoint returns the point of a lane at arc length s for travel in
// direction dir (+1 along the road, -1 against it) and the travel
// direction there.
func (n *Network) LanePoint(i int, s float64, dir, lane int) (Vec3, Vec3) {
	p, t := n.Frame(i, s)
	t = t.Scale(float64(dir))
	right := V(t.Y, -t.X, 0)
	return p.Add(right.Scale(n.LaneOffset(i, lane))), t
}

// Curvature is the road's mean curvature (1/m) over [s, s+span] (span may
// be negative), for speed planning.
func (n *Network) Curvature(i int, s, span float64) float64 {
	_, t0 := n.Frame(i, s)
	_, t1 := n.Frame(i, s+span)
	ang := math.Acos(Clamp(t0.Dot(t1), -1, 1))
	return ang / math.Max(math.Abs(span), 1)
}

// SignalGreen reports whether traffic on road i may enter junction j at
// simulated time t (true for junctions without lights), and whether the
// light is amber.
func (n *Network) SignalState(j, road int, t float64) (green, amber bool) {
	jn := &n.Junctions[j]
	if !jn.Signal {
		return true, false
	}
	ph := math.Mod(t+jn.Phase, SignalCycle)
	if road != jn.Refs[0].Road { // crossing roads run half a cycle later
		ph = math.Mod(ph+SignalCycle/2, SignalCycle)
	}
	switch {
	case ph < SignalGreen:
		return true, false
	case ph < SignalGreen+SignalAmber:
		return false, true
	}
	return false, false
}

// JunctionWidth is the widest road through a junction (its box size).
func (n *Network) JunctionWidth(j int) float64 {
	w := 0.0
	for _, r := range n.Junctions[j].Refs {
		w = math.Max(w, n.e.Roads[r.Road].Width)
	}
	return w
}

// Marking is a painted line segment: from A to B, Width wide.
type Marking struct {
	A, B  Vec3
	Width float64
	Color uint8 // 0 white, 1 yellow, 2 red, 3 blue
}

// Markings returns the painted road markings: lane and centre lines,
// edge lines, zebra crossings and stop lines at traffic lights, plus any
// markings the map added (start lines, grids, kerbs).
func (n *Network) Markings() []Marking {
	e := n.e
	out := append([]Marking(nil), e.Marks...)
	inJunction := func(i int, s, margin float64) bool {
		rn := &n.Roads[i]
		for k, js := range rn.JS {
			if math.Abs(s-js) < n.JunctionWidth(rn.Junc[k])/2+margin {
				return true
			}
		}
		return false
	}
	lift := V(0, 0, 0.035)
	for i := range e.Roads {
		r, rn := &e.Roads[i], &n.Roads[i]
		if r.Surface != Asphalt || r.Width < 6 || rn.Kind == KindStrip {
			continue
		}
		line := func(off float64, dash, gap, w float64, col uint8) {
			for s := 0.0; s+dash <= rn.Len; s += dash + gap {
				if inJunction(i, s, 1) || inJunction(i, s+dash, 1) {
					continue
				}
				a, ta := n.Frame(i, s)
				b, tb := n.Frame(i, s+dash)
				a = a.Add(V(ta.Y, -ta.X, 0).Scale(off)).Add(lift)
				b = b.Add(V(tb.Y, -tb.X, 0).Scale(off)).Add(lift)
				out = append(out, Marking{A: a, B: b, Width: w, Color: col})
			}
		}
		lw := r.Width / 2 / float64(max(rn.Lanes, 1))
		switch rn.Kind {
		case KindHighway:
			line(0.25, 6, 0, 0.15, 1) // double yellow centre
			line(-0.25, 6, 0, 0.15, 1)
			for l := 1; l < rn.Lanes; l++ {
				line(lw*float64(l), 4, 8, 0.15, 0)
				line(-lw*float64(l), 4, 8, 0.15, 0)
			}
			line(r.Width/2-0.4, 6, 0, 0.2, 0)
			line(-r.Width/2+0.4, 6, 0, 0.2, 0)
		case KindCircuit, KindPit:
			line(r.Width/2-0.3, 6, 0, 0.25, 0)
			line(-r.Width/2+0.3, 6, 0, 0.25, 0)
		default:
			line(0, 3, 6, 0.14, 0)
			for l := 1; l < rn.Lanes; l++ {
				line(lw*float64(l), 3, 6, 0.12, 0)
				line(-lw*float64(l), 3, 6, 0.12, 0)
			}
			if rn.Kind == KindRural || rn.Kind == KindMountain || rn.Kind == KindBoulevard {
				line(r.Width/2-0.35, 6, 0, 0.15, 0)
				line(-r.Width/2+0.35, 6, 0, 0.15, 0)
			}
		}
	}
	// Zebra crossings and stop lines on each approach to traffic lights.
	for j := range n.Junctions {
		jn := &n.Junctions[j]
		if !jn.Signal {
			continue
		}
		box := n.JunctionWidth(j) / 2
		for _, ref := range jn.Refs {
			w := e.Roads[ref.Road].Width
			for _, dir := range []float64{1, -1} {
				for k := 0; k < int(w/1.0); k++ {
					y := -w/2 + 0.5 + float64(k)
					s := ref.S + dir*(box+2)
					c, t := n.Frame(ref.Road, s)
					right := V(t.Y, -t.X, 0)
					p := c.Add(right.Scale(y)).Add(lift)
					out = append(out, Marking{A: p.Sub(t.Scale(1.3)), B: p.Add(t.Scale(1.3)), Width: 0.5, Color: 0})
				}
				// Stop line across the approaching lanes (on their right).
				s := ref.S + dir*(box+4)
				c, t := n.Frame(ref.Road, s)
				right := V(t.Y, -t.X, 0).Scale(-dir)
				out = append(out, Marking{A: c.Add(lift), B: c.Add(right.Scale(w/2 - 0.3)).Add(lift), Width: 0.35, Color: 0})
			}
		}
	}
	return out
}

// ProjectNear is Project restricted to the part of road i within
// [s0-back, s0+ahead] (cheap tracking of a car along its road). Loops wrap.
func (n *Network) ProjectNear(i int, p Vec3, s0, back, ahead float64) (float64, float64) {
	rn := &n.Roads[i]
	pts := n.e.Roads[i].Pts
	best, bs := math.Inf(1), s0
	try := func(k int) {
		if k < 0 || k+1 >= len(pts) {
			return
		}
		d, t := segDist(p.X, p.Y, pts[k], pts[k+1])
		if d < best {
			best, bs = d, rn.Cum[k]+t*(rn.Cum[k+1]-rn.Cum[k])
		}
	}
	lo, hi := s0-back, s0+ahead
	scan := func(lo, hi float64) {
		k0 := max(0, sort.SearchFloat64s(rn.Cum, lo)-1)
		for k := k0; k+1 < len(pts) && rn.Cum[k] <= hi; k++ {
			try(k)
		}
	}
	scan(lo, hi)
	if rn.Closed { // the window may run over the seam
		if lo < 0 {
			scan(lo+rn.Len, rn.Len)
		}
		if hi > rn.Len {
			scan(0, hi-rn.Len)
		}
	}
	return bs, best
}

// NearestRoad returns the road nearest p (index, arc length, distance);
// index -1 if the map has no roads.
func (n *Network) NearestRoad(p Vec3) (int, float64, float64) {
	bi, bs, bd := -1, 0.0, math.Inf(1)
	for i := range n.Roads {
		if s, d := n.project(i, p); d < bd {
			bi, bs, bd = i, s, d
		}
	}
	return bi, bs, bd
}

// Width returns road i's width.
func (n *Network) Width(i int) float64 { return n.e.Roads[i].Width }
