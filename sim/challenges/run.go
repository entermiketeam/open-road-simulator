package challenges

import (
	"fmt"
	"math"

	. "openroad/sim/mathx"
	"openroad/sim/missions"
	"openroad/sim/vehicle"
)

// run is a challenge in progress.
type run struct {
	idx     int
	spec    Spec
	vehicle int32
	route   Route
	t       float64 // challenge clock
	resets  int
	last    Vec3
	gate    int
	splits  []float64
	started bool // Quarter Mile: the clock starts when the car moves
	rival   *rival
}

// step advances a challenge: a failure reason, or done.
func (m *Manager) step(c *Ctx, r *run, v *missions.View) (string, bool) {
	w := c.World
	var pos Vec3
	var speed float64
	resets := r.resets
	if !w.With(r.vehicle, func(veh *vehicle.Vehicle) { pos, speed, resets = veh.Frame.C, veh.Frame.V.Len(), veh.Resets }) {
		return "The challenge vehicle is gone.", false
	}
	defer func() { r.last = pos }()
	if resets != r.resets {
		return "The vehicle was recovered: the run doesn't count.", false
	}
	if r.spec.ID == Quarter && !r.started {
		if speed < 0.3 {
			r.t = 0 // waiting on the line
			v.Elapsed = 0
			v.Objective = "Launch when you're ready: the clock starts as you move"
			r.markers(v)
			return "", false
		}
		r.started = true
	}
	g := r.route.Gates
	if r.gate < len(g) && g[r.gate].Crossed(r.last, pos) {
		r.gate++
		r.splits = append(r.splits, r.t)
		if r.gate == len(g) {
			return "", true
		}
		m.emit(missions.Event{Kind: "checkpoint", Mission: r.spec.ID, Text: fmt.Sprintf("ARCH %d/%d · %s", r.gate, len(g), clock(r.t))})
	}
	r.markers(v)
	next := g[r.gate].Pos
	v.Target = &next
	v.Objective = fmt.Sprintf("ARCH %d/%d", r.gate, len(g))
	if ms := r.spec.Medals; !r.spec.Race {
		v.Status = fmt.Sprintf("Gold under %s", clock(ms[0]))
	}
	if rv := r.rival; rv != nil {
		rp, ryaw, rs := rv.at(r.t)
		v.Ghost = &missions.Ghost{Pos: rp, Yaw: ryaw}
		me := rv.progress(pos)
		switch {
		case me > rs:
			v.Status = fmt.Sprintf("Leading the rival by %.0f m", me-rs)
		default:
			v.Status = fmt.Sprintf("The rival is %.0f m ahead", rs-me)
		}
		if r.t > rv.finish {
			return fmt.Sprintf("The rival reached the top arch first (%s).", clock(rv.finish)), false
		}
	}
	return "", false
}

// markers adds the arches to the HUD: done, next, to come, the finish.
func (r *run) markers(v *missions.View) {
	g := r.route.Gates
	for i, a := range g {
		kind := "arch"
		switch {
		case i < r.gate:
			kind = "arch_done"
		case i == len(g)-1:
			kind = "arch_finish"
		}
		v.Markers = append(v.Markers, missions.Marker{Kind: kind, Pos: a.Pos, Radius: a.HalfWidth, Alpha: 1,
			Next: i == r.gate, Yaw: math.Atan2(a.Dir.Y, a.Dir.X)})
	}
}

// Rival tuning: how hard the ghost corners (fraction of g) and its limits.
const (
	rivalGrip  = 0.62
	rivalTop   = 33.0 // m/s
	rivalAccel = 2.6  // m/s²
	rivalBrake = 5.0  // m/s²
)

// rival is the Mountain Pass Race's ghost: it drives the course's line at
// the speed a quick, tidy driver would hold, from a standing start.
type rival struct {
	line   []Vec3
	s      []float64 // distance along the line at each point
	tm     []float64 // time the rival passes each point
	finish float64
}

func newRival(line []Vec3, grip float64) *rival {
	n := len(line)
	rv := &rival{line: line, s: make([]float64, n), tm: make([]float64, n)}
	for i := 1; i < n; i++ {
		rv.s[i] = rv.s[i-1] + math.Hypot(line[i].X-line[i-1].X, line[i].Y-line[i-1].Y)
	}
	// Corner speed from the curvature over ±12 m, then acceleration and
	// braking limits forwards and backwards.
	vmax := make([]float64, n)
	for i := range line {
		a, b := max(i-3, 0), min(i+3, n-1)
		vmax[i] = rivalTop
		if b-a >= 2 {
			p, q, r := line[a], line[i], line[b]
			d1, d2 := V(q.X-p.X, q.Y-p.Y, 0), V(r.X-q.X, r.Y-q.Y, 0)
			ang := math.Abs(math.Remainder(math.Atan2(d2.Y, d2.X)-math.Atan2(d1.Y, d1.X), 2*math.Pi))
			if l := d1.Len() + d2.Len(); ang > 1e-3 {
				vmax[i] = math.Min(rivalTop, math.Sqrt(grip*9.81*l/ang))
			}
		}
	}
	vmax[0] = 0
	for i := 1; i < n; i++ {
		vmax[i] = math.Min(vmax[i], math.Sqrt(vmax[i-1]*vmax[i-1]+2*rivalAccel*(rv.s[i]-rv.s[i-1])))
	}
	for i := n - 2; i >= 0; i-- {
		vmax[i] = math.Min(vmax[i], math.Sqrt(vmax[i+1]*vmax[i+1]+2*rivalBrake*(rv.s[i+1]-rv.s[i])))
	}
	for i := 1; i < n; i++ {
		avg := math.Max((vmax[i]+vmax[i-1])/2, 0.5)
		rv.tm[i] = rv.tm[i-1] + (rv.s[i]-rv.s[i-1])/avg
	}
	rv.finish = rv.tm[n-1]
	return rv
}

// at returns where the rival is at time t: position, heading and
// distance along the line.
func (rv *rival) at(t float64) (Vec3, float64, float64) {
	n := len(rv.line)
	if t >= rv.finish {
		d := rv.line[n-1].Sub(rv.line[n-2])
		return rv.line[n-1], math.Atan2(d.Y, d.X), rv.s[n-1]
	}
	i := 1
	for i < n-1 && rv.tm[i] < t {
		i++
	}
	k := Clamp((t-rv.tm[i-1])/math.Max(rv.tm[i]-rv.tm[i-1], 1e-6), 0, 1)
	a, b := rv.line[i-1], rv.line[i]
	return a.Add(b.Sub(a).Scale(k)), math.Atan2(b.Y-a.Y, b.X-a.X), rv.s[i-1] + k*(rv.s[i]-rv.s[i-1])
}

// progress is how far along the line a point is (nearest point).
func (rv *rival) progress(p Vec3) float64 {
	bi, bd := 0, math.Inf(1)
	for i, q := range rv.line {
		if d := math.Hypot(q.X-p.X, q.Y-p.Y); d < bd {
			bi, bd = i, d
		}
	}
	return rv.s[bi]
}
