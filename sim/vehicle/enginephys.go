package vehicle

import (
	"math"

	. "openroad/sim/mathx"
	pt "openroad/sim/powertrain"
	"openroad/sim/softbody"
)

// Engine state for presentation (sound, smoke), derived only from the
// simulated engine: whether it is really running, how badly it misfires,
// and the smoke its actual damage makes. Nothing here is random or kept
// from earlier: a repaired engine reads clean again, a stopped one silent.

// EngineRunning reports whether the engine is actually running: switched
// on, fuelled, not seized and turning at least at a stumbling idle.
func (v *Vehicle) EngineRunning() bool {
	if v.engineOff() || v.PT.Engine.Health <= 0 {
		return false
	}
	return v.PT.Engine.RPM() > 0.4*v.Def.Powertrain.Engine.IdleRPM
}

// EngineMisfire is the current misfire fraction (0 clean .. 1).
func (v *Vehicle) EngineMisfire() float64 {
	m := math.Max(v.PT.Engine.Misfire, v.fuelMisfire())
	if v.rough {
		m = math.Max(m, 0.25)
	}
	return Clamp01(m)
}

// Smoke kinds.
const (
	SmokeNone  = ""
	SmokeSteam = "steam" // white: coolant boiling off a damaged radiator or an overheating engine
	SmokeOil   = "oil"   // blue-grey: oil burning on a damaged engine
	SmokeBlack = "black" // black: rich, misfiring combustion under load
)

// EngineSmoke returns where smoke comes from (the engine), how much (0..1)
// and what kind, from the engine's actual condition. A healthy engine makes
// none.
func (v *Vehicle) EngineSmoke() (Vec3, float64, string) {
	bb := v.build
	if len(bb.Engine) == 0 || v.Def.Powertrain.Engine.Electric || v.noEngine {
		return Vec3{}, 0, SmokeNone
	}
	var p Vec3
	n := 0.0
	for _, e := range bb.Engine {
		if !v.Body.Nodes[e].Disabled {
			p = p.Add(v.Body.Nodes[e].Pos)
			n++
		}
	}
	if n == 0 {
		return Vec3{}, 0, SmokeNone
	}
	p = p.Scale(1 / n).Add(v.Frame.Dir(V(0, 0, 1)).Scale(0.35)) // out of the bay, above the block
	running := v.EngineRunning()
	d := v.Damage
	hot := Clamp01((v.EngineTemp - 108) / 25)
	leak := 0.0
	if !v.noRadiator && d.Radiator > 0.2 && v.coolant > 0.02 {
		leak = Clamp01((d.Radiator - 0.2) / 0.6) // a holed radiator steams while there is coolant to lose
	}
	steam := math.Max(hot, leak*(0.4+0.6*Clamp01((v.EngineTemp-60)/40)))
	oil := 0.0
	if running {
		oil = Clamp01((d.Engine-0.25)/0.5) * (0.5 + 0.5*v.PT.Engine.Throttle)
	} else if d.Engine > 0.5 && v.EngineTemp > 70 {
		oil = 0.3 * Clamp01((d.Engine-0.5)/0.5) // a wrecked hot engine keeps smoking after it stops
	}
	if running && v.motor.init && v.motor.oil < 0.98 { // oil leaking onto the hot engine and exhaust
		oil = math.Max(oil, 0.25+0.5*(1-v.motor.oil))
	}
	black := 0.0
	if running {
		black = Clamp01((v.EngineMisfire()-0.3)/0.5) * v.PT.Engine.Throttle
	}
	switch {
	case oil >= steam && oil >= black && oil > 0.02:
		return p, oil, SmokeOil
	case steam >= black && steam > 0.02:
		return p, steam, SmokeSteam
	case black > 0.02:
		return p, black, SmokeBlack
	}
	return p, 0, SmokeNone
}

// ------------------------------------------------------------- engine block --

// engineBlock turns the engine into a stiff soft-body block. The engine's
// mass sits on its two mass nodes (on the mounts); eight corner nodes
// around them make the block: its beams yield at 20× the force of body
// panels and above the frame's, so it barely deforms, but a violent impact
// can bend and crack it. Its faces collide (other vehicles hit a hard block, not empty
// space) but are not drawn (the engine is drawn as decor). Contact stops
// let the crushing nose meet the block, and the block meet the firewall,
// so a frontal crash drives the engine back into the cabin structure. The
// existing mounts tear when stretched far enough.
func (bb *BodyBuild) engineBlock(def *Def) {
	b := bb.Body
	sh := bb.shape
	k := def.Strength
	e0, e1 := bb.Engine[0], bb.Engine[1]
	c := b.Nodes[e0].Rest.Add(b.Nodes[e1].Rest).Scale(0.5)
	heavy := def.EngineMass > 400
	l, w, h := 0.62, math.Min(0.62, bb.shape.HalfWidth*0.75), 0.5
	if heavy {
		l, w, h = 1.15, 0.8, 0.8
	}
	cabover := def.EngineX < sh.CabinFront
	if top := bb.topAt(c.X) - 0.06; !cabover && c.Z+h/2 > top {
		h = math.Max(0.25, 2*(top-c.Z))
	}
	mc := def.EngineMass * 0.05 // per corner; the mass nodes give up as much
	for _, e := range []int32{e0, e1} {
		b.SetMass(e, b.Nodes[e].Mass-4*mc)
	}
	var corners []int32
	for i := 0; i < 8; i++ {
		p := c.Add(V(float64(i&1*2-1)*l/2, float64(i>>1&1*2-1)*w/2, float64(i>>2&1*2-1)*h/2))
		n := b.AddNode(p, mc, 0.06, int(PartEngine))
		corners = append(corners, n)
	}
	block := softbody.BeamSpec{K: math.Min(6e6, mc*2.5e5), C: mc * 60, Deform: 60e3 * k, Hardening: 1.2, BreakStrain: 0.25}
	for i := 0; i < 8; i++ {
		for j := i + 1; j < 8; j++ {
			b.AddBeam(corners[i], corners[j], block, int(PartEngine))
		}
		b.AddBeam(corners[i], e0, block, int(PartEngine))
		b.AddBeam(corners[i], e1, block, int(PartEngine))
	}
	// Collision faces (material MatBayDeck: not drawn).
	for _, f := range [][4]int{{0, 1, 3, 2}, {4, 6, 7, 5}, {0, 4, 5, 1}, {2, 3, 7, 6}, {0, 2, 6, 4}, {1, 5, 7, 3}} {
		for _, t := range [][3]int{{f[0], f[1], f[2]}, {f[0], f[2], f[3]}} {
			b.AddTri(corners[t[0]], corners[t[1]], corners[t[2]], int(PartEngine), MatBayDeck)
			orientLast(b, c)
		}
	}
	// Mounts tear when stretched far enough (they used to be unbreakable).
	isEng := func(i int32) bool { return Part(b.Nodes[i].Part) == PartEngine }
	for i := range b.Beams {
		bm := &b.Beams[i]
		if Part(bm.Part) == PartEngine && isEng(bm.A) != isEng(bm.B) && bm.Gap == 0 {
			bm.BreakStrain = 0.35
		}
	}
	if cabover {
		return
	}
	// Contact stops: the nose (stations ahead of the block) crumples onto
	// the block; the block is driven into the firewall.
	stop := func(a, t int32, gap float64) {
		d := b.Nodes[a].Rest.Dist(b.Nodes[t].Rest)
		if d < 0.1 {
			return
		}
		b.AddBeam(a, t, softbody.BeamSpec{K: math.Min(8e5, b.Nodes[t].Mass*1.2e5), C: 400, Gap: math.Max(gap, 0.02) / d}, int(PartEngine))
	}
	front := []int32{corners[1], corners[3], corners[5], corners[7]} // +x face
	rear := []int32{corners[0], corners[2], corners[4], corners[6]}
	for i := range bb.sts {
		st := &bb.sts[i]
		switch {
		case st.x > c.X+l/2+0.05 && st.x < c.X+l/2+0.7 && i < len(bb.sts)-1:
			for _, n := range []int32{st.F[0], st.F[1], st.T[0], st.T[1]} {
				for _, a := range front {
					stop(a, n, b.Nodes[n].Rest.X-(c.X+l/2)-0.04)
				}
			}
		case st.x < c.X-l/2-0.02 && st.x > c.X-l/2-0.5 && st.x >= sh.CabinFront-0.3:
			for _, n := range []int32{st.F[0], st.F[1], st.T[0], st.T[1]} {
				for _, a := range rear {
					stop(a, n, (c.X-l/2)-b.Nodes[n].Rest.X-0.03)
				}
			}
		}
	}
}

// engineCondition is the engine's mechanical damage (0..1) from the
// physics: the block's plastic deformation (cracked block, bent crank),
// torn or yielded mounts, and how far the engine has been shoved out of
// place (driveline misaligned, ancillaries smashed).
func (v *Vehicle) engineCondition() (total, block, mounts, shift float64) {
	b := v.Body
	isEng := func(i int32) bool { return Part(b.Nodes[i].Part) == PartEngine }
	var work, cap, mWork, mCap float64
	nm, broken := 0, 0
	for i := range b.Beams {
		bm := &b.Beams[i]
		if Part(bm.Part) != PartEngine || bm.Gap > 0 {
			continue
		}
		c := bm.Deform*bm.Rest0*0.15 + 1
		switch a, c2 := isEng(bm.A), isEng(bm.B); {
		case a && c2:
			work += bm.PlasticWork
			cap += c
		case a != c2:
			nm++
			if bm.Broken {
				broken++
			}
			mWork += bm.PlasticWork
			mCap += c
		}
	}
	if cap > 0 {
		block = Clamp01(work / cap * 6)
	}
	if nm > 0 {
		mounts = Clamp01(float64(broken)/float64(nm)*1.5 + mWork/math.Max(mCap, 1))
	}
	bb := v.build
	if len(bb.Engine) >= 2 && v.Frame != nil {
		var l, r Vec3
		n := 0.0
		for _, e := range bb.Engine[:2] {
			if !b.Nodes[e].Disabled {
				l, r = l.Add(v.local(e)), r.Add(b.Nodes[e].Rest)
				n++
			}
		}
		if n > 0 {
			shift = Clamp01((l.Scale(1/n).Dist(r.Scale(1/n)) - 0.06) / 0.3)
		}
	}
	total = 1 - (1-block)*(1-0.45*mounts)*(1-0.55*shift)
	return
}

// ------------------------------------------------------------ engine state --

// motorState is what the engine remembers between steps: internal damage
// from blows to the block, its oil, and wear from running without oil.
type motorState struct {
	init  bool
	stops []int32 // the block's contact stops (impact load on the block)
	shock float64 // internal damage from impacts (bent rods, cracked castings) 0..1
	oil   float64 // oil level, 1 full .. 0 empty
	wear  float64 // damage from running short of oil 0..1
	last  float64 // vehicle time of the last engineDamage call
	stall float64 // seconds the engine has been stalled with the ignition on
}

// engineStep measures the load on the engine block every substep: when the
// crushed nose or the firewall presses on it harder than its castings can
// take, the engine is damaged inside in proportion to the overload and its
// duration.
func (v *Vehicle) engineStep(dt float64) {
	m := &v.motor
	b := v.Body
	if !m.init {
		m.init, m.oil = true, 1
		for i := range b.Beams {
			if bm := &b.Beams[i]; bm.Gap > 0 && Part(bm.Part) == PartEngine {
				m.stops = append(m.stops, int32(i))
			}
		}
	}
	f := 0.0
	for _, id := range m.stops {
		if bm := &b.Beams[id]; !bm.Broken && bm.LastForce < 0 {
			f -= bm.LastForce
		}
	}
	thr := 1.2e5 * v.Def.Strength
	if f > thr {
		m.shock = math.Min(1, m.shock+(f-thr)/thr*dt*3)
	}
	// A damaged engine that stalls (misfiring, under load) is cranked again
	// when the driver asks for throttle, as a driver would turn the key. A
	// seized engine (no health left) stays dead.
	spec := &v.Def.Powertrain.Engine
	if !v.engineOff() && !spec.Electric && v.PT.Engine.Health > 0 && v.PT.Engine.RPM() < 0.3*spec.IdleRPM {
		m.stall += dt
		if m.stall > 1.5 && v.Input.Throttle > 0.05 {
			v.PT.Engine.Omega = math.Max(v.PT.Engine.Omega, spec.IdleRPM*1.1*pt.RPMToRad)
			m.stall = 0
		}
	} else {
		m.stall = 0
	}
}

// engineDamage is the engine's mechanical damage (0..1) for the damage
// model: the block, mounts and displacement (engineCondition), internal
// damage from blows, and wear from oil starvation. A cracked block leaks
// its oil; run low on oil, the engine wears quickly and finally seizes.
func (v *Vehicle) engineDamage() float64 {
	m := &v.motor
	if !m.init {
		m.init, m.oil = true, 1
	}
	dt := math.Max(0, v.time-m.last)
	m.last = v.time
	total, block, _, _ := v.engineCondition()
	if leak := math.Max(0, block-0.15) + math.Max(0, m.shock-0.25); leak > 0 {
		m.oil = math.Max(0, m.oil-leak*0.1*dt) // a badly cracked block runs dry in about half a minute
	}
	if m.oil < 0.2 && v.EngineRunning() {
		load := 0.3 + 0.7*v.PT.Engine.RPM()/v.Def.Powertrain.Engine.RedlineRPM
		m.wear = math.Min(1, m.wear+(0.2-m.oil)*0.25*load*dt)
	}
	return Clamp01(1 - (1-total)*(1-m.shock)*(1-m.wear))
}

// OilLevel is the engine oil level (1 full .. 0 empty).
func (v *Vehicle) OilLevel() float64 {
	if !v.motor.init {
		return 1
	}
	return v.motor.oil
}
