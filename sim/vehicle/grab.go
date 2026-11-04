package vehicle

import (
	. "openroad/sim/mathx"
)

// Hooks for the world's grab (interaction) system.

// PartAt returns the bolted assembly containing node i: its nodes, label
// and total fastener strength. ok is false for structural nodes.
func (v *Vehicle) PartAt(i int32) (nodes []int32, label string, ok bool) {
	b := v.build
	if g, found := b.nodeGroup[i]; found && !v.Body.Nodes[i].Disabled {
		return b.groups[g].nodes, b.groups[g].label, true
	}
	p := Part(v.Body.Nodes[i].Part)
	for _, g := range b.groups {
		if g.part == p && (p == PartFrontBumper || p == PartRearBumper) {
			return g.nodes, g.label, true
		}
	}
	return nil, "", false
}

// PartName returns the part name of node i.
func (v *Vehicle) PartName(i int32) string { return Part(v.Body.Nodes[i].Part).String() }

// Inertia returns approximate roll/pitch/yaw moments of inertia.
func (v *Vehicle) Inertia() Vec3 { return v.inertia() }

// PullWheel applies a pulling force (N) to wheel i through its mount. A
// sustained pull above the hub's strength tears the wheel off.
func (v *Vehicle) PullWheel(i int, force Vec3, dt float64) {
	if i < 0 || i >= len(v.Wheels) {
		return
	}
	w := v.Wheels[i]
	if w.Detached {
		return
	}
	w.frame.ApplyForce(v.Body, w.HubPos, force)
	// Hub strength is below what the tyres can resist, so a hard pull
	// tears the wheel off instead of just dragging the car along.
	limit := 2.2 * w.staticLoad * v.Def.Strength
	if force.Len() > limit {
		w.pullT += dt
		if w.pullT > 0.25 {
			w.detachReq = true
		}
	} else {
		w.pullT = 0
	}
}

// WheelHub returns the hub position of wheel i.
func (v *Vehicle) WheelHub(i int) (Vec3, bool) {
	if i < 0 || i >= len(v.Wheels) || v.Wheels[i].Detached {
		return Vec3{}, false
	}
	return v.Wheels[i].HubPos, true
}
