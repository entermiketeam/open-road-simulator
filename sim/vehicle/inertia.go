package vehicle

import . "openroad/sim/mathx"

// inertia returns approximate principal moments (roll, pitch, yaw) of the
// body about its centre, from the node masses (cached).
func (v *Vehicle) inertia() Vec3 {
	if v.inertiaCache != (Vec3{}) {
		return v.inertiaCache
	}
	c := v.restCOM
	var I Vec3
	for _, n := range v.Body.Nodes {
		r := n.Rest.Sub(c)
		I.X += n.Mass * (r.Y*r.Y + r.Z*r.Z)
		I.Y += n.Mass * (r.X*r.X + r.Z*r.Z)
		I.Z += n.Mass * (r.X*r.X + r.Y*r.Y)
	}
	v.inertiaCache = I
	return I
}
