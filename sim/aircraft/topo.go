package aircraft

// Topology is an aircraft type's structure for renderers: rest node
// positions, skin triangles (a, b, c, material) and where the details go
// (propeller hubs, wheel hubs, wing tips, the fin top, the cabin frame).
type Topology struct {
	ID     string     `json:"id"`
	Name   string     `json:"name"`
	Rest   []float32  `json:"rest"`
	Tris   []int32    `json:"tris"`
	Hubs   [][]int32  `json:"hubs"` // each propeller hub is the mean of these nodes
	Wheels [3]int32   `json:"wheels"`
	WheelR float64    `json:"wheelR"`
	Tips   [2]int32   `json:"tips"`
	Tail   int32      `json:"tail"`
	Scale  float64    `json:"scale"`
	Twin   bool       `json:"twin"`
	Paint  [3]float32 `json:"paint"`
	Trim   [3]float32 `json:"trim"`
}

// TopologyOf builds a type's topology.
func TopologyOf(t Type) Topology {
	af := build(t)
	tp := Topology{ID: t.ID, Name: t.Name, Wheels: af.wheels, WheelR: t.WheelR, Tips: af.tips, Tail: af.tail,
		Scale: t.Scale, Twin: t.Twin, Paint: t.Paint, Trim: t.Trim}
	for _, n := range af.body.Nodes {
		tp.Rest = append(tp.Rest, float32(n.Rest.X), float32(n.Rest.Y), float32(n.Rest.Z))
	}
	for _, tr := range af.body.Tris {
		tp.Tris = append(tp.Tris, tr.A, tr.B, tr.C, int32(tr.Material))
	}
	if t.Twin {
		for _, n := range af.props {
			tp.Hubs = append(tp.Hubs, []int32{n})
		}
	} else {
		tp.Hubs = [][]int32{af.engines}
	}
	return tp
}

// Nodes returns the node positions (x, y, z per node) for renderers.
func (p *Plane) Nodes() []float32 {
	out := make([]float32, 0, 3*len(p.Body.Nodes))
	for _, n := range p.Body.Nodes {
		out = append(out, float32(n.Pos.X), float32(n.Pos.Y), float32(n.Pos.Z))
	}
	return out
}

// Visible is a '0'/'1' per skin triangle: torn skin is hidden.
func (p *Plane) Visible() string {
	b := p.Body
	v := make([]byte, len(b.Tris))
	for i := range b.Tris {
		v[i] = '0'
		if b.TriVisible(&b.Tris[i]) {
			v[i] = '1'
		}
	}
	return string(v)
}
