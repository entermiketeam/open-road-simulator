package softbody

import . "openroad/sim/mathx"

// Components labels the connected components of the active nodes, where
// two nodes are connected if an unbroken beam joins them. It returns a
// label per node (-1 for disabled nodes) and the number of components.
// Used to find pieces that have been torn off a body.
func (b *Body) Components() ([]int32, int) {
	n := len(b.Nodes)
	parent := make([]int32, n)
	for i := range parent {
		parent[i] = int32(i)
	}
	var find func(int32) int32
	find = func(i int32) int32 {
		for parent[i] != i {
			parent[i] = parent[parent[i]]
			i = parent[i]
		}
		return i
	}
	for i := range b.Beams {
		bm := &b.Beams[i]
		if bm.Broken || (bm.Gap > 0 && !bm.Cage) || b.Nodes[bm.A].Disabled || b.Nodes[bm.B].Disabled {
			continue // contact stops only push: they don't hold anything on (unless they cage it)
		}
		ra, rb := find(bm.A), find(bm.B)
		if ra != rb {
			parent[ra] = rb
		}
	}
	label := make([]int32, n)
	ids := map[int32]int32{}
	for i := range label {
		if b.Nodes[i].Disabled {
			label[i] = -1
			continue
		}
		r := find(int32(i))
		id, ok := ids[r]
		if !ok {
			id = int32(len(ids))
			ids[r] = id
		}
		label[i] = id
	}
	return label, len(ids)
}

// Extract moves the given nodes into a new, independent body: their
// positions, velocities and masses, the beams between them (keeping their
// plastic state) and the skin triangles made only of them. In b the nodes
// are disabled and every beam touching them is broken, so the two bodies
// no longer interact except through collision. It returns the new body and
// the map from new node index to original node index.
func (b *Body) Extract(idx []int32) (*Body, []int32) {
	nb := NewBody(b.NumParts)
	remap := make(map[int32]int32, len(idx))
	for _, i := range idx {
		remap[i] = int32(len(nb.Nodes))
		nb.Nodes = append(nb.Nodes, b.Nodes[i])
	}
	for i := range b.Beams {
		bm := &b.Beams[i]
		na, okA := remap[bm.A]
		nbI, okB := remap[bm.B]
		if okA && okB && !bm.Broken {
			c := *bm
			c.A, c.B = na, nbI
			nb.Beams = append(nb.Beams, c)
		}
		if (okA || okB) && !bm.Broken {
			bm.Broken = true
		}
	}
	for _, t := range b.Tris {
		ta, okA := remap[t.A]
		tb, okB := remap[t.B]
		tc, okC := remap[t.C]
		if okA && okB && okC {
			t.A, t.B, t.C = ta, tb, tc
			nb.Tris = append(nb.Tris, t)
		}
	}
	for _, i := range idx {
		n := &b.Nodes[i]
		n.Disabled = true
		n.Vel, n.Force = Vec3{}, Vec3{}
	}
	nb.UpdateAABB()
	return nb, idx
}
