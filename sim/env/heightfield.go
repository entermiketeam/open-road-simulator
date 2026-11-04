package env

import . "openroad/sim/mathx"

// Heightfield is a regular grid of heights. Each cell is split into two
// triangles along the (i,j)-(i+1,j+1) diagonal; height queries interpolate
// on those exact triangles so physics matches the rendered mesh.
type Heightfield struct {
	NX, NY           int     // vertex counts
	Cell             float64 // metres between vertices
	OriginX, OriginY float64 // world position of vertex (0,0)
	H                []float32
	S                []uint8 // surface per cell, (NX-1)*(NY-1)
}

// NewHeightfield allocates a flat field covering [ox, ox+(nx-1)*cell] etc.
func NewHeightfield(nx, ny int, cell, ox, oy float64) *Heightfield {
	return &Heightfield{NX: nx, NY: ny, Cell: cell, OriginX: ox, OriginY: oy,
		H: make([]float32, nx*ny), S: make([]uint8, (nx-1)*(ny-1))}
}

// VertexPos returns the world XY of vertex (i, j).
func (h *Heightfield) VertexPos(i, j int) (float64, float64) {
	return h.OriginX + float64(i)*h.Cell, h.OriginY + float64(j)*h.Cell
}

func (h *Heightfield) at(i, j int) float64 { return float64(h.H[j*h.NX+i]) }

// cellCoords converts world XY to a clamped cell index and fractions.
func (h *Heightfield) cellCoords(x, y float64) (int, int, float64, float64) {
	gx := (x - h.OriginX) / h.Cell
	gy := (y - h.OriginY) / h.Cell
	gx = Clamp(gx, 0, float64(h.NX-1)-1e-9)
	gy = Clamp(gy, 0, float64(h.NY-1)-1e-9)
	i, j := int(gx), int(gy)
	return i, j, gx - float64(i), gy - float64(j)
}

// HeightNormal returns the terrain height and the face normal at XY.
func (h *Heightfield) HeightNormal(x, y float64) (float64, Vec3) {
	i, j, fx, fy := h.cellCoords(x, y)
	h00, h10 := h.at(i, j), h.at(i+1, j)
	h01, h11 := h.at(i, j+1), h.at(i+1, j+1)
	c := h.Cell
	var z, dx, dy float64
	if fx >= fy { // triangle (00, 10, 11)
		dx, dy = h10-h00, h11-h10
	} else { // triangle (00, 11, 01)
		dx, dy = h11-h01, h01-h00
	}
	z = h00 + dx*fx + dy*fy
	n := V(-dx/c, -dy/c, 1).Norm()
	return z, n
}

// Height returns the terrain height at XY.
func (h *Heightfield) Height(x, y float64) float64 {
	z, _ := h.HeightNormal(x, y)
	return z
}

// SurfaceAt returns the surface type at XY.
func (h *Heightfield) SurfaceAt(x, y float64) SurfaceType {
	i, j, _, _ := h.cellCoords(x, y)
	return SurfaceType(h.S[j*(h.NX-1)+i])
}

// Fill sets every vertex height and cell surface from functions.
func (h *Heightfield) Fill(height func(x, y float64) float64, surf func(x, y float64) SurfaceType) {
	for j := 0; j < h.NY; j++ {
		for i := 0; i < h.NX; i++ {
			x, y := h.VertexPos(i, j)
			h.H[j*h.NX+i] = float32(height(x, y))
		}
	}
	for j := 0; j < h.NY-1; j++ {
		for i := 0; i < h.NX-1; i++ {
			x, y := h.VertexPos(i, j)
			h.S[j*(h.NX-1)+i] = uint8(surf(x+h.Cell/2, y+h.Cell/2))
		}
	}
}

// Bounds returns the world XY extent.
func (h *Heightfield) Bounds() (minX, minY, maxX, maxY float64) {
	return h.OriginX, h.OriginY,
		h.OriginX + float64(h.NX-1)*h.Cell, h.OriginY + float64(h.NY-1)*h.Cell
}

// roughness returns the small-scale bump height seen by tires.
func roughness(s SurfaceType, x, y float64) float64 {
	p := &Surfaces[s]
	if p.Roughness == 0 {
		return 0
	}
	k := 1 / p.Wavelength
	return p.Roughness * (ValueNoise(x*k, y*k, 77) + 0.5*ValueNoise(x*k*2.3, y*k*2.3, 91))
}
