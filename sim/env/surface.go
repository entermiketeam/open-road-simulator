// Package env contains the static world: a terrain heightfield with a
// surface-type map, static props (boxes and cylinders), ground probing for
// tires, sphere collision for soft-body nodes, and procedural map builders.
package env

import (
	"math"

	"openroad/sim/tire"
)

// SurfaceType identifies a ground material.
type SurfaceType uint8

const (
	Asphalt SurfaceType = iota
	Concrete
	Dirt
	Gravel
	Grass
	Mud
	Sand
	NumSurfaces
)

// SurfaceProps describes how a surface behaves.
type SurfaceProps struct {
	Name         string
	Tire         tire.Surface
	Roughness    float64    // amplitude of small bumps seen by tires (m)
	Wavelength   float64    // bump wavelength (m)
	BodyFriction float64    // friction for body panels sliding on it
	Color        [3]float32 // linear RGB hint for renderers
}

// Surfaces is indexed by SurfaceType.
var Surfaces = [NumSurfaces]SurfaceProps{
	Asphalt:  {"asphalt", tire.Surface{Grip: 1.0, SlipScale: 1.0, Shape: 1.0, RollingRes: 1.0, Loose: 0}, 0.002, 3, 0.55, [3]float32{0.05, 0.05, 0.055}},
	Concrete: {"concrete", tire.Surface{Grip: 0.95, SlipScale: 1.0, Shape: 1.0, RollingRes: 1.0, Loose: 0}, 0.003, 4, 0.6, [3]float32{0.35, 0.35, 0.33}},
	Dirt:     {"dirt", tire.Surface{Grip: 0.68, SlipScale: 1.6, Shape: 0.82, RollingRes: 2.2, Loose: 0.7}, 0.025, 1.6, 0.5, [3]float32{0.22, 0.14, 0.08}},
	Gravel:   {"gravel", tire.Surface{Grip: 0.62, SlipScale: 2.0, Shape: 0.75, RollingRes: 2.6, Loose: 1}, 0.02, 1.1, 0.45, [3]float32{0.3, 0.28, 0.25}},
	Grass:    {"grass", tire.Surface{Grip: 0.52, SlipScale: 1.5, Shape: 0.85, RollingRes: 3.5, Loose: 0.6}, 0.03, 2.2, 0.35, [3]float32{0.08, 0.2, 0.05}},
	Mud:      {"mud", tire.Surface{Grip: 0.38, SlipScale: 2.4, Shape: 0.7, RollingRes: 7, Loose: 1}, 0.035, 1.3, 0.3, [3]float32{0.12, 0.08, 0.04}},
	Sand:     {"sand", tire.Surface{Grip: 0.5, SlipScale: 2.2, Shape: 0.72, RollingRes: 8, Loose: 1}, 0.015, 2.5, 0.4, [3]float32{0.6, 0.5, 0.33}},
}

// hash2 is a deterministic integer hash to [0,1).
func hash2(x, y int64, seed uint64) float64 {
	h := uint64(x)*0x9E3779B97F4A7C15 ^ uint64(y)*0xC2B2AE3D27D4EB4F ^ seed*0x165667B19E3779F9
	h ^= h >> 31
	h *= 0xBF58476D1CE4E5B9
	h ^= h >> 29
	return float64(h>>11) / float64(1<<53)
}

// ValueNoise is smooth 2D value noise in [-1, 1].
func ValueNoise(x, y float64, seed uint64) float64 {
	x0, y0 := math.Floor(x), math.Floor(y)
	fx, fy := x-x0, y-y0
	ix, iy := int64(x0), int64(y0)
	sx := fx * fx * (3 - 2*fx)
	sy := fy * fy * (3 - 2*fy)
	a := hash2(ix, iy, seed)
	b := hash2(ix+1, iy, seed)
	c := hash2(ix, iy+1, seed)
	d := hash2(ix+1, iy+1, seed)
	v := a + (b-a)*sx + (c-a)*sy + (a-b-c+d)*sx*sy
	return v*2 - 1
}

// FBM sums octaves of value noise.
func FBM(x, y float64, octaves int, seed uint64) float64 {
	sum, amp, norm := 0.0, 1.0, 0.0
	for i := 0; i < octaves; i++ {
		sum += amp * ValueNoise(x, y, seed+uint64(i)*1013)
		norm += amp
		amp *= 0.5
		x, y = x*2.03, y*2.03
	}
	return sum / norm
}
