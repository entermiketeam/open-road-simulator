package vehicle

import (
	"math"

	. "openroad/sim/mathx"
)

// Decor is a detail mesh primitive (grille bar, lens, seat, steering
// wheel...) defined in vehicle rest coordinates and carried by an anchor:
// three nodes of the soft body. Renderers move each item with the rigid
// transform that maps its anchor's rest triangle onto the current one, so
// details follow the deforming structure and fly away with detached parts.
// Decor has no physics of its own; the physics belongs to its anchor nodes.
type Decor struct {
	A   int        `json:"a"`            // anchor index
	S   string     `json:"s"`            // box | cyl | ring | sphere
	C   [3]float32 `json:"c"`            // centre (rest coordinates)
	H   [3]float32 `json:"h"`            // box: half extents; cyl: radius, half length; ring: R, r; sphere: r
	Q   [4]float32 `json:"q"`            // orientation (w x y z); cyl/ring axis = local Y
	Col [3]float32 `json:"col"`          // linear RGB
	M   string     `json:"m,omitempty"`  // "" opaque | glass | emit
	T   string     `json:"t,omitempty"`  // animation: steer | needle_rpm | needle_speed | pedal_throttle | pedal_brake | pedal_clutch | signal_l | signal_r | fan
	P   [3]float32 `json:"p,omitempty"`  // animation pivot
	X   [3]float32 `json:"x,omitempty"`  // animation axis
	G   string     `json:"g,omitempty"`  // removable component it belongs to (seats, dashboard, battery...)
	Pt  bool       `json:"pt,omitempty"` // painted body colour: renderers repaint it with the livery
	// L > 0 deforms the item with lattice L-1 (BodyBuild.Lattices) on top
	// of its anchor's rigid motion: crushed engine castings show crushed.
	L int `json:"l,omitempty"`
}

// Lattice is a deformation cage: eight nodes around a deformable
// component, in corner order (bit 0, bit 1, bit 2 select the two ends of
// the cage's three edge directions). Renderers move every vertex of a
// lattice item by its anchor's rigid transform plus the trilinear blend
// of how far each cage node has moved away from that rigid motion, so the
// item bends, squashes and shears exactly as the soft body under it does.
// O is the offset of the decor from the nodes (decor drawn at an offset
// from its physics, e.g. a rear engine shown ahead of the axle): weights
// are taken at (vertex - O).
type Lattice struct {
	N [8]int32   `json:"n"`
	O [3]float32 `json:"o"`
}

// Look holds the per-vehicle styling of bolt-on parts and the interior.
type Look struct {
	Grille      string // chrome_bars | mesh | crosshair | slots | slats | beak
	Headlight   string // sealed_rect | led_slim | quad_rect | round | tall
	Taillight   string // wide_bar | led_strip | vertical | corner | tall
	Mirror      string // chrome | aero | tow | square | van
	Interior    string // vintage | sport | work | offroad | commercial | micro
	Extras      []string
	HeadlightY  float64 // lateral position as a fraction of half width
	HeadlightDZ float64 // vertical offset from the grille centre
	TaillightY  float64
	Chrome      [3]float32
	Trim        [3]float32
	Cabin       [3]float32 // interior trim colour
	Seat        [3]float32
	Accent      [3]float32
	RimColor    [3]float32
	Spokes      int
	Paint       [3]float32 // body colour, for decor painted to match (pop-up lids)
	Doors       string     // "" | carbon | armored (customization)
	Exhaust     string     // "" | twin | straight | side (customization)
}

var (
	colBlack  = [3]float32{0.02, 0.02, 0.02}
	colGlass  = [3]float32{0.25, 0.32, 0.38}
	colLens   = [3]float32{1.6, 1.55, 1.4}
	colRed    = [3]float32{0.9, 0.03, 0.02}
	colAmber  = [3]float32{1.2, 0.45, 0.02}
	colRubber = [3]float32{0.03, 0.03, 0.03}
	colPlate  = [3]float32{0.85, 0.85, 0.8}
)

func f3(v Vec3) [3]float32                        { return [3]float32{float32(v.X), float32(v.Y), float32(v.Z)} }
func q4(q Quat) [4]float32                        { return [4]float32{float32(q.W), float32(q.X), float32(q.Y), float32(q.Z)} }
func scaleCol(c [3]float32, k float32) [3]float32 { return [3]float32{c[0] * k, c[1] * k, c[2] * k} }

// quatYTo returns the rotation taking +Y onto axis.
func quatYTo(axis Vec3) Quat {
	a := axis.Norm()
	y := V(0, 1, 0)
	d := y.Dot(a)
	if d > 0.9999 {
		return QuatIdent
	}
	if d < -0.9999 {
		return QuatFromAxisAngle(V(1, 0, 0), math.Pi)
	}
	c := y.Cross(a)
	return QuatFromAxisAngle(c.Norm(), math.Acos(Clamp(d, -1, 1)))
}

// kit appends decor items on one anchor.
type kit struct {
	bb *BodyBuild
	a  int
	l  int // lattice index + 1 (0: rigid)
}

func (bb *BodyBuild) kit(anchor int) kit { return kit{bb: bb, a: anchor} }

// latticeKit is a kit whose items deform with the cage n (corner order as
// in Lattice), offset o from the nodes. The items ride on the anchor a:
// three nodes of the component itself, so a component torn off flies away
// with its decor (drawn rigid once its cage is no longer whole).
func (bb *BodyBuild) latticeKit(n [8]int32, a [3]int32, o Vec3) kit {
	bb.Lattices = append(bb.Lattices, Lattice{N: n, O: f3(o)})
	return kit{bb: bb, a: bb.anchor(a[0], a[1], a[2]), l: len(bb.Lattices)}
}

func (k kit) add(d Decor) *Decor {
	d.A = k.a
	d.L = k.l
	d.G = k.bb.group
	if d.M == "" && d.Col == k.bb.paint && k.bb.paint != ([3]float32{}) {
		d.Pt = true
	}
	if d.Q == ([4]float32{}) {
		d.Q = [4]float32{1, 0, 0, 0}
	}
	k.bb.Decor = append(k.bb.Decor, d)
	return &k.bb.Decor[len(k.bb.Decor)-1]
}

func (k kit) box(c, h Vec3, q Quat, col [3]float32, m string) *Decor {
	return k.add(Decor{S: "box", C: f3(c), H: f3(h), Q: q4(q), Col: col, M: m})
}

func (k kit) cyl(c, axis Vec3, r, halfLen float64, col [3]float32, m string) *Decor {
	return k.add(Decor{S: "cyl", C: f3(c), H: [3]float32{float32(r), float32(halfLen), 0}, Q: q4(quatYTo(axis)), Col: col, M: m})
}

func (k kit) ring(c, axis Vec3, big, small float64, col [3]float32) *Decor {
	return k.add(Decor{S: "ring", C: f3(c), H: [3]float32{float32(big), float32(small), 0}, Q: q4(quatYTo(axis)), Col: col})
}

func (k kit) sphere(c Vec3, r float64, col [3]float32, m string) *Decor {
	return k.add(Decor{S: "sphere", C: f3(c), H: [3]float32{float32(r), 0, 0}, Col: col, M: m})
}

// lampFrame places the parts of a lamp unit in the unit's own frame: origin
// p, turned by q (a housing swept back along the body, or slanted). Offsets
// and axes are local to the lamp (X out of the lens), so lenses, bezels and
// indicators turn with their housing and always face out of it.
type lampFrame struct {
	k kit
	p Vec3
	q Quat
}

// sweep is the lamp frame of a housing swept back towards the body side by
// angle a (radians; ys is +1 on the left, -1 on the right): its outer end
// sits further back and its lens faces forward and slightly outward.
func (k kit) sweep(p Vec3, ys, a float64) lampFrame {
	return lampFrame{k, p, QuatFromAxisAngle(V(0, 0, 1), ys*a)}
}

// slant is the frame of a housing whose outer end is raised by angle a.
func (k kit) slant(p Vec3, ys, a float64) lampFrame {
	return lampFrame{k, p, QuatFromAxisAngle(V(1, 0, 0), ys*a)}
}

func (f lampFrame) box(off, h Vec3, col [3]float32, m string) *Decor {
	return f.k.box(f.p.Add(f.q.Rotate(off)), h, f.q, col, m)
}

func (f lampFrame) cyl(off, axis Vec3, r, halfLen float64, col [3]float32, m string) *Decor {
	return f.k.cyl(f.p.Add(f.q.Rotate(off)), f.q.Rotate(axis), r, halfLen, col, m)
}

// animate tags an item for animation around/along an axis.
func (d *Decor) animate(tag string, pivot, axis Vec3) {
	d.T, d.P, d.X = tag, f3(pivot), f3(axis)
}

// --------------------------------------------------------------- grilles --

func (bb *BodyBuild) grilleDecor(l Look, a int, c Vec3, nose *station) {
	if bb.kxGrille(l, a, c, nose) || bb.truckGrille(l, a, c, nose) || bb.civGrille(l, a, c, nose) || bb.toraGrille(l, a, c, nose) || bb.sparrowGrille(l, a, c, nose) || bb.aobaGrille(l, a, c, nose) || bb.vireoGrille(l, a, c, nose) || bb.rustyGrille(l, a, c, nose) {
		return
	}
	k := bb.kit(a)
	h := (nose.topZ - nose.floorZ) // body height at the nose
	switch l.Grille {
	case "chrome_bars": // 1980s sedan: wide chrome frame, horizontal bars, badge
		w, ht := nose.hw*0.42, h*0.17
		k.box(c, V(0.02, w, ht), QuatIdent, colBlack, "")
		for _, s := range []float64{-1, 1} {
			k.box(c.Add(V(0.01, 0, s*ht)), V(0.02, w+0.02, 0.012), QuatIdent, l.Chrome, "")
			k.box(c.Add(V(0.01, s*w, 0)), V(0.02, 0.012, ht+0.012), QuatIdent, l.Chrome, "")
		}
		for i := 0; i < 5; i++ {
			z := -ht + (float64(i)+1)*2*ht/6
			k.box(c.Add(V(0.015, 0, z)), V(0.008, w, 0.006), QuatIdent, l.Chrome, "")
		}
		k.box(c.Add(V(0.03, 0, 0)), V(0.01, 0.05, 0.035), QuatIdent, l.Accent, "")
	case "halcyon_teeth": // late 1950s: a wide chrome mouth, two bars and a row of chrome teeth
		w, ht := nose.hw*0.62, h*0.15
		cc := c.Add(V(0, 0, -h*0.05))
		k.box(cc, V(0.02, w, ht), QuatIdent, colBlack, "")
		for _, s := range []float64{-1, 1} {
			k.box(cc.Add(V(0.012, 0, s*ht)), V(0.025, w+0.03, 0.016), QuatIdent, l.Chrome, "")
			k.cyl(cc.Add(V(0.012, s*(w+0.02), 0)), V(0, 0, 1), 0.022, ht+0.01, l.Chrome, "")
		}
		k.box(cc.Add(V(0.016, 0, ht*0.3)), V(0.01, w, 0.008), QuatIdent, l.Chrome, "")
		for i := -6; i <= 6; i++ { // the teeth
			k.box(cc.Add(V(0.02, float64(i)*w/6.8, -ht*0.3)), V(0.018, 0.014, ht*0.55), QuatIdent, l.Chrome, "")
		}
		k.cyl(c.Add(V(0.03, 0, h*0.16)), V(1, 0, 0), 0.045, 0.008, l.Accent, "") // round badge
	case "mesh": // sports car: low wide trapezoid intake with diagonal mesh
		w, ht := nose.hw*0.6, h*0.16
		cc := c.Add(V(0, 0, -h*0.12))
		k.box(cc, V(0.02, w, ht), QuatIdent, colBlack, "")
		for i := -6; i <= 6; i++ {
			y := float64(i) * w / 6.5
			for _, ang := range []float64{0.6, -0.6} {
				k.box(cc.Add(V(0.012, y, 0)), V(0.004, 0.004, ht*1.05), QuatFromAxisAngle(V(1, 0, 0), ang), V3c(0.08, 0.08, 0.09), "")
			}
		}
		k.box(cc.Add(V(0.01, 0, ht)), V(0.02, w+0.02, 0.01), QuatIdent, scaleCol(l.Trim, 1), "")
		k.box(c.Add(V(0.02, 0, h*0.14)), V(0.008, 0.04, 0.02), QuatIdent, l.Accent, "")
	case "crosshair": // pickup: huge chrome grille with a heavy cross bar
		w, ht := nose.hw*0.55, h*0.22
		k.box(c, V(0.02, w, ht), QuatIdent, colBlack, "")
		k.box(c.Add(V(0.015, 0, 0)), V(0.025, w+0.04, 0.05), QuatIdent, l.Chrome, "")
		k.box(c.Add(V(0.015, 0, 0)), V(0.025, 0.05, ht+0.03), QuatIdent, l.Chrome, "")
		for _, s := range []float64{-1, 1} {
			k.box(c.Add(V(0.01, 0, s*(ht+0.02))), V(0.025, w+0.05, 0.03), QuatIdent, l.Chrome, "")
			k.box(c.Add(V(0.01, s*(w+0.02), 0)), V(0.025, 0.03, ht+0.05), QuatIdent, l.Chrome, "")
			for i := 1; i <= 3; i++ {
				k.box(c.Add(V(0.008, s*float64(i)*w/4, 0)), V(0.01, 0.008, ht), QuatIdent, scaleCol(l.Chrome, 0.7), "")
			}
		}
		k.box(c.Add(V(0.045, 0, 0)), V(0.01, 0.09, 0.06), QuatIdent, l.Accent, "")
	case "slots": // off-roader: body-coloured panel with five tall slots
		w, ht := nose.hw*0.5, h*0.2
		k.box(c, V(0.02, w, ht), QuatIdent, l.Trim, "")
		for i := -2; i <= 2; i++ {
			k.box(c.Add(V(0.012, float64(i)*w/2.7, 0)), V(0.012, w/9, ht*0.8), QuatIdent, colBlack, "")
		}
		k.box(c.Add(V(0.02, 0, -ht-0.06)), V(0.03, w*1.1, 0.03), QuatIdent, V3c(0.15, 0.15, 0.15), "")
	case "slats": // van: wide black plastic grille, three slats, round badge
		w, ht := nose.hw*0.62, h*0.14
		k.box(c, V(0.02, w, ht), QuatIdent, colBlack, "")
		for i := -1; i <= 1; i++ {
			k.box(c.Add(V(0.012, 0, float64(i)*ht*0.6)), V(0.01, w*0.98, 0.012), QuatIdent, V3c(0.12, 0.12, 0.13), "")
		}
		k.cyl(c.Add(V(0.03, 0, 0)), V(1, 0, 0), 0.05, 0.01, l.Chrome, "")
		k.box(c.Add(V(0.01, 0, -ht-0.12)), V(0.015, w*0.7, 0.04), QuatIdent, colBlack, "")
	case "beak": // microtruck: small V of cream louvres pointing down, round badge
		w, ht := nose.hw*0.34, h*0.16
		k.box(c, V(0.02, w, ht), QuatIdent, scaleCol(l.Trim, 0.35), "")
		for i := 0; i < 4; i++ {
			z := ht*0.7 - float64(i)*ht*0.45
			ww := w * (1 - float64(i)*0.2)
			for _, s := range []float64{-1, 1} {
				k.box(c.Add(V(0.014, s*ww/2, z)), V(0.008, ww/2, 0.012), QuatFromAxisAngle(V(1, 0, 0), s*0.35), l.Trim, "")
			}
		}
		k.cyl(c.Add(V(0.03, 0, ht+0.05)), V(1, 0, 0), 0.045, 0.01, l.Chrome, "")
		k.cyl(c.Add(V(0.036, 0, ht+0.05)), V(1, 0, 0), 0.03, 0.004, l.Seat, "")
	}
}

// tagLamps gives the untagged emissive lenses added since first (white
// headlamp lenses, or red tail lamps) a lighting-channel tag, so renderers
// can dim them per channel. Indicators and reversing lamps stay untagged.
func (bb *BodyBuild) tagLamps(first int, kind [3]float32, tag string) {
	for i := first; i < len(bb.Decor); i++ {
		d := &bb.Decor[i]
		if d.M != "emit" || d.T != "" {
			continue
		}
		c := d.Col
		red := c[0] > 0.5 && c[1] < 0.2 && c[2] < 0.2
		white := c[0] > 1 && c[1] > 1 && c[2] > 0.9
		if (kind == colRed && red) || (kind == colLens && white) {
			d.T = tag
		}
	}
}

// V3c is a colour constructor.
func V3c(r, g, b float32) [3]float32 { return [3]float32{r, g, b} }

// ---------------------------------------------------------------- lights --

func (bb *BodyBuild) headlightDecor(l Look, a int, p Vec3, ys float64) {
	k := bb.kit(a)
	first := len(bb.Decor)
	defer bb.tagLamps(first, colLens, "lamp_head")
	if bb.kxHeadlight(l, k, p, ys) || bb.toraHeadlight(l, k, p, ys) || bb.aobaHeadlight(l, k, p, ys) || bb.vireoHeadlight(l, k, p, ys) {
		return
	}
	switch l.Headlight {
	case "sealed_rect":
		k.box(p, V(0.02, 0.13, 0.065), QuatIdent, l.Chrome, "")
		k.box(p.Add(V(0.012, 0, 0)), V(0.012, 0.115, 0.05), QuatIdent, colLens, "emit")
		k.box(p.Add(V(0.01, -ys*0.17, 0)), V(0.01, 0.035, 0.04), QuatIdent, colAmber, "emit")
	case "led_slim":
		f := k.slant(p, ys, 0.18)
		f.box(V(0, 0, 0), V(0.03, 0.17, 0.035), colBlack, "")
		f.box(V(0.032, 0, 0.012), V(0.006, 0.15, 0.006), colLens, "emit")
		f.box(V(0.032, -ys*0.05, -0.012), V(0.006, 0.08, 0.008), colLens, "emit")
	case "quad_rect":
		k.box(p, V(0.02, 0.16, 0.09), QuatIdent, l.Chrome, "")
		for _, dy := range []float64{-0.075, 0.075} {
			k.box(p.Add(V(0.012, dy, 0.015)), V(0.012, 0.065, 0.045), QuatIdent, colLens, "emit")
		}
		k.box(p.Add(V(0.012, 0, -0.07)), V(0.01, 0.14, 0.015), QuatIdent, colAmber, "emit")
	case "round":
		k.cyl(p, V(1, 0, 0), 0.095, 0.025, l.Chrome, "")
		k.cyl(p.Add(V(0.02, 0, 0)), V(1, 0, 0), 0.08, 0.01, colLens, "emit")
		k.cyl(p.Add(V(0.01, -ys*0.16, -0.04)), V(1, 0, 0), 0.03, 0.01, colAmber, "emit")
	case "square_inset": // square lamp set into the flat fascia: black bezel, chrome ring, amber below
		k.box(p.Add(V(-0.01, 0, -0.02)), V(0.025, 0.11, 0.115), QuatIdent, colBlack, "")
		k.box(p.Add(V(0.004, 0, 0.012)), V(0.012, 0.095, 0.075), QuatIdent, l.Chrome, "")
		k.box(p.Add(V(0.014, 0, 0.012)), V(0.006, 0.082, 0.064), QuatIdent, colLens, "emit")
		k.box(p.Add(V(0.01, 0, -0.105)), V(0.008, 0.09, 0.022), QuatIdent, colAmber, "emit")
	case "tall":
		k.box(p.Add(V(0, 0, 0.03)), V(0.02, 0.1, 0.12), QuatIdent, colBlack, "")
		k.box(p.Add(V(0.012, 0, 0.06)), V(0.012, 0.085, 0.07), QuatIdent, colLens, "emit")
		k.box(p.Add(V(0.012, 0, -0.06)), V(0.012, 0.085, 0.03), QuatIdent, colAmber, "emit")
	}
}

func (bb *BodyBuild) taillightDecor(l Look, a int, p Vec3, ys float64) {
	k := bb.kit(a)
	first := len(bb.Decor)
	defer bb.tagLamps(first, colRed, "lamp_rear")
	if bb.kxTaillight(l, k, p, ys) || bb.toraTaillight(l, k, p, ys) || bb.aobaTaillight(l, k, p, ys) || bb.vireoTaillight(l, k, p, ys) {
		return
	}
	switch l.Taillight {
	case "wide_bar":
		k.box(p, V(0.02, 0.26, 0.06), QuatIdent, l.Chrome, "")
		k.box(p.Add(V(-0.012, 0, 0)), V(0.012, 0.24, 0.05), QuatIdent, colRed, "emit")
		k.box(p.Add(V(-0.014, ys*0.12, 0)), V(0.012, 0.06, 0.048), QuatIdent, V3c(1.4, 1.4, 1.3), "emit")
	case "led_strip":
		k.box(p, V(0.02, 0.22, 0.025), QuatIdent, colBlack, "")
		k.box(p.Add(V(-0.012, 0, 0)), V(0.008, 0.21, 0.008), QuatIdent, V3c(1.6, 0.05, 0.03), "emit")
	case "vertical":
		k.box(p.Add(V(0, 0, 0.02)), V(0.02, 0.06, 0.16), QuatIdent, l.Chrome, "")
		k.box(p.Add(V(-0.012, 0, 0.07)), V(0.012, 0.05, 0.07), QuatIdent, colRed, "emit")
		k.box(p.Add(V(-0.012, 0, -0.06)), V(0.012, 0.05, 0.04), QuatIdent, colAmber, "emit")
	case "corner":
		k.box(p, V(0.03, 0.08, 0.1), QuatIdent, colBlack, "")
		k.box(p.Add(V(-0.02, 0, 0.03)), V(0.012, 0.07, 0.05), QuatIdent, colRed, "emit")
		k.box(p.Add(V(-0.02, 0, -0.06)), V(0.012, 0.07, 0.025), QuatIdent, V3c(1.4, 1.4, 1.3), "emit")
	case "tall":
		k.box(p.Add(V(0, 0, 0.08)), V(0.02, 0.07, 0.22), QuatIdent, colBlack, "")
		k.box(p.Add(V(-0.012, 0, 0.16)), V(0.012, 0.06, 0.12), QuatIdent, colRed, "emit")
		k.box(p.Add(V(-0.012, 0, -0.03)), V(0.012, 0.06, 0.06), QuatIdent, colAmber, "emit")
	}
}

func (bb *BodyBuild) mirrorDecor(l Look, a int, p Vec3, ys float64, paint [3]float32) {
	if bb.truckMirror(l, a, p, ys) {
		return
	}
	k := bb.kit(a)
	out := V(0, ys, 0)
	switch l.Mirror {
	case "chrome":
		k.box(p.Add(out.Scale(-0.03)), V(0.015, 0.03, 0.012), QuatIdent, l.Chrome, "")
		k.cyl(p.Add(out.Scale(0.03)).Add(V(0, 0, 0.03)), V(1, 0, 0), 0.055, 0.02, l.Chrome, "")
		k.cyl(p.Add(out.Scale(0.03)).Add(V(-0.022, 0, 0.03)), V(1, 0, 0), 0.048, 0.003, colGlass, "")
	case "aero":
		k.box(p.Add(out.Scale(-0.02)), V(0.04, 0.03, 0.01), QuatIdent, colBlack, "")
		k.box(p.Add(out.Scale(0.04)).Add(V(0, 0, 0.03)), V(0.035, 0.07, 0.045), QuatFromYaw(ys*0.2), paint, "")
		k.box(p.Add(out.Scale(0.04)).Add(V(-0.037, 0, 0.03)), V(0.003, 0.06, 0.035), QuatFromYaw(ys*0.2), colGlass, "")
	case "tow":
		for _, dz := range []float64{-0.04, 0.12} {
			k.box(p.Add(out.Scale(0.08)).Add(V(0, 0, dz)), V(0.01, 0.1, 0.01), QuatIdent, l.Chrome, "")
		}
		k.box(p.Add(out.Scale(0.18)).Add(V(0, 0, 0.05)), V(0.03, 0.06, 0.11), QuatIdent, colBlack, "")
		k.box(p.Add(out.Scale(0.18)).Add(V(-0.032, 0, 0.05)), V(0.003, 0.05, 0.1), QuatIdent, colGlass, "")
	case "square":
		k.box(p.Add(out.Scale(0.02)), V(0.02, 0.04, 0.012), QuatIdent, colBlack, "")
		k.box(p.Add(out.Scale(0.07)).Add(V(0, 0, 0.04)), V(0.025, 0.07, 0.07), QuatIdent, colBlack, "")
		k.box(p.Add(out.Scale(0.07)).Add(V(-0.027, 0, 0.04)), V(0.003, 0.06, 0.06), QuatIdent, colGlass, "")
	case "van":
		k.box(p.Add(out.Scale(0.05)), V(0.015, 0.06, 0.012), QuatIdent, colBlack, "")
		k.box(p.Add(out.Scale(0.12)).Add(V(0, 0, 0.08)), V(0.03, 0.07, 0.15), QuatIdent, colBlack, "")
		k.box(p.Add(out.Scale(0.12)).Add(V(-0.032, 0, 0.1)), V(0.003, 0.06, 0.1), QuatIdent, colGlass, "")
		k.box(p.Add(out.Scale(0.12)).Add(V(-0.032, 0, -0.03)), V(0.003, 0.06, 0.025), QuatIdent, colGlass, "")
	}
}

func (bb *BodyBuild) plateDecor(a int, p Vec3, dir float64) {
	k := bb.kit(a)
	k.box(p, V(0.006, 0.26, 0.06), QuatIdent, colPlate, "")
	for i := -3; i <= 3; i++ {
		k.box(p.Add(V(dir*0.007, float64(i)*0.06, 0)), V(0.002, 0.018, 0.03), QuatIdent, V3c(0.05, 0.05, 0.12), "")
	}
}

func (bb *BodyBuild) exhaustDecor(l Look, a int, p Vec3) {
	k := bb.kit(a)
	if bb.customExhaust(l, k, p) {
		return
	}
	k.cyl(p.Add(V(0.15, 0, 0)), V(1, 0, 0), 0.03, 0.2, V3c(0.25, 0.24, 0.22), "")
	k.cyl(p.Add(V(-0.05, 0, 0)), V(1, 0, 0), 0.035, 0.03, l.Chrome, "")
	if l.Interior == "sport" { // twin tips
		k.cyl(p.Add(V(-0.05, 0.1, 0)), V(1, 0, 0), 0.035, 0.03, l.Chrome, "")
		k.box(p.Add(V(0.05, 0.05, 0)), V(0.03, 0.06, 0.02), QuatIdent, V3c(0.2, 0.2, 0.2), "")
	}
}

// ------------------------------------------------------- panel details --

func (bb *BodyBuild) doorDecor(def *Def, pr *panelResult, dr [2]float64, y, ys, zb, zt float64, rear int) {
	l := def.Look
	k := bb.kit(pr.anchor)
	// Outside handle near the latch edge.
	k.box(V(dr[0]+0.13, y+ys*0.012, zt-0.1), V(0.07, 0.012, 0.015), QuatIdent, l.Chrome, "")
	in := y - ys*0.06 // inner face
	// Inner door panel: armrest, pull handle, pocket, speaker.
	k.box(V((dr[0]+dr[1])/2, in-ys*0.03, zb+(zt-zb)*0.55), V((dr[1]-dr[0])*0.35, 0.035, 0.025), QuatIdent, scaleCol(l.Cabin, 0.8), "")
	k.box(V((dr[0]+dr[1])/2, in-ys*0.012, zb+0.15), V((dr[1]-dr[0])*0.4, 0.015, 0.07), QuatIdent, scaleCol(l.Cabin, 0.6), "")
	k.cyl(V(dr[1]-0.25, in-ys*0.008, zb+0.12), V(0, ys, 0), 0.06, 0.006, colBlack, "")
	switch baseStyle(l.Interior) {
	case "vintage", "classic": // window winder and wood strip
		k.cyl(V(dr[0]+0.3, in-ys*0.02, zt-0.18), V(0, ys, 0), 0.03, 0.01, l.Chrome, "")
		k.box(V(dr[0]+0.33, in-ys*0.04, zt-0.18), V(0.06, 0.008, 0.008), QuatIdent, l.Chrome, "")
		k.box(V((dr[0]+dr[1])/2, in-ys*0.008, zt-0.06), V((dr[1]-dr[0])*0.45, 0.008, 0.02), QuatIdent, l.Accent, "")
	case "sport":
		k.box(V((dr[0]+dr[1])/2, in-ys*0.01, zt-0.08), V((dr[1]-dr[0])*0.42, 0.008, 0.01), QuatIdent, l.Accent, "")
	case "commercial", "work":
		k.box(V(dr[0]+0.25, in-ys*0.02, zt-0.15), V(0.05, 0.015, 0.03), QuatIdent, colBlack, "")
	}
}

func (bb *BodyBuild) hoodDecor(def *Def, pr *panelResult, x0, x1, z0, z1 float64) {
	l := def.Look
	k := bb.kit(pr.anchor)
	mid := V((x0+x1)/2, 0, (z0+z1)/2+0.012)
	switch def.Look.Interior {
	case "sport": // twin heat-extractor vents
		for _, y := range []float64{-0.3, 0.3} {
			k.box(mid.Add(V(0.1, y, 0)), V(0.16, 0.08, 0.01), QuatIdent, colBlack, "")
		}
	case "offroad": // hood clamps and centre bulge
		for _, y := range []float64{-0.6, 0.6} {
			k.box(V(x1-0.05, y, z1+0.01), V(0.04, 0.025, 0.015), QuatIdent, colBlack, "")
		}
		k.box(mid, V((x1-x0)*0.35, 0.25, 0.02), QuatIdent, def.Color, "")
	case "vintage", "classic": // hood ornament
		k.box(V(x1-0.03, 0, z1+0.03), V(0.03, 0.006, 0.025), QuatIdent, l.Chrome, "")
	case "work": // power bulge
		k.box(mid, V((x1-x0)*0.4, 0.3, 0.035), QuatIdent, def.Color, "")
	}
	bb.kxHood(def, k, x0, x1, z0, z1)
	// Wiper arms sit on the cowl just behind the hood (body-anchored).
	ka := bb.kit(bb.stationAnchor(bb.shape.CabinFront, false))
	for _, y := range []float64{0.35, -0.15} {
		ka.box(V(bb.shape.CabinFront-0.02, y, bb.topAt(bb.shape.CabinFront)+0.03), V(0.01, 0.24, 0.008), QuatFromYaw(0.08), colBlack, "")
	}
}

func (bb *BodyBuild) trunkDecor(def *Def, pr *panelResult, x, z0, z1 float64) {
	l := def.Look
	k := bb.kit(pr.anchor)
	switch def.Look.Interior {
	case "vintage", "classic":
		k.box(V(x-0.25, 0, z1+0.02), V(0.03, 0.12, 0.01), QuatIdent, l.Chrome, "") // badge
	case "sport":
		k.box(V(x-0.1, 0, z1+0.015), V(0.02, 0.08, 0.006), QuatIdent, l.Accent, "")
	case "work": // tailgate lettering and handle
		k.box(V(x-0.012, 0, (z0+z1)/2+0.05), V(0.006, 0.45, 0.05), QuatIdent, l.Chrome, "")
		k.box(V(x-0.012, 0, z1-0.06), V(0.01, 0.1, 0.02), QuatIdent, colBlack, "")
	case "offroad", "commercial":
		k.box(V(x-0.012, 0, (z0+z1)/2), V(0.01, 0.1, 0.025), QuatIdent, colBlack, "")
		if def.Look.Interior == "commercial" { // barn door seam
			k.box(V(x-0.008, 0, (z0+z1)/2), V(0.004, 0.006, (z1-z0)/2), QuatIdent, colBlack, "")
		}
	}
}

// ---------------------------------------------------------------- extras --

func (bb *BodyBuild) extras(def *Def, front, trunk []int32) {
	sh := bb.shape
	k := def.Strength
	l := def.Look
	// Heavy extras bolt to the rear structure (not just the thin lid/hatch
	// skin), as real wings and spare-wheel carriers do.
	rearStruct := append(bb.stationNodes(bb.xr-0.01, bb.sts[2].x+0.01, false), trunk...)
	for _, e := range l.Extras {
		defer func(name string, n int) { // label the assembly this extra created (if any)
			if n < len(bb.groups) && bb.groups[n].part == PartExtra {
				bb.groups[n].label = name
			}
		}(e, len(bb.groups))
		switch e {
		case "spoiler": // rear wing on the trunk lid
			p := V(bb.sts[1].x+0.08, 0, bb.topAt(bb.sts[1].x)+0.06)
			ids, a := bb.unit(PartExtra, p, V(0, 0.4, 0), V(0, 0, 0.12), V(0.12, 0, 0), 4)
			bb.mount(PartExtra, ids, rearStruct, 2500, k)
			kt := bb.kit(a)
			for _, y := range []float64{-0.45, 0.45} {
				kt.box(p.Add(V(0, y, 0.06)), V(0.04, 0.015, 0.06), QuatIdent, colBlack, "")
			}
			kt.box(p.Add(V(-0.02, 0, 0.13)), V(0.12, sh.HalfWidth*0.82, 0.012), QuatFromAxisAngle(V(0, 1, 0), 0.12), def.Color, "")
		case "spare_wheel": // spare tyre on the rear hatch
			p := V(bb.xr-0.2, 0, bb.sts[0].topZ-0.05)
			ids, a := bb.unit(PartExtra, p, V(0, 0.2, 0), V(0, 0, 0.2), V(0.15, 0, 0), 22)
			bb.mount(PartExtra, ids, rearStruct, 6000, k)
			kt := bb.kit(a)
			kt.cyl(p, V(1, 0, 0), 0.38, 0.12, colRubber, "")
			kt.cyl(p.Add(V(-0.01, 0, 0)), V(1, 0, 0), 0.22, 0.12, l.RimColor, "")
			kt.cyl(p.Add(V(-0.125, 0, 0)), V(1, 0, 0), 0.3, 0.005, l.Trim, "")
		case "roof_rack": // ladder rack over the roof
			r0 := math.Max(bb.xr, sh.RoofRear)
			roof := append(bb.stationNodes(r0, sh.RoofFront, true), bb.stationNodes(r0, sh.RoofFront, false)...)
			p := V((r0+sh.RoofFront)/2, 0, sh.RoofZ+0.08)
			ids, a := bb.unit(PartExtra, p, V(0.6, 0, 0), V(0, 0.4, 0), V(0, 0, 0.06), 12)
			bb.mount(PartExtra, ids, roof, 4000, k)
			kt := bb.kit(a)
			half := (sh.RoofFront - r0) * 0.42
			ry := math.Min(0.55, sh.HalfWidth-sh.RoofInset-0.08)
			for _, y := range []float64{-ry, ry} {
				kt.box(p.Add(V(0, y, 0)), V(half, 0.02, 0.02), QuatIdent, V3c(0.4, 0.4, 0.42), "")
			}
			for i := -3; i <= 3; i++ {
				kt.box(p.Add(V(float64(i)*half/3.2, 0, 0.02)), V(0.015, 0.6, 0.012), QuatIdent, V3c(0.4, 0.4, 0.42), "")
			}
		case "bull_bar": // tubular front guard
			p := V(bb.xf+0.12, 0, bb.sts[len(bb.sts)-1].floorZ+0.25)
			ids, a := bb.unit(PartExtra, p, V(0, 0.4, 0), V(0, 0, 0.3), V(-0.15, 0, 0), 14)
			bb.mount(PartExtra, ids, front, 6000, k)
			kt := bb.kit(a)
			for _, y := range []float64{-0.32, 0.32} {
				kt.cyl(p.Add(V(0, y, 0.18)), V(0, 0, 1), 0.03, 0.3, colBlack, "")
			}
			kt.cyl(p.Add(V(0, 0, 0.45)), V(0, 1, 0), 0.03, 0.36, colBlack, "")
			kt.cyl(p.Add(V(0, 0, 0)), V(0, 1, 0), 0.035, 0.55, colBlack, "")
			kt.box(p.Add(V(0.02, 0, 0.22)), V(0.01, 0.3, 0.12), QuatIdent, V3c(0.1, 0.1, 0.1), "")
		case "sport_bar": // pickup roll bar behind the cab
			x := sh.CabinRear - 0.15
			bed := bb.stationNodes(x-0.5, x+0.5, false)
			p := V(x, 0, bb.topAt(x)+0.3)
			ids, a := bb.unit(PartExtra, p, V(0, 0.5, 0), V(0, 0, 0.25), V(-0.2, 0, 0), 16)
			bb.mount(PartExtra, ids, bed, 6000, k)
			kt := bb.kit(a)
			for _, y := range []float64{-0.8, 0.8} {
				kt.cyl(p.Add(V(0, y, -0.15)), V(0, 0, 1), 0.035, 0.32, colBlack, "")
			}
			kt.cyl(p.Add(V(0, 0, 0.17)), V(0, 1, 0), 0.035, 0.82, colBlack, "")
			for _, y := range []float64{-0.35, 0.35} {
				kt.cyl(p.Add(V(0.03, y, 0.2)), V(1, 0, 0), 0.07, 0.04, colBlack, "")
				kt.cyl(p.Add(V(0.075, y, 0.2)), V(1, 0, 0), 0.06, 0.005, colLens, "emit")
			}
		case "bed_cage": // tubular cargo cage around the open bed
			x0, x1 := bb.xr+0.08, sh.CabinRear-0.06
			bed := bb.stationNodes(bb.xr-0.01, sh.CabinRear+0.3, false)
			p := V((x0+x1)/2, 0, sh.DeckZ+0.25)
			ids, a := bb.unit(PartExtra, p, V(0.4, 0, 0), V(0, 0.4, 0), V(0, 0, 0.2), 10)
			bb.mount(PartExtra, ids, bed, 3000, k)
			kt := bb.kit(a)
			hx, hy := (x1-x0)/2, sh.HalfWidth-0.04
			for _, sx := range []float64{-1, 1} {
				for _, sy := range []float64{-1, 1} {
					kt.cyl(p.Add(V(sx*hx, sy*hy, -0.02)), V(0, 0, 1), 0.018, 0.27, l.Trim, "")
				}
				kt.cyl(p.Add(V(sx*hx, 0, 0.25)), V(0, 1, 0), 0.018, hy, l.Trim, "")
			}
			for _, sy := range []float64{-1, 1} {
				for _, z := range []float64{0.25, 0.08} {
					kt.cyl(p.Add(V(0, sy*hy, z)), V(1, 0, 0), 0.016, hx, l.Trim, "")
				}
			}
		default:
			if !bb.truckExtra(def, e, front, rearStruct) && !bb.kxExtra(def, e, front, rearStruct) && !bb.civExtra(def, e) && !bb.aobaExtra(def, e, front) {
				bb.customExtra(def, e, rearStruct)
			}
		}
	}
	// Chrome side strip on the vintage sedan, flares on the off-roader:
	// body-anchored styling.
	switch l.Interior {
	case "vintage", "classic":
		for i := 1; i < len(bb.sts)-2; i++ {
			a, c := &bb.sts[i], &bb.sts[i+1]
			for sd, ys := range []float64{1, -1} {
				z := (a.floorZ + a.topZ) / 2
				bb.kit(bb.anchor(a.F[sd], c.F[sd], a.T[sd])).box(V((a.x+c.x)/2, ys*(a.hw+0.045), z), V((c.x-a.x)/2, 0.006, 0.01), QuatIdent, l.Chrome, "")
			}
		}
	case "offroad":
		for _, ax := range []float64{sh.Wheelbase / 2, -sh.Wheelbase / 2} {
			for _, ys := range []float64{1, -1} {
				ka := bb.kit(bb.stationAnchor(ax, false))
				for _, dx := range []float64{-1, 1} {
					ka.box(V(ax+dx*(bb.archHalf+0.02), ys*(sh.HalfWidth+0.05), sh.FloorZ+0.25), V(0.06, 0.04, 0.2), QuatFromAxisAngle(V(0, 1, 0), -dx*0.4), colBlack, "")
				}
			}
		}
	case "sport":
		for _, ys := range []float64{1, -1} {
			ka := bb.kit(bb.stationAnchor(sh.CabinRear+0.3, false))
			ka.box(V(sh.CabinRear+0.2, ys*(sh.HalfWidth+0.025), sh.FloorZ+0.35), V(0.18, 0.01, 0.08), QuatIdent, colBlack, "")
		}
	case "commercial":
		for sd, ys := range []float64{1, -1} {
			for i := 1; i < len(bb.sts)-2; i++ {
				a, c := &bb.sts[i], &bb.sts[i+1]
				if a.x > sh.CabinFront-1.3 {
					continue
				}
				bb.kit(bb.anchor(a.F[sd], c.F[sd], a.T[sd])).box(V((a.x+c.x)/2, ys*(a.hw+0.03), a.topZ-0.15), V((c.x-a.x)/2, 0.004, 0.06), QuatIdent, l.Accent, "")
			}
		}
	}
}
