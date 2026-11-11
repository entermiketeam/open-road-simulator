package vehicle

import . "openroad/sim/mathx"

// The Hauler "Rust Bucket": an old Hauler 1500 that has seen thirty
// winters. Faded paint gone chalky, rust bubbling through the sills, the
// arches and the panel edges (renderers paint it from Look.Extras "rust"),
// but a breathed-on V8 under the bonnet and a lower final drive: an old,
// fast pickup. Lent for Escape (an Arden mission), and free to drive.
func init() {
	base, ok := defs["pickup"]
	if !ok {
		return
	}
	d := *base
	d.ID, d.Name, d.Order = "pickup_rusty", "Hauler 1500 'Rust Bucket'", base.Order
	d.Description = "Thirty-year-old Hauler: faded paint and rust everywhere, but a breathed-on 5.0 V8. Old, loud and fast."
	d.Color = [3]float32{0.42, 0.2, 0.15} // sun-faded red
	d.Look.Extras = append(append([]string(nil), base.Look.Extras...), "rust")
	d.Look.Chrome = V3c(0.42, 0.4, 0.37) // pitted chrome
	d.Look.Grille = "rusty_bars"         // the original grille long gone: a home-made one
	d.Look.Interior = "rusty"            // torn vinyl and a cracked dash
	pt := d.Powertrain
	pt.Engine.Name = "5.0 V8 (breathed on)"
	pt.Engine.Torque = nil
	for _, c := range base.Powertrain.Engine.Torque {
		c.Torque *= 1.22
		pt.Engine.Torque = append(pt.Engine.Torque, c)
	}
	pt.Engine.RedlineRPM += 400
	pt.Engine.LimiterRPM += 400
	pt.FinalDrive *= 0.92 // taller top gear: it runs on
	d.Powertrain = pt
	d.Mass -= 120 // no spare wheel, no carpets
	register(&d)
}

// HasExtra reports whether a vehicle carries a styling extra.
func (d *Def) HasExtra(name string) bool {
	for _, e := range d.Look.Extras {
		if e == name {
			return true
		}
	}
	return false
}

// rustyGrille: a home-made replacement grille, three bent flat bars bolted
// across a black opening, one of them missing its end, and no badge.
func (bb *BodyBuild) rustyGrille(l Look, a int, c Vec3, nose *station) bool {
	if l.Grille != "rusty_bars" {
		return false
	}
	k := bb.kit(a)
	h := nose.topZ - nose.floorZ
	w, ht := nose.hw*0.55, h*0.2
	k.box(c, V(0.02, w, ht), QuatIdent, colBlack, "")
	rust := V3c(0.3, 0.13, 0.05)
	for i, z := range []float64{-0.55, 0, 0.55} {
		ww := w
		if i == 2 {
			ww = w * 0.8 // lost its end
		}
		k.box(c.Add(V(0.016, -(w-ww), z*ht)), V(0.012, ww, 0.018), QuatFromAxisAngle(V(1, 0, 0), 0.03*float64(i-1)), rust, "")
	}
	for _, s := range []float64{-1, 1} { // bolts
		k.cyl(c.Add(V(0.03, s*w*0.95, 0)), V(1, 0, 0), 0.015, 0.01, l.Chrome, "")
	}
	return true
}
