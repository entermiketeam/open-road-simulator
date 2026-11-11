package vehicle

import (
	"fmt"
	"math"
	"sort"
	"strings"

	. "openroad/sim/mathx"
	"openroad/sim/softbody"
)

// Disassembly: any removable component of any vehicle can be taken off in
// a configuration (Def.Removed, variant id key "rm", see kx.go).
//
// Removal reuses the detachable-part machinery: a removed component's
// nodes are disabled and every beam touching them is broken, exactly as when
// a part is torn off in a crash, except that no loose piece is left behind.
// So it vanishes from the model, its mass leaves the vehicle, it no longer
// collides, and what was under it is exposed (the bay under the hood, the
// cabin behind a door). Anything that was held on only by removed
// components goes too, so nothing is left floating. Then the systems a
// component belongs to stop working:
//
//   - wheels: the corner drops onto its suspension mount; a driven wheel
//     that is missing spins its half of the differential;
//   - springs, dampers, anti-roll bars (per axle): the axle sits on its
//     bump stops / is undamped / rolls freely;
//   - radiator: no coolant, the engine overheats under load;
//   - battery or engine: the engine cannot run;
//   - air intake: the engine runs rough;
//   - steering wheel: the front wheels stay straight;
//   - lights: their lighting channels are gone; windows: open frames;
//   - seats: no seats for dummies; interior parts: their weight.
//
// Removed components never count as damage.

// Removable is one component that can be removed from a vehicle.
type Removable struct {
	Key      string  `json:"key"`
	Name     string  `json:"name"`
	Category string  `json:"category"`
	MassKg   float64 `json:"mass_kg"`
	Effect   string  `json:"effect,omitempty"`
}

// Decor components (no nodes of their own) and their nominal masses.
var decorParts = []struct {
	key, name, cat string
	kg             float64
	effect         string
}{
	{"seats", "Seats", "Interior", 34, "No seats: crash test dummies have nowhere to sit"},
	{"dashboard", "Dashboard and gauges", "Interior", 16, "No gauges or dashboard lighting"},
	{"steering_wheel", "Steering wheel and column", "Interior", 6, "Cannot steer: the front wheels stay straight"},
	{"headliner", "Headliner, mirror and dome light", "Interior", 5, "No interior light"},
	{"trim", "Carpet, console and trim", "Interior", 14, ""},
	{"battery", "Battery", "Engine bay", 16, "No electrics: the engine cannot run"},
	{"air_intake", "Air box and intake", "Engine bay", 4, "Unfiltered intake: the engine runs rough"},
}

// Suspension components (per axle) and wheels.
var axleParts = []struct{ key, name, effect string }{
	{"springs", "springs", "No springs: the axle sits on its bump stops"},
	{"dampers", "dampers", "No dampers: the axle bounces freely"},
	{"arb", "anti-roll bar", "No anti-roll bar: much more body roll"},
}

var wheelKeys = [2][2]string{{"wheel_fl", "wheel_fr"}, {"wheel_rl", "wheel_rr"}}

// structural body parts made of the body's own side / roof nodes.
var structParts = map[string]Part{
	"roof": PartRoof, "fender_fl": PartFenderFL, "fender_fr": PartFenderFR,
	"quarter_rl": PartQuarterRL, "quarter_rr": PartQuarterRR,
}

var partNamesUI = map[string]string{
	"hood": "Hood", "trunk": "Trunk lid / tailgate", "door_fl": "Door, front left", "door_fr": "Door, front right",
	"door_rl": "Door, rear left", "door_rr": "Door, rear right", "front_bumper": "Front bumper", "rear_bumper": "Rear bumper",
	"roof": "Roof and pillars (includes the windscreen)", "fender_fl": "Front left wing panel", "fender_fr": "Front right wing panel",
	"quarter_rl": "Rear left side panel", "quarter_rr": "Rear right side panel", "grille": "Grille",
	"headlight_l": "Headlight, left (with indicator)", "headlight_r": "Headlight, right (with indicator)",
	"taillight_l": "Taillight, left", "taillight_r": "Taillight, right", "mirror_l": "Mirror, left", "mirror_r": "Mirror, right",
	"plate_front": "Front number plate", "plate_rear": "Rear number plate", "exhaust": "Exhaust and silencer",
	"windows": "All windows (glass)", "radiator": "Radiator and fans", "engine": "Engine",
	"liner_fl": "Wheel-arch liner, front left", "liner_fr": "Wheel-arch liner, front right",
	"liner_rl": "Wheel-arch liner, rear left", "liner_rr": "Wheel-arch liner, rear right",
}

func catOf(key string) string {
	switch {
	case strings.HasPrefix(key, "headlight") || strings.HasPrefix(key, "taillight"):
		return "Lights"
	case strings.HasPrefix(key, "mirror") || key == "windows":
		return "Glass & mirrors"
	case key == "exhaust" || key == "radiator" || key == "engine":
		return "Engine bay"
	case strings.HasPrefix(key, "plate") || key == "grille":
		return "Trim & accessories"
	case partNamesUI[key] != "":
		return "Body panels"
	}
	return "Trim & accessories"
}

// groupKeys names the bolted assemblies of a build uniquely (extras that
// share a label get _2, _3...).
func (bb *BodyBuild) groupKeys() []string {
	seen := map[string]int{}
	keys := make([]string, len(bb.groups))
	for i, g := range bb.groups {
		seen[g.label]++
		keys[i] = g.label
		if seen[g.label] > 1 {
			keys[i] = fmt.Sprintf("%s_%d", g.label, seen[g.label])
		}
	}
	return keys
}

// structNodes returns the body's own nodes of a structural part.
func (bb *BodyBuild) structNodes(p Part) []int32 {
	var out []int32
	for i := range bb.Body.Nodes {
		if Part(bb.Body.Nodes[i].Part) == p && !bb.attached[int32(i)] {
			if _, bolted := bb.nodeGroup[int32(i)]; !bolted {
				out = append(out, int32(i))
			}
		}
	}
	return out
}

func nodesMass(b *softbody.Body, idx []int32) float64 {
	m := 0.0
	for _, i := range idx {
		m += b.Nodes[i].Mass
	}
	return m
}

// RemovableParts lists every removable component of a definition (its
// installed configuration, before any removals).
func RemovableParts(d *Def) []Removable {
	base := *d
	base.Removed = nil
	v := New(&base, Vec3{}, 0)
	bb := v.build
	var out []Removable
	add := func(key, name string, kg float64, effect string) {
		if name == "" {
			name = strings.ReplaceAll(key, "_", " ")
			name = strings.ToUpper(name[:1]) + name[1:]
		}
		out = append(out, Removable{Key: key, Name: name, Category: catOf(key), MassKg: math.Round(kg*10) / 10, Effect: effect})
	}
	for i, key := range bb.groupKeys() {
		eff := ""
		switch {
		case strings.HasPrefix(key, "headlight"):
			eff = "Its headlight and front indicator stop working"
		case strings.HasPrefix(key, "taillight"):
			eff = "No rear, brake or rear indicator light on that side"
		case key == "exhaust":
			eff = "Much louder"
		}
		add(key, partNamesUI[key], nodesMass(bb.Body, bb.groups[i].nodes), eff)
	}
	for _, key := range []string{"fender_fl", "fender_fr", "quarter_rl", "quarter_rr", "roof"} {
		if n := bb.structNodes(structParts[key]); len(n) > 0 {
			add(key, partNamesUI[key], nodesMass(bb.Body, n), "")
		}
	}
	glass := false
	for _, t := range bb.Body.Tris {
		glass = glass || t.Material == MatGlass
	}
	if glass {
		add("windows", "", 0, "Open window frames: things can pass through")
	}
	if bb.Radiator >= 0 && len(bb.Engine) > 0 && !d.Powertrain.Engine.Electric && d.Category != CategoryTrailer {
		add("radiator", "", nodesMass(bb.Body, append([]int32{bb.Radiator}, bb.RadCore...)), "No coolant: the engine overheats under load")
		var engine []int32 // the whole engine: mass nodes, block, heads, pan and intake (enginephys.go)
		for i := range bb.Body.Nodes {
			if engineComponent(Part(bb.Body.Nodes[i].Part)) {
				engine = append(engine, int32(i))
			}
		}
		add("engine", "", nodesMass(bb.Body, engine), "No engine: the vehicle can only roll")
	}
	groups := map[string]bool{}
	for _, dc := range bb.Decor {
		groups[dc.G] = true
	}
	for _, p := range decorParts {
		if groups[p.key] {
			kg := p.kg
			if cb := bb.Cabin; cb != nil && len(cb.byKey[p.key]) > 0 {
				if physicalInterior[p.key] {
					kg = nodesMass(bb.Body, cb.byKey[p.key]) // its physical assembly
				} else {
					kg += nodesMass(bb.Body, cb.byKey[p.key]) // decor plus its physical parts (console)
				}
			}
			out = append(out, Removable{Key: p.key, Name: p.name, Category: p.cat, MassKg: kg, Effect: p.effect})
		}
	}
	for axle, a := range []*AxleDef{&d.Front, &d.Rear} {
		pos := [2]string{"front", "rear"}[axle]
		for _, s := range axleParts {
			if s.key == "arb" && a.ARB <= 0 {
				continue
			}
			out = append(out, Removable{Key: pos + "_" + s.key, Name: strings.Title(pos) + " " + s.name, Category: "Suspension", Effect: s.effect})
		}
		for side := 0; side < 2; side++ {
			name := [2][2]string{{"Wheel, front left", "Wheel, front right"}, {"Wheel, rear left", "Wheel, rear right"}}[axle][side]
			out = append(out, Removable{Key: wheelKeys[axle][side], Name: name, Category: "Wheels", MassKg: a.WheelMass,
				Effect: "That corner drops onto its suspension mount"})
		}
	}
	return out
}

// removedSet returns the removed components as a set.
func (d *Def) removedSet() map[string]bool {
	m := map[string]bool{}
	for _, k := range d.Removed {
		m[k] = true
	}
	return m
}

// physicalInterior are decor components that also have nodes of their own
// (cabin.go): their mass leaves with their nodes.
// ("trim" is mostly carpet and panels, decor: its nominal mass stays; a
// console's own nodes come on top.)
var physicalInterior = map[string]bool{"seats": true, "dashboard": true, "steering_wheel": true}

// removedDecorMass is the nominal mass of removed decor-only components.
func removedDecorMass(d *Def) float64 {
	rm, m := d.removedSet(), 0.0
	for _, p := range decorParts {
		if rm[p.key] && !physicalInterior[p.key] {
			m += p.kg
		}
	}
	return m
}

// withRemovedSuspension returns the axle definitions with removed springs,
// dampers and anti-roll bars taken out.
func removeSuspension(d *Def) {
	rm := d.removedSet()
	for i, a := range []*AxleDef{&d.Front, &d.Rear} {
		pos := [2]string{"front", "rear"}[i]
		if rm[pos+"_springs"] {
			a.SpringK = 0
		}
		if rm[pos+"_dampers"] {
			a.BumpC, a.ReboundC = a.BumpC*0.03, a.ReboundC*0.03 // only the tyres' and bushes' own damping
		}
		if rm[pos+"_arb"] {
			a.ARB = 0
		}
	}
}

// applyRemovals takes the removed components off a freshly built vehicle
// (before its frame and wheels are set up).
func (v *Vehicle) applyRemovals() {
	rm := v.Def.removedSet()
	if len(rm) == 0 {
		return
	}
	bb := v.build
	b := v.Body
	gone := map[int32]bool{}
	take := func(idx []int32) {
		for _, i := range idx {
			gone[i] = true
		}
	}
	if cb := bb.Cabin; cb != nil { // physical interior components
		for key, nodes := range cb.byKey {
			if rm[key] {
				take(nodes)
			}
		}
	}
	for i, key := range bb.groupKeys() {
		if rm[key] {
			take(bb.groups[i].nodes)
			if p := bb.groups[i].part; p != PartExtra {
				v.removedPart[p] = true
			}
		}
	}
	for key, p := range structParts {
		if rm[key] {
			take(bb.structNodes(p))
			v.removedPart[p] = true
		}
	}
	if rm["radiator"] && bb.Radiator >= 0 {
		take(append([]int32{bb.Radiator}, bb.RadCore...))
		v.removedPart[PartRadiator] = true
	}
	if rm["engine"] {
		var engine []int32
		for i := range b.Nodes {
			if engineComponent(Part(b.Nodes[i].Part)) {
				engine = append(engine, int32(i))
			}
		}
		take(engine)
		v.removedPart[PartEngine] = true
	}
	if rm["windows"] {
		for i := range b.Tris {
			if b.Tris[i].Material == MatGlass {
				b.Tris[i].Hidden = true
			}
		}
	}
	v.preBroken = map[int32]bool{}
	disable := func(set map[int32]bool) {
		for i := range b.Beams {
			bm := &b.Beams[i]
			if set[bm.A] || set[bm.B] {
				bm.Broken = true
				v.preBroken[int32(i)] = true
			}
		}
		for i := range set {
			n := &b.Nodes[i]
			n.Disabled = true
			n.Vel, n.Force = Vec3{}, Vec3{}
		}
	}
	disable(gone)
	// Whatever was held on only by removed components goes too.
	label, n := b.Components()
	if n > 1 {
		count := map[int32]int{}
		for _, r := range bb.RefNodes {
			if l := label[r]; l >= 0 {
				count[l]++
			}
		}
		main, best := int32(-1), -1
		for l, c := range count {
			if c > best {
				main, best = l, c
			}
		}
		orphans := map[int32]bool{}
		for i, l := range label {
			if l >= 0 && l != main {
				orphans[int32(i)] = true
			}
		}
		disable(orphans)
	}
	v.lastBroken = b.BrokenCount
	// Decor: removed components, and anything mounted on removed nodes.
	keep := bb.Decor[:0]
	for _, dc := range bb.Decor {
		a := bb.Anchors[dc.A]
		if rm[dc.G] || b.Nodes[a[0]].Disabled || b.Nodes[a[1]].Disabled || b.Nodes[a[2]].Disabled {
			continue
		}
		keep = append(keep, dc)
	}
	bb.Decor = keep
	v.noEngine = rm["engine"] || rm["battery"]
	v.noBattery = rm["battery"]
	v.noSteer = rm["steering_wheel"]
	v.noRadiator = rm["radiator"]
	v.rough = rm["air_intake"]
	v.noSeats = rm["seats"]
	v.NoExhaust = rm["exhaust"]
}

// removeWheels takes removed wheels off (after the wheels are set up).
func (v *Vehicle) removeWheels() {
	rm := v.Def.removedSet()
	for _, w := range v.Wheels {
		if rm[wheelKeys[w.Axle][w.Side]] {
			w.Detached, w.Contact = true, false
		}
	}
}

// Removed reports whether a component is removed from this vehicle.
func (v *Vehicle) Removed(key string) bool { return v.Def.removedSet()[key] }

// RemovedNodes lists the nodes taken off by the configuration (not those
// lost since).
func (v *Vehicle) RemovedNodes() []int32 { return v.cfgOff }

// sortedRemoved normalises a removal list (sorted, unique, no blanks).
func sortedRemoved(keys []string) []string {
	m := map[string]bool{}
	for _, k := range keys {
		if k = strings.TrimSpace(k); k != "" {
			m[k] = true
		}
	}
	var out []string
	for k := range m {
		out = append(out, k)
	}
	sort.Strings(out)
	return out
}
