package vehicle

import (
	"fmt"
	"math"
	"strings"
	"sync"

	. "openroad/sim/mathx"
	pt "openroad/sim/powertrain"
)

// Kestrel KX: a fictional Japanese sports-car series in two generations,
// each buildable from parts.
//
// A configuration picks one option for every slot (engine, chassis, rear
// body, bumper, headlights, spoiler, hood, suspension, transmission,
// drivetrain, wheels, interior, extra lights). Each option edits the
// vehicle definition: the engine's torque curve and mass, the body shape
// the soft body is generated from, springs, dampers, anti-roll bars, ride
// height, steering lock, gear ratios, differentials, tyre size and grip,
// downforce and drag, and the bolt-on parts and decor. The configured
// definition goes through the same body generator, wheels, powertrain and
// damage model as every other vehicle.
//
// Variant ids: "kx_classic@drift" (a preset) or
// "kx_classic@engine=i6_25t;wheels=sport17" (a custom build: slots not
// named keep their stock option). The plain ids kx_classic / kx_modern are
// the stock cars.

// KXSlot is one customisable slot and its options.
type KXSlot struct {
	Key     string     `json:"key"`
	Name    string     `json:"name"`
	Options []KXOption `json:"options"`
}

// KXOption is one choice for a slot.
type KXOption struct {
	Key   string `json:"key"`
	Name  string `json:"name"`
	Desc  string `json:"desc"`
	apply func(b *kxBuild)
}

// KXRule forbids an option unless another slot holds one of Allowed.
type KXRule struct {
	Slot    string   `json:"slot"`
	Option  string   `json:"option"`
	Needs   string   `json:"needs"`
	Allowed []string `json:"allowed"`
	Why     string   `json:"why"`
}

// KXPreset is a named configuration.
type KXPreset struct {
	Key    string            `json:"key"`
	Name   string            `json:"name"`
	Desc   string            `json:"desc"`
	Config map[string]string `json:"config"`
}

// KXGen is one generation of the Kestrel KX.
type KXGen struct {
	ID      string     `json:"id"`
	Name    string     `json:"name"`
	Era     string     `json:"era"`
	Slots   []KXSlot   `json:"slots"`
	Presets []KXPreset `json:"presets"`
	Rules   []KXRule   `json:"rules"`
	base    func() *Def
	generic bool
}

// kxBuild is the definition being configured plus values options share.
type kxBuild struct {
	d       *Def
	lift    float64 // ride height change (m)
	kSpring float64 // spring / bump-stop multiplier
	kDamp   float64
	kARB    [2]float64
	travel  float64
	tyreW   float64 // tyre width added by the chassis (m)
	wheel   [2]wheelOpt
	diff    pt.DiffSpec
	awd     bool
	liftA   float64 // downforce area added
	dragA   float64
	maxTorq float64
	generic bool // a generic customizer (custom.go), not a KX generation
	layout  bool // the drivetrain option set the layout itself (front-drive cars)
}

type wheelOpt struct {
	r, w, mu, loose, slip, mass float64
}

// KXGens returns the cars with their own catalogues: both KX generations
// and the Aoba sedan.
func KXGens() []*KXGen { return []*KXGen{kxClassic, kxModern, aobaGen} }

// KXGenOf returns the generation of a definition id (plain or variant).
func KXGenOf(id string) *KXGen {
	base := strings.SplitN(id, "@", 2)[0]
	for _, g := range KXGens() {
		if g.ID == base {
			return g
		}
	}
	return genericGen(base) // every other vehicle has a customizer too
}

// Stock returns the stock configuration (the first option of each slot).
func (g *KXGen) Stock() map[string]string {
	c := map[string]string{}
	for _, s := range g.Slots {
		c[s.Key] = s.Options[0].Key
	}
	return c
}

// Preset returns a preset by key.
func (g *KXGen) Preset(key string) (KXPreset, bool) {
	for _, p := range g.Presets {
		if p.Key == key {
			return p, true
		}
	}
	return KXPreset{}, false
}

// Check reports the first rule a configuration breaks ("" if valid).
func (g *KXGen) Check(cfg map[string]string) string {
	for _, s := range g.Slots {
		o := cfg[s.Key]
		found := false
		for _, x := range s.Options {
			found = found || x.Key == o
		}
		if !found {
			return fmt.Sprintf("%s: no option %q", s.Name, o)
		}
	}
	for _, r := range g.Rules {
		if cfg[r.Slot] != r.Option {
			continue
		}
		ok := false
		for _, a := range r.Allowed {
			ok = ok || cfg[r.Needs] == a
		}
		if !ok {
			return r.Why
		}
	}
	return ""
}

// VariantID encodes a configuration as a definition id.
func (g *KXGen) VariantID(cfg map[string]string) string {
	stock := g.Stock()
	var parts []string
	for _, s := range g.Slots {
		if v := cfg[s.Key]; v != "" && v != stock[s.Key] {
			parts = append(parts, s.Key+"="+v)
		}
	}
	if rm := sortedRemoved(strings.Split(cfg["rm"], ".")); len(rm) > 0 { // removed components (remove.go)
		parts = append(parts, "rm="+strings.Join(rm, "."))
	}
	if len(parts) == 0 {
		return g.ID
	}
	return g.ID + "@" + strings.Join(parts, ";")
}

// Parse decodes a variant id's configuration and its display label.
func (g *KXGen) Parse(id string) (map[string]string, string, error) {
	cfg := g.Stock()
	spec := ""
	if i := strings.Index(id, "@"); i >= 0 {
		spec = id[i+1:]
	}
	label := "Stock"
	switch {
	case spec == "":
	case !strings.Contains(spec, "="):
		p, ok := g.Preset(spec)
		if !ok {
			return nil, "", fmt.Errorf("%s has no configuration %q", g.Name, spec)
		}
		for k, v := range p.Config {
			cfg[k] = v
		}
		label = p.Name
	default:
		for _, kv := range strings.Split(spec, ";") {
			k, v, ok := strings.Cut(kv, "=")
			if !ok {
				return nil, "", fmt.Errorf("bad configuration %q", kv)
			}
			if _, known := cfg[k]; !known && k != "rm" {
				return nil, "", fmt.Errorf("%s has no slot %q", g.Name, k)
			}
			cfg[k] = v
		}
		label = "Custom"
		for _, p := range g.Presets { // a custom build identical to a preset is that preset
			same := true
			for k, v := range cfg {
				pv, ok := p.Config[k]
				if !ok {
					pv = g.Stock()[k]
				}
				same = same && pv == v
			}
			if same && p.Key != "custom" {
				label = p.Name
			}
		}
	}
	if why := g.Check(cfg); why != "" {
		return nil, "", fmt.Errorf("incompatible configuration: %s", why)
	}
	return cfg, label, nil
}

// Build configures a definition.
func (g *KXGen) Build(id string) (*Def, error) {
	cfg, label, err := g.Parse(id)
	if err != nil {
		return nil, err
	}
	b := &kxBuild{d: g.base(), kSpring: 1, kDamp: 1, kARB: [2]float64{1, 1}, generic: g.generic}
	b.diff = pt.DiffSpec{Type: pt.Open}
	for _, s := range g.Slots {
		for _, o := range s.Options {
			if o.Key == cfg[s.Key] && o.apply != nil {
				o.apply(b)
			}
		}
	}
	b.finish()
	d := b.d
	d.ID = id
	d.Removed = sortedRemoved(strings.Split(cfg["rm"], "."))
	removeSuspension(d)
	if label != "Stock" {
		d.Name += " " + label
	}
	return d, nil
}

var (
	kxMu    sync.Mutex
	kxCache = map[string]*Def{}
)

// kxLookup builds (and caches) a configured variant.
func kxLookup(id string) (*Def, error) {
	g := KXGenOf(id)
	if g == nil {
		return nil, fmt.Errorf("unknown vehicle %q", id)
	}
	kxMu.Lock()
	defer kxMu.Unlock()
	if d, ok := kxCache[id]; ok {
		return d, nil
	}
	d, err := g.Build(id)
	if err != nil {
		return nil, err
	}
	if len(kxCache) > 256 { // custom builds are cheap to rebuild
		kxCache = map[string]*Def{}
	}
	kxCache[id] = d
	return d, nil
}

// finish applies the shared values to the axles, tyres and body.
func (b *kxBuild) finish() {
	d := b.d
	sh := &d.Shape
	// Bigger wheels raise the body so they fit in the arches.
	baseR := 0.31
	grow := math.Max(0, math.Max(b.wheel[0].r, b.wheel[1].r)-baseR)
	if b.generic {
		grow = 0 // generic wheel options lift the body themselves
	}
	lift := b.lift + grow
	for _, z := range []*float64{&sh.FloorZ, &sh.NoseZ, &sh.HoodZ, &sh.BeltZ, &sh.RoofZ, &sh.DeckZ, &sh.TailZ} {
		*z += lift
	}
	for i, a := range []*AxleDef{&d.Front, &d.Rear} {
		w := b.wheel[i]
		if b.generic { // generic builds edit the vehicle's own tyres in place
			a.Width += b.tyreW
			a.SpringK *= b.kSpring
			a.BumpStopK *= b.kSpring
			a.BumpC *= b.kDamp
			a.ReboundC *= b.kDamp
			a.ARB *= b.kARB[i]
			if b.travel > 0 {
				a.Travel = b.travel
			}
			continue
		}
		a.Radius, a.Width = w.r, w.w+b.tyreW
		a.WheelMass = w.mass
		t := roadTire(w.mu, w.r)
		t.LooseBias = w.loose
		if w.slip > 0 {
			t.PeakSlipRatio = w.slip
		}
		t.VerticalK = 2.6e5
		a.Tire = t
		a.SpringK *= b.kSpring
		a.BumpStopK *= b.kSpring
		a.BumpC *= b.kDamp
		a.ReboundC *= b.kDamp
		a.ARB *= b.kARB[i]
		if b.travel > 0 {
			a.Travel = b.travel
		}
	}
	p := &d.Powertrain
	if b.generic || b.layout {
		// drivetrain options edit the vehicle's own layout (custom.go, the Aoba)
	} else if b.awd {
		p.Layout = pt.AWD
		p.FrontSplit = 0.4
		p.FrontDiff = pt.DiffSpec{Type: pt.Open}
		p.CenterDiff = pt.DiffSpec{Type: pt.LSD, Preload: 150, LockRatio: 0.4}
		p.RearDiff = pt.DiffSpec{Type: pt.LSD, Preload: 80, LockRatio: 0.35}
	} else {
		p.Layout = pt.RWD
		p.RearDiff = b.diff
	}
	for _, c := range p.Engine.Torque {
		b.maxTorq = math.Max(b.maxTorq, c.Torque)
	}
	p.ClutchTorque = math.Max(p.ClutchTorque, 1.7*b.maxTorq)
	d.LiftArea += b.liftA
	d.DragArea += b.dragA
}

func (b *kxBuild) extra(names ...string) { b.d.Look.Extras = append(b.d.Look.Extras, names...) }

func curve(pts ...float64) []pt.CurvePoint {
	var c []pt.CurvePoint
	for i := 0; i+1 < len(pts); i += 2 {
		c = append(c, pt.CurvePoint{RPM: pts[i], Torque: pts[i+1]})
	}
	return c
}

// engine returns an option that installs an engine.
func engine(key, name, desc string, idle, redline, inertia, mass float64, torque []pt.CurvePoint) KXOption {
	return KXOption{Key: key, Name: name, Desc: desc, apply: func(b *kxBuild) {
		e := &b.d.Powertrain.Engine
		*e = pt.EngineSpec{Name: name, IdleRPM: idle, RedlineRPM: redline, LimiterRPM: redline + 300,
			Inertia: inertia, FrictionBase: 15, FrictionPerK: 6, ThrottleSpeed: 12, Torque: torque}
		b.d.Mass += mass - b.d.EngineMass
		b.d.EngineMass = mass
	}}
}

func gearbox(key, name, desc string, final, shift float64, auto bool, gears ...float64) KXOption {
	return KXOption{Key: key, Name: name, Desc: desc, apply: func(b *kxBuild) {
		p := &b.d.Powertrain
		p.Gears = gears
		p.Reverse = gears[0] * 0.95
		p.FinalDrive, p.ShiftTime, p.Automatic = final, shift, auto
	}}
}

func wheels(key, name, desc string, front, rear wheelOpt, rim [3]float32, spokes int) KXOption {
	return KXOption{Key: key, Name: name, Desc: desc, apply: func(b *kxBuild) {
		b.wheel = [2]wheelOpt{front, rear}
		b.d.Look.RimColor, b.d.Look.Spokes = rim, spokes
		b.d.Mass += 2 * (front.mass + rear.mass - 2*18)
	}}
}

func suspension(key, name, desc string, k, damp, arbF, arbR, lift, travel float64, more func(*kxBuild)) KXOption {
	return KXOption{Key: key, Name: name, Desc: desc, apply: func(b *kxBuild) {
		b.kSpring, b.kDamp, b.kARB, b.lift, b.travel = k, damp, [2]float64{arbF, arbR}, lift, travel
		if more != nil {
			more(b)
		}
	}}
}

func opt(key, name, desc string, apply func(*kxBuild)) KXOption {
	return KXOption{Key: key, Name: name, Desc: desc, apply: apply}
}

// Options shared by both generations.
func kxCommonSlots() (chassis, bumper, spoiler, hood, susp, trans, drive, whl, interior, lights KXSlot) {
	chassis = KXSlot{Key: "chassis", Name: "Chassis", Options: []KXOption{
		opt("standard", "Standard monocoque", "Factory shell and seam welds.", nil),
		opt("widebody", "Widebody", "Bolt-on arches: +14 cm track, wider tyres, more drag.", func(b *kxBuild) {
			b.d.Shape.HalfWidth += 0.07
			b.d.Front.HalfTrack += 0.07
			b.d.Rear.HalfTrack += 0.07
			b.tyreW = 0.03
			b.d.Mass += 35
			b.dragA += 0.05
			b.extra("wide_arches")
		}),
		opt("lightweight", "Lightweight shell", "Thinner panels, acid-dipped: −110 kg but crumples sooner.", func(b *kxBuild) {
			b.d.Mass -= 110
			b.d.Strength *= 0.82
			b.d.Stiffness *= 0.95
		}),
		opt("reinforced", "Seam-welded & reinforced", "Stitch-welded shell, underbody plates: +70 kg, much stronger.", func(b *kxBuild) {
			b.d.Mass += 70
			b.d.Strength *= 1.3
			b.d.Stiffness *= 1.15
		}),
	}}
	bumper = KXSlot{Key: "bumper", Name: "Front bumper", Options: []KXOption{
		opt("oem", "Factory bumper", "", nil),
		opt("lip", "Aero lip", "Splitter lip: a little front downforce.", func(b *kxBuild) { b.liftA += 0.08; b.extra("front_lip") }),
		opt("rally", "Rally guard", "Steel guard and skid plate: +18 kg, protects the radiator.", func(b *kxBuild) {
			b.d.Mass += 18
			b.extra("rally_guard")
		}),
		opt("drag", "Short drag bumper", "Cut-down fibreglass nose: −9 kg, shorter overhang.", func(b *kxBuild) {
			b.d.Mass -= 9
			b.d.Shape.FrontOverhang -= 0.06
			b.dragA -= 0.03
			b.extra("drag_nose")
		}),
	}}
	spoiler = KXSlot{Key: "spoiler", Name: "Rear spoiler", Options: []KXOption{
		opt("none", "None", "", nil),
		opt("ducktail", "Ducktail", "Kicked-up tail: mild downforce.", func(b *kxBuild) { b.liftA += 0.1; b.dragA += 0.02; b.extra("ducktail") }),
		opt("wing", "Pedestal wing", "Street wing on two pedestals.", func(b *kxBuild) { b.liftA += 0.3; b.dragA += 0.05; b.extra("spoiler") }),
		opt("gt_wing", "GT wing", "Swan-neck GT wing: big downforce and drag.", func(b *kxBuild) {
			b.liftA += 0.7
			b.dragA += 0.12
			b.d.Mass += 8
			b.extra("gt_wing")
		}),
		opt("rally_flap", "Rally roof spoiler", "Hatch-top flap with mud guards.", func(b *kxBuild) { b.liftA += 0.12; b.dragA += 0.03; b.extra("rally_flaps") }),
	}}
	hood = KXSlot{Key: "hood", Name: "Hood", Options: []KXOption{
		opt("stock", "Steel hood", "", nil),
		opt("vented", "Vented hood", "Heat extractors: runs cooler.", func(b *kxBuild) { b.extra("hood_vents") }),
		opt("carbon", "Carbon hood", "Carbon-fibre hood: −11 kg.", func(b *kxBuild) { b.d.Mass -= 11; b.extra("carbon_hood") }),
		opt("scoop", "Cowl scoop", "Raised cowl-induction scoop for tall engines.", func(b *kxBuild) { b.dragA += 0.02; b.extra("hood_scoop") }),
	}}
	susp = KXSlot{Key: "suspension", Name: "Suspension", Options: []KXOption{
		suspension("stock", "Factory struts", "Comfortable and forgiving.", 1, 1, 1, 1, 0, 0, nil),
		suspension("street", "Street lowering", "Lowering springs, −3 cm.", 1.3, 1.15, 1.3, 1.2, -0.03, 0.14, nil),
		suspension("sport", "Sport coilovers", "Stiff coilovers, −4.5 cm, thick anti-roll bars.", 1.7, 1.4, 1.7, 1.5, -0.045, 0.12, func(b *kxBuild) {
			b.d.Front.StaticCamber, b.d.Rear.StaticCamber = deg(-2), deg(-1.5)
		}),
		suspension("drift", "Drift coilovers + angle kit", "Steering-angle kit (58°), stiff front, softer rear bar.", 1.6, 1.3, 1.9, 0.7, -0.03, 0.13, func(b *kxBuild) {
			b.d.MaxSteer, b.d.Ackermann, b.d.SteerSpeed = deg(58), 0.1, deg(220)
			b.d.Front.StaticCamber, b.d.Front.CamberGain = deg(-3.5), -0.4
		}),
		suspension("track", "Track coilovers", "Race springs and dampers, −6 cm, aggressive camber.", 2.4, 1.8, 2.2, 1.8, -0.06, 0.10, func(b *kxBuild) {
			b.d.Front.StaticCamber, b.d.Rear.StaticCamber = deg(-3), deg(-2)
		}),
		suspension("rally", "Gravel rally", "Long-travel dampers, +8 cm, soft bars.", 1.1, 1.35, 0.8, 0.6, 0.08, 0.24, nil),
		suspension("drag", "Drag", "Soft rear for weight transfer, stiff front.", 1.0, 1.0, 1.3, 0.3, 0, 0.16, func(b *kxBuild) {
			b.d.Rear.SpringK *= 0.75
			b.d.Rear.ReboundC *= 0.7
			b.d.MaxSteer = deg(26)
		}),
		suspension("offroad", "Off-road lift", "Lift kit, +15 cm, long travel.", 0.9, 1.3, 0.5, 0.4, 0.15, 0.30, nil),
	}}
	trans = KXSlot{Key: "transmission", Name: "Transmission", Options: []KXOption{
		gearbox("manual5", "5-speed manual", "Factory gearbox.", 4.1, 0.35, true, 3.3, 1.95, 1.35, 1.0, 0.8),
		gearbox("auto4", "4-speed automatic", "Slurry and slow, tall gears.", 3.9, 0.55, true, 2.8, 1.6, 1.0, 0.75),
		gearbox("manual6", "6-speed manual", "Closer ratios, quicker shifts.", 3.9, 0.28, true, 3.6, 2.2, 1.55, 1.2, 1.0, 0.82),
		gearbox("sequential6", "6-speed sequential", "Dog-box: 70 ms shifts, close ratios.", 4.3, 0.07, true, 3.0, 2.15, 1.7, 1.38, 1.15, 0.98),
		gearbox("drag3", "3-speed drag box", "Air-shifted, three long gears.", 3.2, 0.1, true, 2.4, 1.45, 1.0),
	}}
	drive = KXSlot{Key: "drivetrain", Name: "Drivetrain", Options: []KXOption{
		opt("rwd_open", "RWD, open diff", "", nil),
		opt("rwd_lsd", "RWD, limited-slip", "Clutch-type LSD.", func(b *kxBuild) { b.diff = pt.DiffSpec{Type: pt.LSD, Preload: 100, LockRatio: 0.45} }),
		opt("rwd_locked", "RWD, welded diff", "Locked rear axle: drifts, scrubs in car parks.", func(b *kxBuild) { b.diff = pt.DiffSpec{Type: pt.Locked} }),
		opt("awd", "AWD conversion", "Centre and rear LSDs, 40/60 split: +65 kg.", func(b *kxBuild) { b.awd = true; b.d.Mass += 65 }),
	}}
	silver, black, gold, white := V3c(0.75, 0.75, 0.74), V3c(0.06, 0.06, 0.065), V3c(0.75, 0.6, 0.2), V3c(0.9, 0.9, 0.88)
	whl = KXSlot{Key: "wheels", Name: "Wheels & tyres", Options: []KXOption{
		wheels("stock16", "16\" alloys, touring tyres", "", wheelOpt{0.31, 0.215, 0.98, 0, 0, 18}, wheelOpt{0.31, 0.215, 0.98, 0, 0, 18}, silver, 5),
		wheels("steel15", "15\" steelies", "Cheap steel wheels on economy tyres.", wheelOpt{0.30, 0.195, 0.9, 0, 0, 20}, wheelOpt{0.30, 0.195, 0.9, 0, 0, 20}, V3c(0.3, 0.3, 0.32), 0),
		wheels("sport17", "17\" sport, performance tyres", "", wheelOpt{0.315, 0.235, 1.04, 0, 0, 17}, wheelOpt{0.315, 0.245, 1.04, 0, 0, 17}, black, 10),
		wheels("track18", "18\" forged, semi-slicks", "Light forged wheels on R-compound tyres.", wheelOpt{0.32, 0.255, 1.17, 0, 0.09, 15}, wheelOpt{0.32, 0.275, 1.17, 0, 0.09, 15}, gold, 6),
		wheels("drift_stretch", "18\" stretched, hard tyres", "Low-grip tyres for easy slides.", wheelOpt{0.315, 0.225, 1.02, 0, 0, 17}, wheelOpt{0.315, 0.225, 0.88, 0, 0, 17}, white, 6),
		wheels("rally15", "15\" gravel tyres", "Tall sidewalls, knobbly gravel tread.", wheelOpt{0.31, 0.205, 0.95, 0.7, 0.13, 19}, wheelOpt{0.31, 0.205, 0.95, 0.7, 0.13, 19}, white, 5),
		wheels("offroad_at", "16\" all-terrain", "Big all-terrain tyres (needs lift).", wheelOpt{0.36, 0.245, 0.9, 1, 0.13, 26}, wheelOpt{0.36, 0.245, 0.9, 1, 0.13, 26}, black, 6),
		wheels("drag_slicks", "Drag skinnies & slicks", "Skinny fronts, huge rear slicks.", wheelOpt{0.30, 0.14, 0.9, 0, 0, 10}, wheelOpt{0.34, 0.33, 1.4, 0, 0.15, 26}, silver, 0),
	}}
	interior = KXSlot{Key: "interior", Name: "Interior", Options: []KXOption{
		opt("stock", "Factory interior", "", nil),
		opt("bucket", "Bucket seats", "Fixed-back buckets and harnesses: −14 kg.", func(b *kxBuild) { b.d.Mass -= 14; b.extra("bucket_seats") }),
		opt("stripped_cage", "Stripped, half cage", "Interior stripped, bolt-in cage: −65 kg, stiffer shell.", func(b *kxBuild) {
			b.d.Mass -= 65
			b.d.Stiffness *= 1.12
			b.extra("roll_cage", "bucket_seats")
		}),
		opt("rally_cage", "Rally interior, full cage", "Welded cage, co-driver seat, trip meter: −35 kg, much stronger.", func(b *kxBuild) {
			b.d.Mass -= 35
			b.d.Stiffness *= 1.15
			b.d.Strength *= 1.12
			b.extra("roll_cage", "bucket_seats", "rally_gear")
		}),
	}}
	lights = KXSlot{Key: "lights", Name: "Extra lights", Options: []KXOption{
		opt("none", "None", "", nil),
		opt("fog", "Fog lamps", "A pair of amber fog lamps in the bumper.", func(b *kxBuild) { b.extra("fog_lights") }),
		opt("roof_pods", "Rally light pods", "Four spot lamps on a roof bar.", func(b *kxBuild) { b.d.Mass += 9; b.dragA += 0.03; b.extra("roof_pods") }),
		opt("light_bar", "LED light bar", "Off-road LED bar on the roof.", func(b *kxBuild) { b.d.Mass += 6; b.dragA += 0.03; b.extra("led_bar") }),
	}}
	return
}

var kxRulesCommon = []KXRule{
	{Slot: "wheels", Option: "offroad_at", Needs: "suspension", Allowed: []string{"offroad", "rally"}, Why: "all-terrain tyres need the off-road or rally suspension to clear the arches"},
	{Slot: "wheels", Option: "track18", Needs: "suspension", Allowed: []string{"stock", "street", "sport", "drift", "track"}, Why: "semi-slicks don't fit long-travel suspension"},
	{Slot: "wheels", Option: "drag_slicks", Needs: "drivetrain", Allowed: []string{"rwd_open", "rwd_lsd", "rwd_locked"}, Why: "drag slicks are rear-drive only"},
	{Slot: "transmission", Option: "drag3", Needs: "suspension", Allowed: []string{"drag", "street", "stock"}, Why: "the drag box needs drag, street or stock suspension"},
	{Slot: "suspension", Option: "offroad", Needs: "bumper", Allowed: []string{"oem", "rally"}, Why: "the off-road lift needs the factory or rally bumper (approach angle)"},
	{Slot: "spoiler", Option: "gt_wing", Needs: "suspension", Allowed: []string{"sport", "track", "drift", "street"}, Why: "the GT wing needs a lowered, stiff car"},
	{Slot: "lights", Option: "light_bar", Needs: "suspension", Allowed: []string{"offroad", "rally"}, Why: "the LED bar is for off-road builds"},
}

func kxPreset(key, name, desc string, kv ...string) KXPreset {
	c := map[string]string{}
	for i := 0; i+1 < len(kv); i += 2 {
		c[kv[i]] = kv[i+1]
	}
	return KXPreset{Key: key, Name: name, Desc: desc, Config: c}
}

var kxClassic, kxModern *KXGen

func init() {
	chassis, bumper, spoiler, hood, susp, trans, drive, whl, interior, lights := kxCommonSlots()

	// --- Kestrel KX Classic (1989–1996): wedge coupe, pop-up headlights.
	classicEngines := KXSlot{Key: "engine", Name: "Engine", Options: []KXOption{
		engine("i6_20t", "2.0 L turbo straight-six", "Factory KX-20T: smooth, 185 kW.", 850, 7000, 0.15, 175,
			curve(1000, 170, 2500, 250, 3500, 300, 5000, 300, 6500, 270, 7300, 230)),
		engine("i4_18", "1.8 L straight-four", "Base model: light and rev-happy, 100 kW.", 850, 7200, 0.12, 140,
			curve(1000, 120, 3000, 150, 4500, 165, 6000, 160, 7000, 145, 7500, 130)),
		engine("i6_25t", "2.5 L twin-turbo straight-six", "Sequential twin turbos, 255 kW.", 850, 7300, 0.15, 185,
			curve(1000, 190, 2500, 330, 3500, 400, 5000, 410, 6500, 370, 7600, 320)),
		engine("i6_30bt", "3.0 L big-turbo straight-six", "Single huge turbo: lag, then 470 kW.", 950, 7500, 0.18, 205,
			curve(1000, 200, 2500, 280, 3500, 450, 5000, 700, 6500, 690, 7800, 600)),
		engine("v8_57", "5.7 L V8 swap", "American V8 transplant: torque everywhere, 260 kW.", 700, 6200, 0.3, 230,
			curve(1000, 420, 2000, 500, 3000, 540, 4000, 530, 5000, 480, 6500, 380)),
	}}
	classicRear := KXSlot{Key: "rear", Name: "Rear body", Options: []KXOption{
		opt("hatch", "Glass-hatch fastback", "Factory liftback with a long glass hatch.", nil),
		opt("notch", "Notchback coupe", "Short trunk lid, stiffer rear, −8 kg.", func(b *kxBuild) {
			b.d.Shape.RoofRear, b.d.Shape.CabinRear = -0.78, -1.05
			b.d.Shape.DeckZ, b.d.Shape.TailZ = 0.90, 0.88
			b.d.Mass -= 8
		}),
	}}
	classicLamps := KXSlot{Key: "headlights", Name: "Headlights", Options: []KXOption{
		opt("popup", "Pop-up headlights", "Single-lamp pods that rise when the lights are on.", nil),
		opt("popup_quad", "Pop-up twin-lamp pods", "Pods with two lamps each: brighter, +2 kg.", func(b *kxBuild) {
			b.d.Look.Headlight = "popup_quad"
			b.d.Mass += 2
		}),
		opt("fixed_glass", "Fixed covered lamps", "Conversion to fixed lamps under glass covers (no pop-ups).", func(b *kxBuild) {
			b.d.Look.Headlight = "kx_covered"
		}),
	}}
	kxClassic = &KXGen{ID: "kx_classic", Name: "Kestrel KX Classic", Era: "1989–1996",
		Slots: []KXSlot{classicEngines, chassis, classicRear, bumper, classicLamps, spoiler, hood, susp, trans, drive, whl, interior, lights},
		Rules: append([]KXRule{
			{Slot: "engine", Option: "v8_57", Needs: "transmission", Allowed: []string{"manual6", "auto4", "sequential6", "drag3"}, Why: "the 5-speed can't take the V8's torque"},
			{Slot: "engine", Option: "i6_30bt", Needs: "transmission", Allowed: []string{"manual6", "sequential6", "drag3"}, Why: "the big-turbo six needs a stronger gearbox"},
			{Slot: "engine", Option: "v8_57", Needs: "hood", Allowed: []string{"scoop", "vented"}, Why: "the V8 doesn't fit under the flat hood: fit the scoop or vented hood"},
		}, kxRulesCommon...),
		base: classicBase}
	kxClassic.Presets = []KXPreset{
		kxPreset("stock", "Stock", "As it left the factory in 1991."),
		kxPreset("street", "Street", "Tasteful street car: lowered, wider tyres, fog lamps.",
			"bumper", "lip", "spoiler", "ducktail", "suspension", "street", "wheels", "sport17", "drivetrain", "rwd_lsd", "lights", "fog"),
		kxPreset("sport", "Sport", "Twin-turbo, coilovers, six-speed, wing.",
			"engine", "i6_25t", "bumper", "lip", "spoiler", "wing", "hood", "vented", "suspension", "sport", "transmission", "manual6",
			"drivetrain", "rwd_lsd", "wheels", "sport17", "interior", "bucket"),
		kxPreset("drift", "Drift", "Widebody, angle kit, welded diff, hard tyres.",
			"engine", "i6_25t", "chassis", "widebody", "bumper", "lip", "spoiler", "ducktail", "hood", "vented", "suspension", "drift",
			"transmission", "manual6", "drivetrain", "rwd_locked", "wheels", "drift_stretch", "interior", "stripped_cage"),
		kxPreset("track", "Track", "Lightweight notchback on semi-slicks and a GT wing.",
			"engine", "i6_25t", "chassis", "lightweight", "rear", "notch", "bumper", "lip", "headlights", "fixed_glass", "spoiler", "gt_wing",
			"hood", "carbon", "suspension", "track", "transmission", "sequential6", "drivetrain", "rwd_lsd", "wheels", "track18", "interior", "stripped_cage"),
		kxPreset("rally", "Rally", "AWD gravel car with a full cage and light pods.",
			"chassis", "reinforced", "bumper", "rally", "headlights", "popup_quad", "spoiler", "rally_flap", "hood", "vented", "suspension", "rally",
			"drivetrain", "awd", "wheels", "rally15", "interior", "rally_cage", "lights", "roof_pods"),
		kxPreset("drag", "Drag", "Big-turbo six, slicks, three-speed box.",
			"engine", "i6_30bt", "chassis", "lightweight", "rear", "notch", "bumper", "drag", "hood", "scoop", "suspension", "drag",
			"transmission", "drag3", "drivetrain", "rwd_lsd", "wheels", "drag_slicks", "interior", "stripped_cage"),
		kxPreset("offroad", "Off-road", "Lifted AWD on all-terrains, light bar.",
			"chassis", "reinforced", "bumper", "rally", "suspension", "offroad", "drivetrain", "awd", "wheels", "offroad_at",
			"interior", "rally_cage", "lights", "light_bar"),
		kxPreset("custom", "Custom", "Your own build: pick every part."),
	}

	// --- Kestrel KX Modern (2002–2009): taut coupe, fixed lamps.
	chassis2, bumper2, spoiler2, hood2, susp2, trans2, drive2, whl2, interior2, lights2 := kxCommonSlots()
	modernEngines := KXSlot{Key: "engine", Name: "Engine", Options: []KXOption{
		engine("v6_35tt", "3.5 L twin-turbo V6", "Factory KX-35: 315 kW.", 750, 7000, 0.17, 185,
			curve(1000, 280, 2000, 450, 3500, 510, 5000, 500, 6200, 450, 7300, 380)),
		engine("i4_20t", "2.0 L turbo straight-four", "Light nose, 220 kW.", 800, 7000, 0.13, 150,
			curve(1000, 220, 2000, 360, 3500, 380, 5000, 360, 6000, 330, 7300, 260)),
		engine("v6_38r", "3.8 L twin-turbo V6 R", "Track-spec V6: 385 kW.", 900, 7500, 0.16, 190,
			curve(1000, 300, 2500, 520, 4000, 600, 5500, 600, 6800, 540, 7800, 450)),
		engine("v8_50", "5.0 L V8", "Naturally aspirated V8: 335 kW and a howl.", 700, 7200, 0.25, 220,
			curve(1000, 380, 2500, 480, 4000, 540, 5500, 520, 6800, 470, 7500, 420)),
		engine("v6_38d", "3.8 L big-turbo V6 drag", "Drag motor: 600 kW above 4000 rpm.", 950, 7500, 0.18, 200,
			curve(1000, 300, 2500, 450, 3500, 750, 5000, 950, 6500, 880, 7800, 760)),
	}}
	modernRear := KXSlot{Key: "rear", Name: "Rear body", Options: []KXOption{
		opt("coupe", "Coupe", "Factory coupe with a short deck.", nil),
		opt("fastback", "Fastback", "Longer, lower roofline: less drag.", func(b *kxBuild) {
			b.d.Shape.RoofRear, b.d.Shape.CabinRear, b.d.Shape.DeckZ = -1.22, -1.72, 0.94
			b.dragA -= 0.03
		}),
		opt("shooting_brake", "Shooting brake", "Long roof to the tail with a hatch: +25 kg.", func(b *kxBuild) {
			xr := -b.d.Shape.Wheelbase/2 - b.d.Shape.RearOverhang
			b.d.Shape.RoofRear, b.d.Shape.CabinRear = xr, xr
			b.d.Mass += 25
		}),
	}}
	modernLamps := KXSlot{Key: "headlights", Name: "Headlights", Options: []KXOption{
		opt("projector", "Projector headlights", "Factory HID projectors.", nil),
		opt("led", "LED blade headlights", "Facelift LED units with light-guide brows.", func(b *kxBuild) { b.d.Look.Headlight = "kx_led" }),
	}}
	kxModern = &KXGen{ID: "kx_modern", Name: "Kestrel KX Modern", Era: "2002–2009",
		Slots: []KXSlot{modernEngines, chassis2, modernRear, bumper2, modernLamps, spoiler2, hood2, susp2, trans2, drive2, whl2, interior2, lights2},
		Rules: append([]KXRule{
			{Slot: "engine", Option: "v8_50", Needs: "transmission", Allowed: []string{"manual6", "auto4", "sequential6", "drag3"}, Why: "the 5-speed can't take the V8"},
			{Slot: "engine", Option: "v6_38d", Needs: "transmission", Allowed: []string{"sequential6", "drag3"}, Why: "the drag V6 needs the sequential or drag box"},
			{Slot: "spoiler", Option: "rally_flap", Needs: "rear", Allowed: []string{"shooting_brake"}, Why: "the roof flap needs the shooting-brake hatch"},
		}, kxRulesCommon...),
		base: modernBase}
	kxModern.Presets = []KXPreset{
		kxPreset("stock", "Stock", "Showroom KX-35, 2005."),
		kxPreset("street", "Street", "Lowered on 17s, lip, ducktail.",
			"bumper", "lip", "spoiler", "ducktail", "suspension", "street", "wheels", "sport17", "drivetrain", "rwd_lsd", "headlights", "led"),
		kxPreset("sport", "Sport", "V6 R, coilovers, six-speed, wing.",
			"engine", "v6_38r", "bumper", "lip", "spoiler", "wing", "hood", "vented", "suspension", "sport", "transmission", "manual6",
			"drivetrain", "rwd_lsd", "wheels", "sport17", "interior", "bucket", "headlights", "led"),
		kxPreset("drift", "Drift", "V8, widebody, angle kit, welded diff.",
			"engine", "v8_50", "chassis", "widebody", "bumper", "lip", "spoiler", "ducktail", "hood", "vented", "suspension", "drift",
			"transmission", "manual6", "drivetrain", "rwd_locked", "wheels", "drift_stretch", "interior", "stripped_cage"),
		kxPreset("track", "Track", "Lightweight fastback with GT wing and semi-slicks.",
			"engine", "v6_38r", "chassis", "lightweight", "rear", "fastback", "bumper", "lip", "spoiler", "gt_wing", "hood", "carbon",
			"suspension", "track", "transmission", "sequential6", "drivetrain", "rwd_lsd", "wheels", "track18", "interior", "stripped_cage", "headlights", "led"),
		kxPreset("rally", "Rally", "Turbo-four AWD shooting brake on gravel tyres.",
			"engine", "i4_20t", "chassis", "reinforced", "rear", "shooting_brake", "bumper", "rally", "spoiler", "rally_flap", "hood", "vented",
			"suspension", "rally", "drivetrain", "awd", "wheels", "rally15", "interior", "rally_cage", "lights", "roof_pods"),
		kxPreset("drag", "Drag", "600 kW V6 on slicks.",
			"engine", "v6_38d", "chassis", "lightweight", "bumper", "drag", "hood", "carbon", "suspension", "drag", "transmission", "drag3",
			"drivetrain", "rwd_lsd", "wheels", "drag_slicks", "interior", "stripped_cage"),
		kxPreset("offroad", "Off-road", "Lifted AWD shooting brake with a light bar.",
			"chassis", "reinforced", "rear", "shooting_brake", "bumper", "rally", "suspension", "offroad", "transmission", "manual6",
			"drivetrain", "awd", "wheels", "offroad_at", "interior", "rally_cage", "lights", "light_bar"),
		kxPreset("custom", "Custom", "Your own build: pick every part."),
	}

	registerCatalogues()
}

// registerCatalogues checks every preset and registers the stock cars.
func registerCatalogues() {
	if aobaGen == nil {
		aobaGen = newAobaGen()
	}
	for _, g := range KXGens() {
		for _, p := range g.Presets {
			c := g.Stock()
			for k, v := range p.Config {
				c[k] = v
			}
			if why := g.Check(c); why != "" {
				panic(fmt.Sprintf("%s preset %s: %s", g.ID, p.Key, why))
			}
		}
		d, err := g.Build(g.ID)
		if err != nil {
			panic(err)
		}
		register(d)
	}
}

// classicBase is the stock 1991 KX Classic before options.
func classicBase() *Def {
	return &Def{
		Name: "Kestrel KX Classic", Order: 2,
		Description: "1989–1996 Japanese sports coupe: pop-up headlights, turbo straight-six, RWD. Nine configurations and a builder.",
		Mass:        1310, EngineMass: 175, EngineX: 0.85,
		Shape: BodyShape{Wheelbase: 2.45, FrontOverhang: 0.98, RearOverhang: 0.95, HalfWidth: 0.86,
			FloorZ: 0.16, NoseZ: 0.52, HoodZ: 0.74, BeltZ: 0.82, RoofZ: 1.24, DeckZ: 0.86, TailZ: 0.84,
			CabinFront: 0.30, RoofFront: -0.28, RoofRear: -0.95, CabinRear: -1.45, RoofInset: 0.14, Spacing: 0.42},
		Stiffness: 1, Strength: 0.9,
		Front: AxleDef{HalfTrack: 0.74, Radius: 0.31, Width: 0.215, WheelMass: 18, Type: Independent,
			Travel: 0.16, StaticFrac: 0.42, SpringK: 42e3, BumpC: 3200, ReboundC: 4600, BumpStopK: 4e5,
			ARB: 14e3, CamberGain: -0.9, StaticCamber: deg(-1), StaticToe: deg(0.05), Steered: true},
		Rear: AxleDef{HalfTrack: 0.74, Radius: 0.31, Width: 0.215, WheelMass: 18, Type: Independent,
			Travel: 0.16, StaticFrac: 0.42, SpringK: 45e3, BumpC: 3300, ReboundC: 4800, BumpStopK: 4e5,
			ARB: 8e3, CamberGain: -0.8, StaticCamber: deg(-0.8), StaticToe: deg(0.15)},
		Powertrain: pt.Spec{Automatic: true, BrakeFront: 2200, BrakeRear: 1300, Handbrake: 2000},
		MaxSteer:   deg(35), SteerSpeed: deg(130), Ackermann: 0.7, DragArea: 0.33 * 1.85, LiftArea: -0.05,
		Color: [3]float32{0.82, 0.82, 0.8},
		Look: Look{Grille: "kx_classic", Headlight: "popup", Taillight: "kx_louvre", Mirror: "square", Interior: "kx80",
			HeadlightY: 0.62, HeadlightDZ: 0, TaillightY: 0.55,
			Chrome: V3c(0.6, 0.6, 0.6), Trim: V3c(0.05, 0.05, 0.05), Cabin: V3c(0.13, 0.13, 0.15),
			Seat: V3c(0.2, 0.2, 0.24), Accent: V3c(0.85, 0.1, 0.08), Paint: [3]float32{0.82, 0.82, 0.8}},
	}
}

// modernBase is the stock 2005 KX Modern before options.
func modernBase() *Def {
	return &Def{
		Name: "Kestrel KX Modern", Order: 2,
		Description: "2002–2009 Japanese sports coupe: twin-turbo V6, fixed headlights, RWD. Nine configurations and a builder.",
		Mass:        1460, EngineMass: 185, EngineX: 0.8,
		Shape: BodyShape{Wheelbase: 2.6, FrontOverhang: 1.0, RearOverhang: 0.92, HalfWidth: 0.92,
			FloorZ: 0.14, NoseZ: 0.56, HoodZ: 0.82, BeltZ: 0.88, RoofZ: 1.30, DeckZ: 0.95, TailZ: 0.90,
			CabinFront: 0.38, RoofFront: -0.30, RoofRear: -1.0, CabinRear: -1.55, RoofInset: 0.17, Spacing: 0.42},
		Stiffness: 1.1, Strength: 1,
		Front: AxleDef{HalfTrack: 0.79, Radius: 0.31, Width: 0.235, WheelMass: 18, Type: Independent,
			Travel: 0.14, StaticFrac: 0.42, SpringK: 52e3, BumpC: 3800, ReboundC: 5400, BumpStopK: 5e5,
			ARB: 20e3, CamberGain: -1.1, StaticCamber: deg(-1.2), StaticToe: deg(0.05), Steered: true},
		Rear: AxleDef{HalfTrack: 0.79, Radius: 0.31, Width: 0.235, WheelMass: 18, Type: Independent,
			Travel: 0.14, StaticFrac: 0.42, SpringK: 56e3, BumpC: 4000, ReboundC: 5800, BumpStopK: 5e5,
			ARB: 12e3, CamberGain: -1.0, StaticCamber: deg(-1), StaticToe: deg(0.15)},
		Powertrain: pt.Spec{Automatic: true, BrakeFront: 2800, BrakeRear: 1700, Handbrake: 2200},
		MaxSteer:   deg(34), SteerSpeed: deg(140), Ackermann: 0.6, DragArea: 0.31 * 1.95, LiftArea: 0.05,
		Color: [3]float32{0.08, 0.16, 0.45},
		Look: Look{Grille: "kx_modern", Headlight: "projector", Taillight: "kx_blade", Mirror: "aero", Interior: "kx00",
			HeadlightY: 0.7, HeadlightDZ: 0.05, TaillightY: 0.62,
			Chrome: V3c(0.55, 0.55, 0.57), Trim: V3c(0.03, 0.03, 0.035), Cabin: V3c(0.05, 0.05, 0.055),
			Seat: V3c(0.08, 0.08, 0.09), Accent: V3c(0.9, 0.55, 0.05), Paint: [3]float32{0.08, 0.16, 0.45}},
	}
}

// KXSpecs summarises a configured definition for menus.
func KXSpecs(d *Def) map[string]any {
	p, rpm := d.Powertrain.Engine.PeakPower()
	maxT := 0.0
	for _, c := range d.Powertrain.Engine.Torque {
		maxT = math.Max(maxT, c.Torque)
	}
	mass, removed := d.Mass, len(d.Removed)
	if removed > 0 { // the real mass of what is left
		v := New(d, Vec3{}, 0)
		mass = v.Body.TotalMass()
		for _, w := range v.Wheels {
			if !w.Detached {
				mass += w.Def.WheelMass
			}
		}
		if v.noEngine {
			p, maxT = 0, 0
		}
	}
	d = &Def{Mass: mass, Powertrain: d.Powertrain, Front: d.Front, Rear: d.Rear, Shape: d.Shape, MaxSteer: d.MaxSteer, LiftArea: d.LiftArea}
	return map[string]any{
		"engine": d.Powertrain.Engine.Name, "power_kw": math.Round(p / 1000), "power_rpm": rpm, "torque_nm": maxT,
		"removed": removed, "mass_kg": math.Round(d.Mass), "drivetrain": d.Powertrain.Layout.String(), "gears": len(d.Powertrain.Gears),
		"shift_s": d.Powertrain.ShiftTime, "tyres": fmt.Sprintf("%.0f/%.0f mm", d.Front.Width*1000, d.Rear.Width*1000),
		"ride_mm": math.Round(d.Shape.FloorZ * 1000), "travel_mm": math.Round(d.Front.Travel * 1000),
		"spring_kNm": math.Round(d.Front.SpringK / 1000), "lock_deg": math.Round(d.MaxSteer * 180 / math.Pi),
		"downforce": d.LiftArea, "power_to_weight": math.Round(p / 1000 / d.Mass * 1000),
	}
}
