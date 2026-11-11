package vehicle

import (
	"strings"
	"sync"

	. "openroad/sim/mathx"
	pt "openroad/sim/powertrain"
)

// Universal customization: every drivable vehicle (the Kestrel KX has its
// own, larger catalogue in kx.go) gets a customizer built from its own
// definition. Options edit the definition relative to the stock vehicle:
// engine tunes and swaps, gearing and shift speed, shell weight and
// strength, springs and dampers and ride height, differentials and AWD,
// tyre size and grip, and bolted body parts, lamps, mirrors, exhausts,
// seats, dashboards, cages, roof and cargo equipment. Only options that suit
// the vehicle are offered (a truck gets no spoiler, a cab-over no hood, only
// a pickup gets cargo options). The configured definition goes through the
// same generator, physics and damage as everything else.
//
// Variant ids work as for the KX: "sedan@engine=swap_pickup;wheels=sport".

var (
	genMu   sync.Mutex
	genByID = map[string]*KXGen{}
)

// genericGen returns the customizer of a vehicle (nil for unknown ids and
// trailers).
func genericGen(base string) *KXGen {
	genMu.Lock()
	defer genMu.Unlock()
	if g, ok := genByID[base]; ok {
		return g
	}
	d, ok := defs[base]
	if !ok || d.Category == CategoryTrailer {
		return nil
	}
	g := &KXGen{ID: d.ID, Name: d.Name, Era: d.Description, generic: true, base: func() *Def { return copyDef(d) }}
	g.Slots, g.Rules = customSlots(d)
	g.Presets = []KXPreset{kxPreset("stock", "Stock", "As it comes from the factory."), kxPreset("custom", "Custom", "Your own build: pick every part.")}
	genByID[base] = g
	return g
}

// copyDef copies a definition deeply enough to edit it.
func copyDef(d *Def) *Def {
	c := *d
	c.Look.Extras = append([]string(nil), d.Look.Extras...)
	c.Powertrain.Engine.Torque = append([]pt.CurvePoint(nil), d.Powertrain.Engine.Torque...)
	c.Powertrain.Gears = append([]float64(nil), d.Powertrain.Gears...)
	c.Upgrade = nil
	return &c
}

func (b *kxBuild) scaleTorque(f func(rpm float64) float64) {
	for i := range b.d.Powertrain.Engine.Torque {
		c := &b.d.Powertrain.Engine.Torque[i]
		c.Torque *= f(c.RPM)
	}
}

func (b *kxBuild) dropExtra(name string) {
	var out []string
	for _, e := range b.d.Look.Extras {
		if e != name {
			out = append(out, e)
		}
	}
	b.d.Look.Extras = out
}

func (b *kxBuild) tyres(f func(a *AxleDef)) {
	f(&b.d.Front)
	f(&b.d.Rear)
}

// customSlots builds the slots and rules suited to a vehicle.
func customSlots(d *Def) ([]KXSlot, []KXRule) {
	truck := d.Category == CategoryTruck || d.ID == "bus"
	car := !truck
	sh := d.Shape
	xr := -sh.Wheelbase/2 - sh.RearOverhang
	cabover := d.EngineX < sh.CabinFront
	trunk := car && !sh.OpenBed && sh.CabinRear > xr+0.3
	small := d.Mass < 800
	var slots []KXSlot
	add := func(key, name string, opts ...KXOption) {
		if len(opts) > 1 {
			slots = append(slots, KXSlot{Key: key, Name: name, Options: opts})
		}
	}
	stock := func(name string) KXOption { return opt("stock", name, "", nil) }
	has := func(e string) bool { return hasExtra(d.Look, e) }

	// --- Engine: tunes, and swaps from the rest of the range (cars).
	engines := []KXOption{stock("Factory " + d.Powertrain.Engine.Name),
		opt("stage1", "Stage 1 tune", "Remapped, freer intake and exhaust: +12% torque.", func(b *kxBuild) {
			b.scaleTorque(func(float64) float64 { return 1.12 })
		}),
		opt("stage2", "Stage 2 forced induction", "Bigger turbo / supercharger: +30% at the top, a little lag low down, +15 kg.", func(b *kxBuild) {
			b.scaleTorque(func(rpm float64) float64 {
				if rpm < 2000 {
					return 0.95
				}
				return 1.3
			})
			b.d.Mass += 15
		}),
		opt("stage3", "Stage 3 race build", "Forged internals, huge turbo: ×2 torque above 2500 rpm, laggy below, +30 kg.", func(b *kxBuild) {
			b.scaleTorque(func(rpm float64) float64 { return 0.9 + 1.1*Smoothstep(1800, 3200, rpm) })
			b.d.Mass += 30
		}),
		opt("unlimited", "Unlimited (×4 torque)", "No limits: four times the torque everywhere. Expect wheelspin.", func(b *kxBuild) {
			b.scaleTorque(func(float64) float64 { return 4 })
			b.d.Mass += 45
		})}
	if car && !small {
		for _, src := range []string{"sedan", "suv", "pickup", "sports", "hatchback"} {
			s, ok := defs[src]
			if !ok || s.Powertrain.Engine.Name == d.Powertrain.Engine.Name || s.ID == d.ID {
				continue
			}
			engines = append(engines, opt("swap_"+src, "Swap: "+s.Powertrain.Engine.Name, "The "+s.Name+"'s engine, with its weight.", func(b *kxBuild) {
				// The swap shop also fits a final drive matched to the new
				// engine: the car reaches the same speed at the new engine's
				// peak-power rpm as at the old one's. Without it a slower-
				// revving or less torquey engine sat on gearing chosen for the
				// factory one, and the car felt far worse than it should.
				_, oldPeak := b.d.Powertrain.Engine.PeakPower()
				b.d.Powertrain.Engine = s.Powertrain.Engine
				b.d.Powertrain.Engine.Torque = append([]pt.CurvePoint(nil), s.Powertrain.Engine.Torque...)
				if _, newPeak := b.d.Powertrain.Engine.PeakPower(); oldPeak > 0 && newPeak > 0 {
					b.d.Powertrain.FinalDrive *= Clamp(newPeak/oldPeak, 0.7, 1.5)
				}
				if t := maxTorque(b.d.Powertrain.Engine) * 1.3; b.d.Powertrain.ClutchTorque < t {
					b.d.Powertrain.ClutchTorque = t // a clutch that holds the new engine
				}
				b.d.Mass += s.EngineMass - b.d.EngineMass
				b.d.EngineMass = s.EngineMass
			}))
		}
	}
	add("engine", "Engine", engines...)

	add("transmission", "Transmission",
		stock("Factory gearbox"),
		opt("close", "Close-ratio gears", "Shorter final drive, quicker shifts: more acceleration, less top speed.", func(b *kxBuild) {
			b.d.Powertrain.FinalDrive *= 1.12
			b.d.Powertrain.ShiftTime *= 0.8
		}),
		opt("long", "Long gears", "Taller final drive: calmer cruising, slower off the line.", func(b *kxBuild) { b.d.Powertrain.FinalDrive *= 0.86 }),
		opt("sequential", "Sequential gearbox", "Dog-box with 80 ms shifts.", func(b *kxBuild) { b.d.Powertrain.ShiftTime = 0.08 }),
		opt("manual", "Manual (shift yourself)", "Starts in manual mode: E/Q to shift.", func(b *kxBuild) { b.d.Powertrain.Automatic = false }),
	)

	chassis := []KXOption{stock("Factory chassis"),
		opt("reinforced", "Reinforced", "Seam-welded and braced: +6% weight, much stronger.", func(b *kxBuild) {
			b.d.Mass *= 1.06
			b.d.Strength *= 1.25
			b.d.Stiffness *= 1.1
		})}
	if car {
		chassis = append(chassis, opt("lightweight", "Lightweight", "Thinner panels, stripped sound deadening: −8% weight, crumples sooner.", func(b *kxBuild) {
			b.d.Mass *= 0.92
			b.d.Strength *= 0.85
		}))
	}
	add("chassis", "Chassis", chassis...)

	susp := []KXOption{suspension("stock", "Factory suspension", "", 1, 1, 1, 1, 0, 0, nil),
		suspension("comfort", "Soft comfort", "Softer springs and bars: more roll, smoother ride.", 0.8, 0.85, 0.8, 0.8, 0, 0, nil)}
	if car {
		susp = append(susp,
			suspension("lowered", "Lowering springs", "−3.5 cm, firmer.", 1.25, 1.1, 1.2, 1.2, -0.035, 0, nil),
			suspension("sport", "Sport coilovers", "−4.5 cm, stiff, thick bars, more camber.", 1.6, 1.35, 1.6, 1.4, -0.045, 0, func(b *kxBuild) {
				b.d.Front.StaticCamber, b.d.Rear.StaticCamber = deg(-2), deg(-1.5)
			}))
	}
	if d.ID != "bus" {
		susp = append(susp, suspension("lifted", "Lift kit", "+10 cm, long travel: clears rough ground and big tyres.", 0.95, 1.2, 0.7, 0.7, 0.1, 0, func(b *kxBuild) {
			b.travel = 1.3 * max(d.Front.Travel, d.Rear.Travel)
		}))
	}
	if truck || sh.OpenBed || d.ID == "van" || d.ID == "suv" {
		susp = append(susp, suspension("heavy", "Heavy-duty", "Stiffer springs for loads and towing.", 1.4, 1.2, 1.2, 1.3, 0, 0, nil))
	}
	add("suspension", "Suspension", susp...)

	drive := []KXOption{stock("Factory drivetrain")}
	driven := func(b *kxBuild, ds pt.DiffSpec) {
		p := &b.d.Powertrain
		switch p.Layout {
		case pt.FWD:
			p.FrontDiff = ds
		case pt.AWD:
			p.RearDiff, p.CenterDiff = ds, pt.DiffSpec{Type: pt.LSD, Preload: 150, LockRatio: 0.45}
		default:
			p.RearDiff = ds
		}
	}
	drive = append(drive,
		opt("lsd", "Limited-slip differential", "", func(b *kxBuild) { driven(b, pt.DiffSpec{Type: pt.LSD, Preload: 90, LockRatio: 0.45}) }),
		opt("locked", "Locked / welded differential", "Both driven wheels always turn together.", func(b *kxBuild) { driven(b, pt.DiffSpec{Type: pt.Locked}) }))
	if car && d.Powertrain.Layout != pt.AWD && !small {
		drive = append(drive, opt("awd", "AWD conversion", "Four-wheel drive, 40/60, centre and rear LSDs: +60 kg.", func(b *kxBuild) {
			p := &b.d.Powertrain
			p.Layout, p.FrontSplit = pt.AWD, 0.4
			p.FrontDiff = pt.DiffSpec{Type: pt.Open}
			p.CenterDiff = pt.DiffSpec{Type: pt.LSD, Preload: 150, LockRatio: 0.4}
			p.RearDiff = pt.DiffSpec{Type: pt.LSD, Preload: 80, LockRatio: 0.35}
			b.d.Mass += 60
		}))
	}
	add("drivetrain", "Drivetrain", drive...)

	rim := func(b *kxBuild, c [3]float32, spokes int) { b.d.Look.RimColor, b.d.Look.Spokes = c, spokes }
	wheels := []KXOption{stock("Factory wheels and tyres"),
		opt("steel", "Steel wheels, economy tyres", "Heavier, less grip.", func(b *kxBuild) {
			b.tyres(func(a *AxleDef) { a.Tire.Mu *= 0.94; a.WheelMass *= 1.15 })
			rim(b, V3c(0.3, 0.3, 0.32), 0)
		}),
		opt("wide", "Wide wheels", "+4 cm of tread, a bit more grip.", func(b *kxBuild) {
			b.tyres(func(a *AxleDef) { a.Width += 0.04; a.Tire.Mu *= 1.03 })
			rim(b, V3c(0.75, 0.75, 0.74), 10)
		}),
		opt("offroad", "Off-road tyres", "Taller knobbly all-terrains: grip on loose ground, less on tarmac (needs the lift kit).", func(b *kxBuild) {
			r := 0.0
			b.tyres(func(a *AxleDef) {
				r = a.Radius * 0.1
				a.Radius *= 1.1
				a.Width += 0.02
				a.Tire.Mu *= 0.95
				a.Tire.LooseBias = 1
				a.Tire.PeakSlipRatio = 0.13
				a.WheelMass *= 1.25
			})
			b.lift += r
			rim(b, V3c(0.06, 0.06, 0.065), 6)
		})}
	if car {
		wheels = append(wheels,
			opt("sport", "Sport wheels, performance tyres", "Lighter wheels, stickier tyres.", func(b *kxBuild) {
				b.tyres(func(a *AxleDef) { a.Width += 0.02; a.Tire.Mu *= 1.06; a.WheelMass *= 0.9 })
				rim(b, V3c(0.08, 0.08, 0.09), 10)
			}),
			opt("semislick", "Semi-slick track tyres", "R-compound: much more grip on tarmac (lowered or sport suspension).", func(b *kxBuild) {
				b.tyres(func(a *AxleDef) { a.Width += 0.03; a.Tire.Mu *= 1.16; a.Tire.PeakSlipRatio = 0.09 })
				rim(b, V3c(0.75, 0.6, 0.2), 6)
			}))
	}
	add("wheels", "Wheels & tyres", wheels...)

	// --- Body parts.
	front := []KXOption{stock("Factory front bumper")}
	if car {
		front = append(front,
			opt("lip", "Splitter lip", "A little front downforce.", func(b *kxBuild) { b.liftA += 0.06; b.extra("front_lip") }),
			opt("guard", "Rally guard & skid plate", "+18 kg, protects the radiator.", func(b *kxBuild) { b.d.Mass += 18; b.extra("rally_guard") }))
	}
	if !has("bull_bar") && !cabover {
		front = append(front, opt("bullbar", "Bull bar", "Tubular steel guard: +14 kg.", func(b *kxBuild) { b.d.Mass += 14; b.extra("bull_bar") }))
	}
	if truck && !has("push_bumper") {
		front = append(front, opt("push", "Push bumper", "Chrome push bumper: +40 kg.", func(b *kxBuild) { b.d.Mass += 40; b.extra("push_bumper") }))
	}
	add("front_bumper", "Front bumper", front...)

	rear := []KXOption{stock("Factory rear bumper")}
	if car && !sh.OpenBed {
		rear = append(rear, opt("diffuser", "Rear diffuser", "Finned diffuser: a little rear downforce.", func(b *kxBuild) { b.liftA += 0.05; b.extra("rear_diffuser") }))
	}
	if !small {
		rear = append(rear, opt("step", "Step bumper", "Steel step bumper: +12 kg.", func(b *kxBuild) { b.d.Mass += 12; b.extra("rear_step") }),
			opt("tube", "Tube rear guard", "Off-road tube guard: +10 kg.", func(b *kxBuild) { b.d.Mass += 10; b.extra("rear_guard") }))
	}
	add("rear_bumper", "Rear bumper", rear...)

	if !cabover {
		add("hood", "Hood", stock("Factory hood"),
			opt("vented", "Vented hood", "Heat extractors.", func(b *kxBuild) { b.extra("hood_vents") }),
			opt("carbon", "Carbon hood", "−10 kg.", func(b *kxBuild) { b.d.Mass -= 10; b.extra("carbon_hood") }),
			opt("scoop", "Cowl scoop", "Raised scoop for a tall engine.", func(b *kxBuild) { b.dragA += 0.02; b.extra("hood_scoop") }))
	}
	doors := []KXOption{stock("Factory doors"),
		opt("armored", "Reinforced doors", "Steel-plated doors: heavy, hard to tear off.", func(b *kxBuild) { b.d.Look.Doors = "armored"; b.d.Mass += 40 })}
	if car {
		doors = append(doors, opt("carbon", "Carbon doors", "Light carbon skins: −15 kg, come off easily.", func(b *kxBuild) { b.d.Look.Doors = "carbon"; b.d.Mass -= 15 }))
	}
	add("doors", "Doors", doors...)

	lamp := func(slot, name string, styles []string, set func(l *Look, s string), cur string) {
		opts := []KXOption{stock("Factory " + strings.ToLower(name))}
		for _, s := range styles {
			if s == cur {
				continue
			}
			s := s
			opts = append(opts, opt(s, lampNames[s], "", func(b *kxBuild) { set(&b.d.Look, s) }))
		}
		add(slot, name, opts...)
	}
	heads := []string{"sealed_rect", "led_slim", "quad_rect", "round", "tall", "projector", "kx_led", "kx_covered", "tora_wedge", "square_inset", "aoba_aero"}
	tails := []string{"wide_bar", "led_strip", "vertical", "corner", "tall", "kx_louvre", "kx_blade", "tora_block"}
	mirrors := []string{"chrome", "aero", "square", "tow", "van"}
	if truck {
		heads, tails, mirrors = []string{"quad_rect", "round", "tall"}, []string{"vertical", "corner", "tall"}, []string{"truck", "tow", "van"}
	}
	if !isPopup(d.Look) {
		lamp("headlights", "Headlights", heads, func(l *Look, s string) { l.Headlight = s }, d.Look.Headlight)
	}
	lamp("taillights", "Taillights", tails, func(l *Look, s string) { l.Taillight = s }, d.Look.Taillight)

	if car && d.ID != "van" {
		sp := []KXOption{stock("Factory (none)")}
		if has("spoiler") {
			sp[0] = stock("Factory rear wing")
			sp = append(sp, opt("none", "No spoiler", "", func(b *kxBuild) { b.dropExtra("spoiler"); b.liftA -= 0.3 }))
		} else {
			sp = append(sp, opt("wing", "Pedestal wing", "", func(b *kxBuild) { b.liftA += 0.3; b.dragA += 0.05; b.extra("spoiler") }))
		}
		if trunk {
			sp = append(sp, opt("ducktail", "Ducktail", "", func(b *kxBuild) { b.liftA += 0.1; b.dragA += 0.02; b.extra("ducktail") }),
				opt("gt_wing", "GT wing", "Big downforce and drag (lowered or sport suspension).", func(b *kxBuild) {
					b.dropExtra("spoiler")
					b.liftA += 0.7
					b.dragA += 0.12
					b.extra("gt_wing")
				}))
		} else if !sh.OpenBed {
			sp = append(sp, opt("roof_flap", "Roof spoiler", "", func(b *kxBuild) { b.liftA += 0.12; b.dragA += 0.03; b.extra("rally_flaps") }))
		}
		add("spoiler", "Spoiler", sp...)
	}
	lamp("mirrors", "Mirrors", mirrors, func(l *Look, s string) { l.Mirror = s }, d.Look.Mirror)

	if car {
		add("bodykit", "Body kit", stock("Factory body"),
			opt("skirts", "Side skirts", "Low side skirts and a splitter line.", func(b *kxBuild) { b.extra("side_skirts") }),
			opt("widebody", "Widebody kit", "Bolt-on arches, +12 cm track, wider tyres.", func(b *kxBuild) {
				b.d.Shape.HalfWidth += 0.06
				b.d.Front.HalfTrack += 0.06
				b.d.Rear.HalfTrack += 0.06
				b.tyreW = 0.03
				b.dragA += 0.04
				b.d.Mass += 30
				b.extra("wide_arches")
			}))
	}

	if !d.Powertrain.Engine.Electric {
		ex := []KXOption{stock("Factory exhaust"),
			opt("twin", "Sport twin-tip exhaust", "Freer flow: +2% torque.", func(b *kxBuild) {
				b.d.Look.Exhaust = "twin"
				b.scaleTorque(func(float64) float64 { return 1.02 })
			}),
			opt("straight", "Straight pipe", "No silencer: +3% torque, very loud.", func(b *kxBuild) {
				b.d.Look.Exhaust = "straight"
				b.scaleTorque(func(float64) float64 { return 1.03 })
			})}
		if car && !small {
			ex = append(ex, opt("side", "Side pipes", "Exits ahead of the rear wheels.", func(b *kxBuild) {
				b.d.Look.Exhaust = "side"
				b.scaleTorque(func(float64) float64 { return 1.02 })
			}))
		}
		if (truck || sh.OpenBed) && !has("exhaust_stack") && !cabover {
			ex = append(ex, opt("stack", "Exhaust stack", "Vertical chrome stack behind the cab.", func(b *kxBuild) { b.extra("exhaust_stack") }))
		}
		add("exhaust", "Exhaust", ex...)
	}

	if car {
		add("seats", "Seats", stock("Factory seats"),
			opt("buckets", "Bucket seats", "Fixed-back buckets with bolsters: −12 kg.", func(b *kxBuild) { b.d.Mass -= 12; b.extra("bucket_seats") }))
	}
	dash := []string{"vintage", "sport", "offroad", "work", "city", "estate", "kx80", "kx00"}
	if truck {
		dash = []string{"commercial", "cabover", "hauler", "tipper", "fire"}
	}
	var dopts []KXOption
	dopts = append(dopts, stock("Factory dashboard"))
	for _, s := range dash {
		if s == d.Look.Interior || s == "work" && !sh.OpenBed {
			continue
		}
		s := s
		dopts = append(dopts, opt("dash_"+s, dashNames[s], "Dashboard, steering wheel and gauges.", func(b *kxBuild) { b.d.Look.Interior = s }))
	}
	add("dashboard", "Dashboard", dopts...)

	if car || sh.OpenBed {
		add("interior", "Interior", stock("Factory interior"),
			opt("cage", "Roll cage", "Bolt-in cage: stiffer shell.", func(b *kxBuild) { b.d.Stiffness *= 1.1; b.d.Mass += 25; b.extra("roll_cage") }),
			opt("rally", "Rally interior", "Full cage, trip meter, door numbers.", func(b *kxBuild) {
				b.d.Stiffness *= 1.12
				b.d.Strength *= 1.08
				b.d.Mass += 30
				b.extra("roll_cage", "rally_gear")
			}))
	}
	if trunk {
		add("rear", "Rear body", stock("Factory rear"),
			opt("fastback", "Fastback", "Longer sloping rear window, shorter boot lid.", func(b *kxBuild) {
				s := &b.d.Shape
				s.CabinRear = (s.CabinRear + xr) / 2
				b.dragA -= 0.02
			}),
			opt("longroof", "Long roof (estate)", "Roof extended to the tail with a big tailgate: +30 kg.", func(b *kxBuild) {
				s := &b.d.Shape
				s.RoofRear, s.CabinRear = xr+0.14, xr
				b.d.Mass += 30
			}))
	}
	if sh.OpenBed {
		cargo := []KXOption{stock("Empty bed")}
		cargo = append(cargo,
			opt("load", "Payload: 350 kg of crates", "Strapped-down load in the bed (it can come loose in a crash).", func(b *kxBuild) {
				b.d.Mass += 350
				b.extra("bed_load")
			}),
			opt("cage", "Cargo cage", "Tubular cage around the bed.", func(b *kxBuild) { b.extra("bed_cage") }),
			opt("load_cage", "Payload and cage", "", func(b *kxBuild) { b.d.Mass += 350; b.extra("bed_load", "bed_cage") }))
		if !has("sport_bar") {
			cargo = append(cargo, opt("rollbar", "Roll bar with lamps", "", func(b *kxBuild) { b.extra("sport_bar") }))
		}
		add("cargo", "Cargo bed", cargo...)
	}
	if car && !small {
		add("roof", "Roof", stock("Bare roof"),
			opt("rack", "Roof rack", "+12 kg.", func(b *kxBuild) { b.d.Mass += 12; b.dragA += 0.04; b.extra("roof_rack") }),
			opt("pods", "Light pods", "Four spot lamps (extra-lights channel).", func(b *kxBuild) { b.d.Mass += 9; b.extra("roof_pods") }),
			opt("ledbar", "LED light bar", "(extra-lights channel)", func(b *kxBuild) { b.d.Mass += 6; b.extra("led_bar") }))
	}

	rules := []KXRule{
		{Slot: "wheels", Option: "offroad", Needs: "suspension", Allowed: []string{"lifted"}, Why: "off-road tyres need the lift kit to clear the arches"},
		{Slot: "wheels", Option: "semislick", Needs: "suspension", Allowed: []string{"stock", "lowered", "sport"}, Why: "semi-slicks need road suspension"},
		{Slot: "spoiler", Option: "gt_wing", Needs: "suspension", Allowed: []string{"lowered", "sport"}, Why: "the GT wing needs a lowered car"},
	}
	return slots, rules
}

var lampNames = map[string]string{
	"sealed_rect": "Sealed-beam rectangles", "led_slim": "Slim LED", "quad_rect": "Quad rectangles", "round": "Round",
	"tall": "Tall upright", "projector": "Projectors", "kx_led": "LED blades", "kx_covered": "Covered lamps", "tora_wedge": "Wedge lamps", "square_inset": "Square inset", "aoba_aero": "Aero flush lamps",
	"wide_bar": "Wide bar", "led_strip": "LED strip", "vertical": "Vertical", "corner": "Corner blocks",
	"kx_louvre": "Louvred bar", "kx_blade": "LED blade", "tora_block": "Block lamps",
	"chrome": "Chrome round", "aero": "Aero", "square": "Square", "tow": "Towing", "van": "Van", "truck": "Truck",
}

var dashNames = map[string]string{
	"vintage": "1980s wood-trim dash", "sport": "Sport dash", "offroad": "Off-road dash", "work": "Work-truck dash",
	"city": "Compact-car dash", "estate": "Family dash", "kx80": "1990 binnacle dash", "kx00": "2000s screen dash",
	"commercial": "Van dash", "cabover": "Cab-over dash", "hauler": "Long-haul dash", "tipper": "Work-truck dash", "fire": "Fire-service dash",
}

func maxTorque(e pt.EngineSpec) float64 {
	m := 0.0
	for _, c := range e.Torque {
		m = max(m, c.Torque)
	}
	return m
}
