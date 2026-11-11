package vehicle

import "math"

// WheelDamage reports the state of one wheel/suspension corner.
type WheelDamage struct {
	Toe, Camber  float64 // alignment error (rad), from bent arms + chassis deformation
	Spring       float64 // 0..1
	Damper       float64 // 0..1
	Flat, Broken bool
}

// DamageReport summarises physical damage.
type DamageReport struct {
	Parts    [NumParts]float64 // 0 = intact, 1 = destroyed
	Detached [NumParts]bool
	Wheels   []WheelDamage
	Engine   float64 // mechanical engine damage 0..1
	// EngineParts: the state of each engine component (enginephys.go).
	EngineParts EngineDamage
	Radiator    float64
	Overall     float64
	// Structure: chassis zones, bend, cabin intrusion and their effects.
	Structure StructureDamage
}

// updateDamage derives the damage report and its gameplay consequences
// (engine power, overheating) from the physical state of the body.
func (v *Vehicle) updateDamage(dt float64) {
	b := v.Body
	d := &v.Damage
	for p := Part(0); p < NumParts; p++ {
		c := v.build.PartCap[p]
		if c <= 0 {
			continue
		}
		d.Parts[p] = math.Min(1, b.PartWork[p]/c+0.5*float64(b.PartBroken[p])/math.Max(1, partBeams(v, p)))
	}
	for p, beams := range v.build.MountBeams {
		broken, total := 0, 0
		for _, id := range beams {
			if v.preBroken[id] {
				continue // taken out with a removed component: not damage
			}
			total++
			if b.Beams[id].Broken {
				broken++
			}
		}
		d.Detached[p] = total > 0 && float64(broken) > 0.6*float64(total)
		if d.Detached[p] {
			d.Parts[p] = 1
		}
	}

	// Components removed by the configuration are not damage.
	for p := Part(0); p < NumParts; p++ {
		if v.removedPart[p] {
			d.Parts[p], d.Detached[p] = 0, true
		}
	}

	// Engine: mount/engine-bay deformation. Heavy intrusion destroys it.
	d.Engine = v.engineDamage() // block, mounts, displacement, blows and oil (enginephys.go)
	d.Radiator = d.Parts[PartRadiator]
	if v.noRadiator {
		d.Radiator, v.coolant = 0, 0 // nothing to leak: there is no coolant at all
	}

	// Cooling: a damaged radiator leaks coolant; without coolant the engine
	// overheats and starts to lose power, eventually seizing.
	if d.Radiator > 0.2 {
		v.coolant = math.Max(0, v.coolant-(d.Radiator-0.2)*0.03*dt)
	}
	// A blown head gasket pushes combustion gas into the coolant (more heat)
	// and lets the coolant into the cylinders (it is lost as steam).
	gasket := d.EngineParts.Gasket
	if gasket > 0.15 && v.EngineRunning() {
		v.coolant = math.Max(0, v.coolant-(gasket-0.15)*0.02*dt)
	}
	rpmFrac := v.PT.Engine.RPM() / v.Def.Powertrain.Engine.RedlineRPM
	heat := 4 + 10*v.PT.Engine.Throttle*rpmFrac + 8*gasket*rpmFrac
	cool := 0.12 * (v.EngineTemp - 20) * (0.1 + 0.9*v.coolant)
	target := 90.0
	if v.coolant > 0.5 && v.EngineTemp < target {
		cool = 0 // thermostat closed while warming up
	}
	if v.coolant > 0.5 && v.EngineTemp > target {
		cool = math.Max(cool, (v.EngineTemp-target)*2) // thermostat open
	}
	v.EngineTemp += (heat - cool) * dt
	heatDamage := 0.0
	if v.EngineTemp > 125 {
		heatDamage = math.Min(1, (v.EngineTemp-125)/40)
	}
	health := (1 - d.Engine) * (1 - heatDamage)
	if v.PT.Engine.Health <= 0 {
		health = 0 // seized engines stay seized
	}
	v.PT.Engine.Health = math.Max(0, health)
	// Lost compression and air leaking past a cracked intake make it
	// misfire even while it still pulls.
	ep := &d.EngineParts
	v.PT.Engine.Misfire = Clamp01(math.Max((0.75-health)/0.75, math.Max(0.8*ep.Compression, 0.5*ep.Intake)))

	// Wheels.
	d.Wheels = d.Wheels[:0]
	for _, w := range v.Wheels {
		toe, camber := w.Alignment()
		d.Wheels = append(d.Wheels, WheelDamage{Toe: toe, Camber: camber,
			Spring: w.SpringDamage, Damper: w.DamperDamage, Flat: w.Flat, Broken: w.Broken})
	}

	v.measureStructure()

	// Overall: weighted mix of structure, engine and wheels.
	sum, wsum := 0.0, 0.0
	for p := Part(0); p < NumParts; p++ {
		if engineComponent(p) && p != PartEngine {
			continue // the engine counts once (its components are in EngineParts)
		}
		wt := 1.0
		switch p {
		case PartFrame:
			wt = 3
		case PartChassisFront, PartChassisRear:
			wt = 2
		}
		sum += d.Parts[p] * wt
		wsum += wt
	}
	wheel := 0.0
	for _, wd := range d.Wheels {
		x := math.Min(1, (math.Abs(wd.Toe)+math.Abs(wd.Camber))*5+wd.Spring*0.5)
		if wd.Flat {
			x = math.Max(x, 0.5)
		}
		if wd.Broken {
			x = 1
		}
		wheel += x
	}
	d.Overall = math.Min(1, (sum+wheel*1.5)/(wsum+float64(len(d.Wheels))*1.5)*1.8)
}

func partBeams(v *Vehicle, p Part) float64 {
	n := 0
	for i := range v.Body.Beams {
		if Part(v.Body.Beams[i].Part) == p {
			n++
		}
	}
	return float64(n)
}

// Clamp01 limits x to [0, 1].
func Clamp01(x float64) float64 { return math.Max(0, math.Min(1, x)) }
