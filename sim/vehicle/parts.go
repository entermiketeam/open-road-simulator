// Package vehicle assembles a complete drivable vehicle: a soft-body
// chassis, wheels with suspension and tires, a powertrain, steering,
// aerodynamics, driver assists and the damage model.
package vehicle

// Part identifies a body part for damage reporting.
type Part int

const (
	PartFrame Part = iota
	PartFrontBumper
	PartRearBumper
	PartHood
	PartTrunk // trunk lid, tailgate, hatch or bed
	PartRoof
	PartDoorFL
	PartDoorFR
	PartDoorRL
	PartDoorRR
	PartFenderFL
	PartFenderFR
	PartQuarterRL
	PartQuarterRR
	PartEngine
	PartRadiator
	PartGrille
	PartHeadlightL
	PartHeadlightR
	PartTaillightL
	PartTaillightR
	PartMirrorL
	PartMirrorR
	PartPlateFront
	PartPlateRear
	PartExhaust
	PartExtra // spoiler, spare wheel, roof rack, bull bar (vehicle specific)
	// Chassis zones ahead of the front axle and behind the rear axle (the
	// rails, crumple zones and their cross members); PartFrame is the
	// cabin floor and sills between them (the safety cell).
	PartChassisFront
	PartChassisRear
	PartTipper // dump truck tipping body
	// Wheel-arch liners (liners.go).
	PartLinerFL
	PartLinerFR
	PartLinerRL
	PartLinerRR
	// Physical interior (cabin.go).
	PartDash
	PartColumn
	PartSeatL
	PartSeatR
	PartSeatRear
	PartConsole
	// Engine components (enginephys.go): PartEngine is the block.
	PartCylinderHead
	PartOilPan
	PartIntake
	PartExhaustManifold // headers / exhaust manifold on the head
	PartAccessories     // front accessory drive: timing cover, pulleys, belt, water pump, alternator, fan
	PartGearbox         // bellhousing and gearbox bolted to the back of the block
	PartCooling         // coolant hoses between the radiator and the engine
	NumParts
)

var partNames = [NumParts]string{
	"frame", "front_bumper", "rear_bumper", "hood", "trunk", "roof",
	"door_fl", "door_fr", "door_rl", "door_rr",
	"fender_fl", "fender_fr", "quarter_rl", "quarter_rr",
	"engine", "radiator", "grille", "headlight_l", "headlight_r",
	"taillight_l", "taillight_r", "mirror_l", "mirror_r",
	"plate_front", "plate_rear", "exhaust", "extra",
	"chassis_front", "chassis_rear", "tipper",
	"liner_fl", "liner_fr", "liner_rl", "liner_rr",
	"dashboard", "steering_column", "seat_l", "seat_r", "seat_rear", "console",
	"cylinder_head", "oil_pan", "intake_manifold",
	"exhaust_manifold", "accessory_drive", "gearbox", "coolant_hoses",
}

// engineComponent reports whether p is one of the engine's own physical
// components (block, head, oil pan, intake, exhaust manifold, accessory
// drive, gearbox). They carry their own masses. (The coolant hoses have no
// nodes of their own: they are beams between the radiator and the engine.)
func engineComponent(p Part) bool {
	switch p {
	case PartEngine, PartCylinderHead, PartOilPan, PartIntake, PartExhaustManifold, PartAccessories, PartGearbox:
		return true
	}
	return false
}

// engineBayPart reports whether p belongs to the engine or its cooling: nodes
// that bolt-on parts and the cabin must not be mounted to.
func engineBayPart(p Part) bool { return engineComponent(p) || p == PartRadiator || p == PartCooling }

func (p Part) String() string { return partNames[p] }

// PartNames returns all part names in index order.
func PartNames() []string { return partNames[:] }

// Skin materials, for renderers.
const (
	MatPaint uint8 = iota
	MatGlass
	MatTrim
	MatUnderbody
	MatHeadlight
	MatTaillight
	MatInterior  // interior trim / door openings revealed when panels are lost
	MatEngineBay // under the hood
	// MatBayDeck is the structural deck over the engine bay, under the hood
	// panel. It takes part in collisions like any skin, but renderers may
	// leave it out so the engine shows once the hood is lost.
	MatBayDeck
)
