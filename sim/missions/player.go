package missions

import (
	. "openroad/sim/mathx"
	"openroad/sim/vehicle"
)

// PlayerOf snapshots a vehicle for Update.
func PlayerOf(v *vehicle.Vehicle) *Player {
	return &Player{VehicleID: v.ID, Def: v.Def.ID, Pos: v.Frame.C, Vel: v.Frame.V,
		Fwd: v.Frame.Dir(V(1, 0, 0)), Damage: v.Damage.Overall, Resets: v.Resets}
}
