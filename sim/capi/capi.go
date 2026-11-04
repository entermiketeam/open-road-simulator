// Package main builds the simulation as a C shared library:
//
//	go build -buildmode=c-shared -o libopenroad.dylib ./capi
//
// The exported functions implement openroad.h. All data crosses the
// boundary as plain C structs or caller-owned buffers; no Go pointers are
// ever handed to C, which keeps the cgo pointer rules trivially satisfied.
package main

/*
#include <stdlib.h>
#include "openroad_types.h"
*/
import "C"

import (
	"encoding/json"
	"fmt"
	"sync"
	"unsafe"

	"openroad/sim/env"
	. "openroad/sim/mathx"
	"openroad/sim/vehicle"
	"openroad/sim/world"
)

func main() {}

var (
	mu        sync.Mutex
	worlds          = map[int32]*handle{}
	nextWorld int32 = 1
	lastErr   *C.char
	catalog   *C.char
)

type handle struct {
	w     *world.World
	props *C.char
}

func setErr(format string, args ...any) {
	mu.Lock()
	defer mu.Unlock()
	if lastErr != nil {
		C.free(unsafe.Pointer(lastErr))
	}
	lastErr = C.CString(fmt.Sprintf(format, args...))
}

func getWorld(id C.ors_world) *world.World {
	mu.Lock()
	defer mu.Unlock()
	if h, ok := worlds[int32(id)]; ok {
		return h.w
	}
	return nil
}

func b2i(b bool) C.int32_t {
	if b {
		return 1
	}
	return 0
}

// withVehicle runs fn under the world lock; reports an error on failure.
func withVehicle(w C.ors_world, v C.ors_vehicle, fn func(*world.World, *vehicle.Vehicle)) C.int32_t {
	wd := getWorld(w)
	if wd == nil {
		setErr("invalid world handle %d", w)
		return 0
	}
	if !wd.With(int32(v), func(veh *vehicle.Vehicle) { fn(wd, veh) }) {
		setErr("invalid vehicle handle %d", v)
		return 0
	}
	return 1
}

//export ors_api_version
func ors_api_version() C.int32_t { return C.ORS_API_VERSION }

//export ors_last_error
func ors_last_error() *C.char {
	mu.Lock()
	defer mu.Unlock()
	if lastErr == nil {
		lastErr = C.CString("")
	}
	return lastErr
}

//export ors_free_string
func ors_free_string(s *C.char) { C.free(unsafe.Pointer(s)) }

//export ors_catalog_json
func ors_catalog_json() *C.char {
	mu.Lock()
	defer mu.Unlock()
	if catalog == nil {
		var vs []vehicle.Info
		for _, id := range vehicle.IDs() {
			d, _ := vehicle.Lookup(id)
			vs = append(vs, vehicle.DefInfo(d))
		}
		type surf struct {
			Name  string     `json:"name"`
			Color [3]float32 `json:"color"`
		}
		var ss []surf
		for _, s := range env.Surfaces {
			ss = append(ss, surf{s.Name, s.Color})
		}
		b, _ := json.Marshal(map[string]any{
			"api_version": C.ORS_API_VERSION,
			"vehicles":    vs,
			"maps":        env.MapNames,
			"surfaces":    ss,
			"parts":       vehicle.PartNames(),
		})
		catalog = C.CString(string(b))
	}
	return catalog
}

//export ors_world_create
func ors_world_create(mapName *C.char) C.ors_world {
	w, err := world.New(C.GoString(mapName))
	if err != nil {
		setErr("%v", err)
		return 0
	}
	mu.Lock()
	defer mu.Unlock()
	id := nextWorld
	nextWorld++
	worlds[id] = &handle{w: w}
	return C.ors_world(id)
}

//export ors_world_destroy
func ors_world_destroy(w C.ors_world) {
	mu.Lock()
	defer mu.Unlock()
	if h, ok := worlds[int32(w)]; ok {
		if h.props != nil {
			C.free(unsafe.Pointer(h.props))
		}
		delete(worlds, int32(w))
	}
}

//export ors_world_step
func ors_world_step(w C.ors_world, dt C.float) {
	if wd := getWorld(w); wd != nil {
		wd.Step(float64(dt))
	}
}

//export ors_world_set_option
func ors_world_set_option(w C.ors_world, key *C.char, value C.float) C.int32_t {
	wd := getWorld(w)
	if wd == nil {
		setErr("invalid world handle %d", w)
		return 0
	}
	v := float64(value)
	switch k := C.GoString(key); k {
	case "time_scale":
		wd.TimeScale = Clamp(v, 0, 4)
	case "paused":
		wd.Paused = v != 0
	case "gravity":
		wd.Gravity = V(0, 0, -v)
	case "max_substeps":
		wd.MaxSteps = int(Clamp(v, 1, 2000))
	default:
		setErr("unknown world option %q", k)
		return 0
	}
	return 1
}

//export ors_world_props_json
func ors_world_props_json(w C.ors_world) *C.char {
	mu.Lock()
	defer mu.Unlock()
	h, ok := worlds[int32(w)]
	if !ok {
		return nil
	}
	if h.props == nil {
		h.props = C.CString(string(h.w.Env.PropsJSON()))
	}
	return h.props
}

//export ors_world_terrain_info
func ors_world_terrain_info(w C.ors_world, out *C.ors_terrain_info) C.int32_t {
	wd := getWorld(w)
	if wd == nil || out == nil {
		setErr("invalid arguments")
		return 0
	}
	t := wd.Env.Terrain
	out.nx, out.ny = C.int32_t(t.NX), C.int32_t(t.NY)
	out.cell = C.float(t.Cell)
	out.origin_x, out.origin_y = C.float(t.OriginX), C.float(t.OriginY)
	return 1
}

//export ors_world_copy_heights
func ors_world_copy_heights(w C.ors_world, out *C.float, count C.int32_t) C.int32_t {
	wd := getWorld(w)
	if wd == nil || out == nil {
		setErr("invalid arguments")
		return 0
	}
	h := wd.Env.Terrain.H
	if int(count) < len(h) {
		setErr("buffer too small: need %d", len(h))
		return 0
	}
	dst := unsafe.Slice((*float32)(unsafe.Pointer(out)), len(h))
	copy(dst, h)
	return 1
}

//export ors_world_copy_surfaces
func ors_world_copy_surfaces(w C.ors_world, out *C.uint8_t, count C.int32_t) C.int32_t {
	wd := getWorld(w)
	if wd == nil || out == nil {
		setErr("invalid arguments")
		return 0
	}
	s := wd.Env.Terrain.S
	if int(count) < len(s) {
		setErr("buffer too small: need %d", len(s))
		return 0
	}
	copy(unsafe.Slice((*uint8)(unsafe.Pointer(out)), len(s)), s)
	return 1
}

//export ors_world_ground_height
func ors_world_ground_height(w C.ors_world, x, y C.float) C.float {
	wd := getWorld(w)
	if wd == nil {
		return 0
	}
	return C.float(wd.Env.Ground(V(float64(x), float64(y), 1e4)).Point.Z)
}

//export ors_world_sim_time
func ors_world_sim_time(w C.ors_world) C.double {
	if wd := getWorld(w); wd != nil {
		return C.double(wd.SimTime())
	}
	return 0
}

//export ors_vehicle_spawn
func ors_vehicle_spawn(w C.ors_world, id, spawn *C.char) C.ors_vehicle {
	wd := getWorld(w)
	if wd == nil {
		setErr("invalid world handle %d", w)
		return 0
	}
	v, err := wd.Spawn(C.GoString(id), C.GoString(spawn))
	if err != nil {
		setErr("%v", err)
		return 0
	}
	return C.ors_vehicle(v)
}

//export ors_vehicle_spawn_at
func ors_vehicle_spawn_at(w C.ors_world, id *C.char, x, y, z, yaw C.float) C.ors_vehicle {
	wd := getWorld(w)
	if wd == nil {
		setErr("invalid world handle %d", w)
		return 0
	}
	v, err := wd.SpawnAt(C.GoString(id), V(float64(x), float64(y), float64(z)), float64(yaw))
	if err != nil {
		setErr("%v", err)
		return 0
	}
	return C.ors_vehicle(v)
}

//export ors_vehicle_remove
func ors_vehicle_remove(w C.ors_world, v C.ors_vehicle) C.int32_t {
	wd := getWorld(w)
	if wd == nil || !wd.Remove(int32(v)) {
		setErr("invalid handle")
		return 0
	}
	return 1
}

//export ors_vehicle_reset
func ors_vehicle_reset(w C.ors_world, v C.ors_vehicle, atSpawn C.int32_t) C.int32_t {
	return withVehicle(w, v, func(wd *world.World, veh *vehicle.Vehicle) { veh.Reset(wd.Env, atSpawn != 0) })
}

//export ors_vehicle_set_input
func ors_vehicle_set_input(w C.ors_world, v C.ors_vehicle, in *C.ors_input) C.int32_t {
	if in == nil {
		setErr("nil input")
		return 0
	}
	return withVehicle(w, v, func(_ *world.World, veh *vehicle.Vehicle) {
		veh.Input = vehicle.Input{
			Throttle:  Clamp(float64(in.throttle), 0, 1),
			Brake:     Clamp(float64(in.brake), 0, 1),
			Steer:     Clamp(float64(in.steer), -1, 1),
			Clutch:    Clamp(float64(in.clutch), 0, 1),
			Handbrake: Clamp(float64(in.handbrake), 0, 1),
		}
	})
}

//export ors_vehicle_shift
func ors_vehicle_shift(w C.ors_world, v C.ors_vehicle, delta C.int32_t) C.int32_t {
	return withVehicle(w, v, func(_ *world.World, veh *vehicle.Vehicle) {
		if delta > 0 {
			veh.ShiftUp()
		} else if delta < 0 {
			veh.ShiftDown()
		}
	})
}

//export ors_vehicle_set_option
func ors_vehicle_set_option(w C.ors_world, v C.ors_vehicle, key *C.char, value C.float) C.int32_t {
	k := C.GoString(key)
	on := value != 0
	ok := true
	r := withVehicle(w, v, func(_ *world.World, veh *vehicle.Vehicle) {
		switch k {
		case "abs":
			veh.Assists.ABS = on
		case "tcs":
			veh.Assists.TCS = on
		case "arcade_reverse":
			veh.Assists.ArcadeReverse = on
		case "steer_assist":
			veh.Assists.SteerAssist = on
		case "automatic":
			veh.SetAutomatic(on)
		case "auto_clutch":
			veh.PT.AutoClutch = on
		case "diff_lock":
			veh.SetDiffLock(on)
		default:
			ok = false
		}
	})
	if r == 1 && !ok {
		setErr("unknown vehicle option %q", k)
		return 0
	}
	return r
}

func quat(dst *[4]C.float, q Quat) {
	dst[0], dst[1], dst[2], dst[3] = C.float(q.W), C.float(q.X), C.float(q.Y), C.float(q.Z)
}

func vec(dst *[3]C.float, v Vec3) {
	dst[0], dst[1], dst[2] = C.float(v.X), C.float(v.Y), C.float(v.Z)
}

//export ors_vehicle_get_telemetry
func ors_vehicle_get_telemetry(w C.ors_world, v C.ors_vehicle, out *C.ors_telemetry) C.int32_t {
	if out == nil {
		setErr("nil output")
		return 0
	}
	return withVehicle(w, v, func(_ *world.World, veh *vehicle.Vehicle) {
		t := veh.Telemetry()
		vec(&out.pos, t.Pos)
		quat(&out.rot, t.Rot)
		vec(&out.vel, t.Vel)
		out.speed = C.float(t.Speed)
		out.rpm = C.float(t.RPM)
		out.redline_rpm = C.float(t.RedlineRPM)
		out.gear = C.int32_t(t.Gear)
		out.num_gears = C.int32_t(t.NumGears)
		out.automatic = b2i(t.Automatic)
		out.throttle = C.float(t.Throttle)
		out.brake = C.float(t.Brake)
		out.clutch = C.float(t.Clutch)
		out.steer_angle = C.float(t.SteerAngle)
		out.engine_torque = C.float(t.EngineTorque)
		out.engine_health = C.float(t.EngineHealth)
		out.engine_temp = C.float(t.EngineTemp)
		out.coolant = C.float(t.Coolant)
		out.damage = C.float(t.Damage)
		out.lat_g = C.float(t.LatG)
		out.long_g = C.float(t.LongG)
		out.abs_active = b2i(t.ABSActive)
		out.tcs_active = b2i(t.TCSActive)
		out.odometer = C.float(t.Odometer)
	})
}

//export ors_vehicle_info_json
func ors_vehicle_info_json(w C.ors_world, v C.ors_vehicle) *C.char {
	var s string
	if withVehicle(w, v, func(_ *world.World, veh *vehicle.Vehicle) { s = string(veh.InfoJSON()) }) == 0 {
		return nil
	}
	return C.CString(s)
}

//export ors_vehicle_node_count
func ors_vehicle_node_count(w C.ors_world, v C.ors_vehicle) C.int32_t {
	var n int
	withVehicle(w, v, func(_ *world.World, veh *vehicle.Vehicle) { n = len(veh.Body.Nodes) })
	return C.int32_t(n)
}

//export ors_vehicle_copy_nodes
func ors_vehicle_copy_nodes(w C.ors_world, v C.ors_vehicle, xyz *C.float, max C.int32_t) C.int32_t {
	if xyz == nil {
		return 0
	}
	n := 0
	withVehicle(w, v, func(_ *world.World, veh *vehicle.Vehicle) {
		nodes := veh.Body.Nodes
		n = min(len(nodes), int(max))
		dst := unsafe.Slice((*float32)(unsafe.Pointer(xyz)), n*3)
		for i := 0; i < n; i++ {
			p := nodes[i].Pos
			dst[i*3], dst[i*3+1], dst[i*3+2] = float32(p.X), float32(p.Y), float32(p.Z)
		}
	})
	return C.int32_t(n)
}

//export ors_vehicle_tri_count
func ors_vehicle_tri_count(w C.ors_world, v C.ors_vehicle) C.int32_t {
	var n int
	withVehicle(w, v, func(_ *world.World, veh *vehicle.Vehicle) { n = len(veh.Body.Tris) })
	return C.int32_t(n)
}

//export ors_vehicle_copy_tris
func ors_vehicle_copy_tris(w C.ors_world, v C.ors_vehicle, idx *C.int32_t, mat *C.uint8_t, max C.int32_t) C.int32_t {
	n := 0
	withVehicle(w, v, func(_ *world.World, veh *vehicle.Vehicle) {
		tris := veh.Body.Tris
		n = min(len(tris), int(max))
		var ix []int32
		var mt []uint8
		if idx != nil {
			ix = unsafe.Slice((*int32)(unsafe.Pointer(idx)), n*3)
		}
		if mat != nil {
			mt = unsafe.Slice((*uint8)(unsafe.Pointer(mat)), n)
		}
		for i := 0; i < n; i++ {
			if ix != nil {
				ix[i*3], ix[i*3+1], ix[i*3+2] = tris[i].A, tris[i].B, tris[i].C
			}
			if mt != nil {
				mt[i] = tris[i].Material
			}
		}
	})
	return C.int32_t(n)
}

//export ors_vehicle_copy_tri_visibility
func ors_vehicle_copy_tri_visibility(w C.ors_world, v C.ors_vehicle, vis *C.uint8_t, max C.int32_t) C.int32_t {
	if vis == nil {
		return 0
	}
	n := 0
	withVehicle(w, v, func(_ *world.World, veh *vehicle.Vehicle) {
		tris := veh.Body.Tris
		n = min(len(tris), int(max))
		dst := unsafe.Slice((*uint8)(unsafe.Pointer(vis)), n)
		for i := 0; i < n; i++ {
			dst[i] = 0
			if veh.Body.TriVisible(&tris[i]) {
				dst[i] = 1
			}
		}
	})
	return C.int32_t(n)
}

//export ors_vehicle_wheel_count
func ors_vehicle_wheel_count(w C.ors_world, v C.ors_vehicle) C.int32_t {
	var n int
	withVehicle(w, v, func(_ *world.World, veh *vehicle.Vehicle) { n = len(veh.Wheels) })
	return C.int32_t(n)
}

//export ors_vehicle_copy_wheels
func ors_vehicle_copy_wheels(w C.ors_world, v C.ors_vehicle, out *C.ors_wheel, max C.int32_t) C.int32_t {
	if out == nil {
		return 0
	}
	n := 0
	withVehicle(w, v, func(_ *world.World, veh *vehicle.Vehicle) {
		n = min(len(veh.Wheels), int(max))
		dst := unsafe.Slice(out, n)
		for i := 0; i < n; i++ {
			wh := veh.Wheels[i]
			o := &dst[i]
			vec(&o.pos, wh.HubPos)
			quat(&o.rot, wh.Rot.Mul(QuatFromAxisAngle(V(0, 1, 0), wh.Angle)))
			o.radius = C.float(wh.Def.Radius)
			o.width = C.float(wh.Def.Width)
			o.compression = C.float(wh.S / wh.Def.Travel)
			o.load = C.float(wh.Load)
			o.slip_ratio = C.float(wh.Result.SlipRatio)
			o.slip_angle = C.float(wh.Result.SlipAngle)
			o.spin = C.float(wh.Omega)
			o.surface = C.int32_t(wh.Surface)
			o.contact = b2i(wh.Contact)
			o.flat = b2i(wh.Flat)
			o.broken = b2i(wh.Broken)
			toe, camber := wh.Alignment()
			o.toe, o.camber = C.float(toe), C.float(camber)
		}
	})
	return C.int32_t(n)
}

//export ors_vehicle_copy_damage
func ors_vehicle_copy_damage(w C.ors_world, v C.ors_vehicle, parts *C.float, max C.int32_t) C.int32_t {
	if parts == nil {
		return 0
	}
	n := 0
	withVehicle(w, v, func(_ *world.World, veh *vehicle.Vehicle) {
		n = min(int(vehicle.NumParts), int(max))
		dst := unsafe.Slice((*float32)(unsafe.Pointer(parts)), n)
		for i := 0; i < n; i++ {
			dst[i] = float32(veh.Damage.Parts[i])
		}
	})
	return C.int32_t(n)
}
