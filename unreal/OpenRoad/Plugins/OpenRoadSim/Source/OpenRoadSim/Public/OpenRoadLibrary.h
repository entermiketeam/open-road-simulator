// Runtime binding to the Go simulation library (libopenroad).
//
// The library is a cgo c-shared binary. It is loaded with
// FPlatformProcess::GetDllHandle and every entry point is resolved by name,
// so the plugin does not link against it and no import library is needed
// on Windows. The Go runtime cannot be unloaded, so the handle is never
// freed (this also means the library survives Live Coding / hot reload).
#pragma once

#include "CoreMinimal.h"
#include "openroad.h"

// X(return type, name, parameter list) for every function in openroad.h.
#define OPENROAD_FUNCTIONS(X) \
	X(int32_t, ors_api_version, (void)) \
	X(const char*, ors_last_error, (void)) \
	X(const char*, ors_catalog_json, (void)) \
	X(void, ors_free_string, (char*)) \
	X(ors_world, ors_world_create, (const char*)) \
	X(void, ors_world_destroy, (ors_world)) \
	X(void, ors_world_step, (ors_world, float)) \
	X(int32_t, ors_world_set_option, (ors_world, const char*, float)) \
	X(const char*, ors_world_props_json, (ors_world)) \
	X(int32_t, ors_world_terrain_info, (ors_world, ors_terrain_info*)) \
	X(int32_t, ors_world_copy_heights, (ors_world, float*, int32_t)) \
	X(int32_t, ors_world_copy_surfaces, (ors_world, uint8_t*, int32_t)) \
	X(float, ors_world_ground_height, (ors_world, float, float)) \
	X(double, ors_world_sim_time, (ors_world)) \
	X(ors_vehicle, ors_vehicle_spawn, (ors_world, const char*, const char*)) \
	X(ors_vehicle, ors_vehicle_spawn_at, (ors_world, const char*, float, float, float, float)) \
	X(int32_t, ors_vehicle_remove, (ors_world, ors_vehicle)) \
	X(int32_t, ors_vehicle_reset, (ors_world, ors_vehicle, int32_t)) \
	X(int32_t, ors_vehicle_set_input, (ors_world, ors_vehicle, const ors_input*)) \
	X(int32_t, ors_vehicle_shift, (ors_world, ors_vehicle, int32_t)) \
	X(int32_t, ors_vehicle_set_option, (ors_world, ors_vehicle, const char*, float)) \
	X(int32_t, ors_vehicle_get_telemetry, (ors_world, ors_vehicle, ors_telemetry*)) \
	X(char*, ors_vehicle_info_json, (ors_world, ors_vehicle)) \
	X(int32_t, ors_vehicle_node_count, (ors_world, ors_vehicle)) \
	X(int32_t, ors_vehicle_copy_nodes, (ors_world, ors_vehicle, float*, int32_t)) \
	X(int32_t, ors_vehicle_tri_count, (ors_world, ors_vehicle)) \
	X(int32_t, ors_vehicle_copy_tris, (ors_world, ors_vehicle, int32_t*, uint8_t*, int32_t)) \
	X(int32_t, ors_vehicle_copy_tri_visibility, (ors_world, ors_vehicle, uint8_t*, int32_t)) \
	X(int32_t, ors_vehicle_wheel_count, (ors_world, ors_vehicle)) \
	X(int32_t, ors_vehicle_copy_wheels, (ors_world, ors_vehicle, ors_wheel*, int32_t)) \
	X(int32_t, ors_vehicle_copy_damage, (ors_world, ors_vehicle, float*, int32_t))

/** Function table for the loaded simulation library. */
struct OPENROADSIM_API FOpenRoadAPI
{
#define OPENROAD_DECLARE_PTR(Ret, Name, Params) Ret (*Name) Params = nullptr;
	OPENROAD_FUNCTIONS(OPENROAD_DECLARE_PTR)
#undef OPENROAD_DECLARE_PTR

	/** True when every entry point resolved and the API version matches. */
	bool bLoaded = false;
	FString LoadError;

	/** Loads the library from the plugin directory (idempotent). */
	bool Load();

	/** Last simulation error as an FString. */
	FString LastError() const { return bLoaded ? FString(UTF8_TO_TCHAR(ors_last_error())) : LoadError; }
};

/** Global accessor; loads the library on first use. */
OPENROADSIM_API FOpenRoadAPI& OpenRoadAPI();
