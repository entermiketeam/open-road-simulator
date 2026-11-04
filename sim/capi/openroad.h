/*
 * Open Road Simulator — C ABI.
 *
 * The simulation core is written in Go and built as a shared library
 * (libopenroad.dylib / libopenroad.so / openroad.dll). This header is the
 * complete public interface; it is plain C so any engine can load it.
 *
 * Threading: every function may be called from any thread; each world is
 * internally locked. Physics substeps run in parallel inside
 * ors_world_step (one goroutine per group of interacting vehicles).
 *
 * Memory: the caller owns all buffers it passes in. Strings returned by
 * functions documented "caller frees" must be released with
 * ors_free_string; other returned strings are owned by the library.
 *
 * Errors: functions returning int32_t return 1 on success, 0 on failure;
 * functions returning handles return 0 on failure. ors_last_error()
 * describes the most recent failure.
 */
#ifndef OPENROAD_H
#define OPENROAD_H

#include "openroad_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---- library ---- */
int32_t     ors_api_version(void);
const char* ors_last_error(void);      /* library-owned */
const char* ors_catalog_json(void);    /* vehicles, maps, surfaces, parts; library-owned */
void        ors_free_string(char* s);

/* ---- worlds ---- */
ors_world   ors_world_create(const char* map_name); /* "proving_ground" or "valley" */
void        ors_world_destroy(ors_world w);
void        ors_world_step(ors_world w, float dt);  /* real seconds since last frame */
int32_t     ors_world_set_option(ors_world w, const char* key, float value);
            /* keys: time_scale, paused, gravity (m/s², positive down), max_substeps */
const char* ors_world_props_json(ors_world w);      /* static props + spawns; library-owned */
int32_t     ors_world_terrain_info(ors_world w, ors_terrain_info* out);
int32_t     ors_world_copy_heights(ors_world w, float* out, int32_t count);   /* nx*ny, row-major (y major) */
int32_t     ors_world_copy_surfaces(ors_world w, uint8_t* out, int32_t count);/* (nx-1)*(ny-1) */
float       ors_world_ground_height(ors_world w, float x, float y);
double      ors_world_sim_time(ors_world w);

/* ---- vehicles ---- */
ors_vehicle ors_vehicle_spawn(ors_world w, const char* vehicle_id, const char* spawn_name);
ors_vehicle ors_vehicle_spawn_at(ors_world w, const char* vehicle_id, float x, float y, float z, float yaw);
int32_t     ors_vehicle_remove(ors_world w, ors_vehicle v);
int32_t     ors_vehicle_reset(ors_world w, ors_vehicle v, int32_t at_spawn); /* repairs */
int32_t     ors_vehicle_set_input(ors_world w, ors_vehicle v, const ors_input* in);
int32_t     ors_vehicle_shift(ors_world w, ors_vehicle v, int32_t delta);    /* +1 up / -1 down */
int32_t     ors_vehicle_set_option(ors_world w, ors_vehicle v, const char* key, float value);
            /* keys: abs, tcs, arcade_reverse, steer_assist, automatic, auto_clutch, diff_lock */
int32_t     ors_vehicle_get_telemetry(ors_world w, ors_vehicle v, ors_telemetry* out);
char*       ors_vehicle_info_json(ors_world w, ors_vehicle v); /* caller frees */

/* Soft-body render data. Node count and triangle topology never change
 * for a vehicle; positions and visibility do. */
int32_t     ors_vehicle_node_count(ors_world w, ors_vehicle v);
int32_t     ors_vehicle_copy_nodes(ors_world w, ors_vehicle v, float* xyz, int32_t max_nodes);
int32_t     ors_vehicle_tri_count(ors_world w, ors_vehicle v);
int32_t     ors_vehicle_copy_tris(ors_world w, ors_vehicle v, int32_t* idx3, uint8_t* material, int32_t max_tris);
int32_t     ors_vehicle_copy_tri_visibility(ors_world w, ors_vehicle v, uint8_t* visible, int32_t max_tris);

int32_t     ors_vehicle_wheel_count(ors_world w, ors_vehicle v);
int32_t     ors_vehicle_copy_wheels(ors_world w, ors_vehicle v, ors_wheel* out, int32_t max_wheels);
int32_t     ors_vehicle_copy_damage(ors_world w, ors_vehicle v, float* parts, int32_t max_parts);

#ifdef __cplusplus
}
#endif

#endif /* OPENROAD_H */
