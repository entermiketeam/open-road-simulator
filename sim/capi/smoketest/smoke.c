/* C smoke test for the Open Road C ABI: drives a car, crashes it into a
 * wall, and checks telemetry, soft-body data, wheels and damage. This is
 * exactly how a game engine talks to the simulation. Exit code 0 = pass. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "openroad.h"

#define CHECK(cond, msg) do { if (!(cond)) { fprintf(stderr, "FAIL: %s (%s)\n", msg, ors_last_error()); return 1; } } while (0)

int main(void) {
    CHECK(ors_api_version() == ORS_API_VERSION, "api version");
    const char* cat = ors_catalog_json();
    CHECK(cat && strstr(cat, "\"sedan\"") && strstr(cat, "\"valley\""), "catalog json");

    ors_world w = ors_world_create("proving_ground");
    CHECK(w != 0, "create world");
    CHECK(ors_world_create("atlantis") == 0, "unknown map must fail");
    printf("error message for bad map: %s\n", ors_last_error());

    ors_terrain_info ti;
    CHECK(ors_world_terrain_info(w, &ti), "terrain info");
    float* heights = malloc(sizeof(float) * ti.nx * ti.ny);
    CHECK(ors_world_copy_heights(w, heights, ti.nx * ti.ny), "copy heights");
    free(heights);
    CHECK(strstr(ors_world_props_json(w), "\"wall\"") != NULL, "props json");

    ors_vehicle v = ors_vehicle_spawn_at(w, "sedan", 40.f, 20.f, 0.f, 0.f);
    CHECK(v != 0, "spawn");
    char* info = ors_vehicle_info_json(w, v);
    CHECK(info && strstr(info, "Meridian"), "vehicle info");
    ors_free_string(info);

    /* Settle, then drive full throttle towards the crash wall at x=109. */
    for (int i = 0; i < 60; i++) ors_world_step(w, 1.0f / 60.0f);
    ors_input in = {0};
    in.throttle = 1.0f;
    CHECK(ors_vehicle_set_input(w, v, &in), "set input");

    ors_telemetry t;
    float maxSpeed = 0;
    for (int i = 0; i < 600; i++) { /* 10 s at 60 fps */
        ors_world_step(w, 1.0f / 60.0f);
        CHECK(ors_vehicle_get_telemetry(w, v, &t), "telemetry");
        if (t.speed > maxSpeed) maxSpeed = t.speed;
    }
    printf("max speed before impact: %.1f km/h, final gear %d, rpm %.0f\n", maxSpeed * 3.6f, t.gear, t.rpm);
    CHECK(maxSpeed > 12.0f, "car accelerated");
    CHECK(t.pos[0] < 112.0f, "car stopped by the wall");

    int nn = ors_vehicle_node_count(w, v), nt = ors_vehicle_tri_count(w, v);
    float* nodes = malloc(sizeof(float) * 3 * nn);
    int32_t* tris = malloc(sizeof(int32_t) * 3 * nt);
    uint8_t* mats = malloc(nt), *vis = malloc(nt);
    CHECK(ors_vehicle_copy_nodes(w, v, nodes, nn) == nn, "copy nodes");
    CHECK(ors_vehicle_copy_tris(w, v, tris, mats, nt) == nt, "copy tris");
    CHECK(ors_vehicle_copy_tri_visibility(w, v, vis, nt) == nt, "visibility");
    for (int i = 0; i < 3 * nt; i++) CHECK(tris[i] >= 0 && tris[i] < nn, "tri index range");
    for (int i = 0; i < 3 * nn; i++) CHECK(isfinite(nodes[i]), "finite nodes");
    printf("soft body: %d nodes, %d triangles\n", nn, nt);

    ors_wheel wheels[8];
    int nw = ors_vehicle_copy_wheels(w, v, wheels, 8);
    CHECK(nw == 4, "4 wheels");
    for (int i = 0; i < nw; i++)
        printf("wheel %d: load %.0f N, compression %.2f, toe %+.2f°\n", i, wheels[i].load,
               wheels[i].compression, wheels[i].toe * 57.2958f);

    float parts[32];
    int np = ors_vehicle_copy_damage(w, v, parts, 32);
    CHECK(np >= 10, "damage parts");
    printf("overall damage %.0f%%, front bumper %.0f%%, engine health %.0f%%\n",
           t.damage * 100, parts[1] * 100, t.engine_health * 100);
    CHECK(t.damage > 0.02f, "crash produced damage");

    CHECK(ors_vehicle_set_option(w, v, "abs", 0), "set option");
    CHECK(ors_vehicle_set_option(w, v, "warp_drive", 1) == 0, "unknown option must fail");
    CHECK(ors_vehicle_reset(w, v, 1), "reset");
    ors_world_step(w, 0.1f);
    CHECK(ors_vehicle_get_telemetry(w, v, &t) && t.damage < 0.01f, "reset repairs");
    CHECK(ors_vehicle_remove(w, v), "remove");
    CHECK(ors_vehicle_get_telemetry(w, v, &t) == 0, "removed vehicle invalid");
    ors_world_destroy(w);
    free(nodes); free(tris); free(mats); free(vis);
    printf("C ABI smoke test PASSED\n");
    return 0;
}
