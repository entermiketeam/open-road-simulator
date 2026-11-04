/*
 * Open Road Simulator — C ABI data types.
 *
 * Coordinate convention (simulation space): X forward, Y left, Z up,
 * right-handed, metres, kilograms, seconds, radians. Quaternions are
 * stored as {w, x, y, z}. Engines with other conventions (e.g. Unreal:
 * left-handed, centimetres) must convert; see the Unreal plugin's
 * OpenRoadConvert.h for a reference implementation.
 */
#ifndef OPENROAD_TYPES_H
#define OPENROAD_TYPES_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ORS_API_VERSION 1

typedef int32_t ors_world;   /* 0 = invalid */
typedef int32_t ors_vehicle; /* 0 = invalid */

/* Driver controls. All in 0..1 except steer (-1 = full right, +1 = full left). */
typedef struct ors_input {
    float throttle;
    float brake;
    float steer;
    float clutch;
    float handbrake;
} ors_input;

typedef struct ors_telemetry {
    float pos[3];        /* centre of mass */
    float rot[4];        /* body orientation, w x y z */
    float vel[3];
    float speed;         /* forward speed, m/s (negative when reversing) */
    float rpm;
    float redline_rpm;
    int32_t gear;        /* -1 reverse, 0 neutral, 1..n */
    int32_t num_gears;
    int32_t automatic;
    float throttle;      /* effective throttle after idle control / limiter */
    float brake;
    float clutch;        /* 0 engaged .. 1 disengaged */
    float steer_angle;   /* average front wheel angle, rad */
    float engine_torque; /* N·m */
    float engine_health; /* 0..1 */
    float engine_temp;   /* °C */
    float coolant;       /* 0..1 */
    float damage;        /* overall 0..1 */
    float lat_g;
    float long_g;
    int32_t abs_active;
    int32_t tcs_active;
    float odometer;      /* m */
} ors_telemetry;

typedef struct ors_wheel {
    float pos[3];        /* hub centre */
    float rot[4];        /* orientation including spin, w x y z; axle = local +Y */
    float radius;
    float width;
    float compression;   /* 0 = full droop .. 1 = full bump */
    float load;          /* N */
    float slip_ratio;
    float slip_angle;    /* rad */
    float spin;          /* rad/s */
    int32_t surface;     /* index into catalog "surfaces" */
    int32_t contact;
    int32_t flat;
    int32_t broken;
    float toe;           /* alignment error, rad */
    float camber;        /* alignment error, rad */
} ors_wheel;

typedef struct ors_terrain_info {
    int32_t nx;          /* vertex count along X */
    int32_t ny;          /* vertex count along Y */
    float cell;          /* metres between vertices */
    float origin_x;      /* world position of vertex (0,0) */
    float origin_y;
} ors_terrain_info;

#ifdef __cplusplus
}
#endif

#endif /* OPENROAD_TYPES_H */
