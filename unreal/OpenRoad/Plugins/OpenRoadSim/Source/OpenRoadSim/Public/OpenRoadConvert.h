// Coordinate conversion between the Go simulation and Unreal.
//
//   Simulation: X forward, Y left,  Z up, right-handed, metres.
//   Unreal:     X forward, Y right, Z up, left-handed,  centimetres.
//
// The two frames differ by a mirror of the Y axis (and a scale). A mirror
// maps a rotation quaternion (w, x, y, z) to (w, -x, y, -z) and reverses
// triangle winding.
#pragma once

#include "CoreMinimal.h"
#include "openroad_types.h"

namespace OpenRoad
{
	constexpr float MetersToCm = 100.f;

	inline FVector ToUE(float X, float Y, float Z) { return FVector(X, -Y, Z) * MetersToCm; }
	inline FVector ToUE(const float P[3]) { return ToUE(P[0], P[1], P[2]); }
	inline FQuat ToUEQuat(const float Q[4]) { return FQuat(-Q[1], Q[2], -Q[3], Q[0]); } // FQuat(X, Y, Z, W)

	inline void ToSim(const FVector& V, float& X, float& Y, float& Z)
	{
		X = V.X / MetersToCm;
		Y = -V.Y / MetersToCm;
		Z = V.Z / MetersToCm;
	}

	/** Unreal yaw (degrees, clockwise from above) to simulation yaw (radians, counter-clockwise). */
	inline float YawToSim(float UEYawDegrees) { return -FMath::DegreesToRadians(UEYawDegrees); }
	inline float YawToUE(float SimYaw) { return -FMath::RadiansToDegrees(SimYaw); }

	/** Simulation triangles are wound counter-clockwise seen from outside
	 *  (right-handed). After the Y mirror the same index order would face
	 *  inwards, so indices are emitted as (A, C, B). The console variable
	 *  ors.FlipWinding inverts this if a platform's convention differs. */
	OPENROADSIM_API bool FlipWinding();
}
