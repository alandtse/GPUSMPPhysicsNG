#ifndef __HAIR_COLLIDER_RECORDS_DEPENDENCY_HLSL__
#define __HAIR_COLLIDER_RECORDS_DEPENDENCY_HLSL__

#include "Common/HairCollision.hlsli"

// The packed collider and driver records of GpuRigPacking.h (ColliderPacked, DriverWorld); keep them in step.

struct HairCollider
{
	float4 orientation;  // ellipsoid: its axes in the driver's frame
	float4 center;       // xyz = ellipsoid centre, or a point on the plane
	float4 halfExtents;  // xyz = ellipsoid half extents, w = capsule radius
	float4 segmentA;     // capsule end in the driver's frame
	float4 segmentB;     // capsule end in the driver's frame
	float4 normal;       // xyz = plane normal, w = penetration allowance
	uint4 kind;          // x = ColliderKind, y = driver slot
};

struct HairDriverWorld
{
	float4 rotation;
	float4 translation;
};

/** @brief Unpacks one collider, whose radius and penetration ride in the spare lanes of two of its vectors. */
HairCollision::Collider LoadCollider(HairCollider a_collider)
{
	HairCollision::Collider result;
	result.kind = (int)a_collider.kind.x;
	result.orientation = HairCollision::LoadQuat(a_collider.orientation);
	result.center = a_collider.center.xyz;
	result.halfExtents = a_collider.halfExtents.xyz;
	result.segmentA = a_collider.segmentA.xyz;
	result.segmentB = a_collider.segmentB.xyz;
	result.radius = a_collider.halfExtents.w;
	result.normal = a_collider.normal.xyz;
	result.penetration = a_collider.normal.w;
	return result;
}

#endif
