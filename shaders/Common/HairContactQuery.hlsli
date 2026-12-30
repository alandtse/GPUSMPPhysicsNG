#ifndef __HAIR_CONTACT_QUERY_DEPENDENCY_HLSL__
#define __HAIR_CONTACT_QUERY_DEPENDENCY_HLSL__

#include "Common/HairColliderRecords.hlsli"
#include "Common/HairCollision.hlsli"

struct HairTreeStatic
{
	uint4 range;    // x = first order slot, y = order count, z = kinematic parent bone slot
	uint4 contact;  // x = first collider slot, y = collider count, z = first driver slot, w = driver count
};

struct HairTreeInput
{
	float4 contact;  // z = contact skin, w = one past where the claim's ground starts in HairGround, or 0 for the plane collider itself
	uint4 surface;   // x = first surface record of the tree's claim this frame, y = how many, z = 1 when the rigid solver owns the tree, w = the claim's bone span
};

struct HairSurfaceMeta
{
	uint4 dimensions;  // w = face count
	uint4 base;        // x = first face, y = first node, z = node count, w = 1 when built from a per-vertex shape
	float4 contact;    // x = the surface margin, y = its contact penetration allowance, z = how far behind a one-sided face it holds a sphere, w = 1 when its vertices also collide
};

struct HairSurfaceTriangle
{
	float4 a;  // w = the source face index
	float4 b;
	float4 c;
	float4 normalArea;  // xyz = unit face normal, w = twice the area, 0 or less when the face is degenerate
};

struct HairBvhNode
{
	float3 low;
	uint skip;  // surface-relative index of the first node after this one's subtree
	float3 high;
	uint leaf;  // 0 for an internal node, else (first slot << 3) | count
};

StructuredBuffer<HairTreeStatic> HairTrees : register(t1);
StructuredBuffer<HairTreeInput> HairTreeInputs : register(t2);
StructuredBuffer<HairCollider> HairColliders : register(t6);
StructuredBuffer<HairDriverWorld> HairDrivers : register(t7);
StructuredBuffer<HairSurfaceMeta> HairSurfaces : register(t8);
StructuredBuffer<HairSurfaceTriangle> HairSurfaceTriangles : register(t9);
StructuredBuffer<HairBvhNode> HairSurfaceNodes : register(t10);
StructuredBuffer<HairSurfaceTriangle> HairWorldTriangles : register(t18);
StructuredBuffer<HairBvhNode> HairWorldNodes : register(t19);
StructuredBuffer<float> HairGround : register(t21);  // per claim a GroundHeights: x and y of the first height, the highest one, a spare, then the heights row by row

static const uint kNoTree = 0xFFFFFFFFu;              // mirrors kNoTree in GpuRigPacking.h
static const uint kNoTriangle = 0xFFFFFFFFu;          // no face has offered itself yet
static const uint kWorldContactDriver = 0xFFFFFFFFu;  // mirrors kWorldContactKey in Collision.h
static const uint kGroundSide = 17u;                  // mirrors kGroundSide in GroundHeights.h
static const float kGroundSpacing = 8.0f;             // mirrors kGroundSpacing in GroundHeights.h
static const uint kGroundHeader = 4u;                 // values before the first height
static const float kPruneSlack = 1.0e-3f;             // keeps a face tied with the best one inside the shrunken search box
static const uint kFarSearchNodeBudget = 256u;        // most BVH nodes the search past a one-sided surface's allowance visits

/** @brief How far a point is above the claim's ground, the port of GroundDistance in GroundHeights.cpp. */
float GroundDistance(uint a_ground, float3 a_point, out float3 a_outward)
{
	const uint first = a_ground - 1u;
	const float2 place = (a_point.xy - float2(HairGround[first], HairGround[first + 1u])) / kGroundSpacing;
	const float2 inside = clamp(place, 0.0f, (float)(kGroundSide - 1u));
	const uint2 cell = min((uint2)inside, kGroundSide - 2u);
	const float2 along = inside - (float2)cell;
	const uint corner = first + kGroundHeader + cell.y * kGroundSide + cell.x;
	const float2 low = float2(HairGround[corner], HairGround[corner + 1u]);
	const float2 high = float2(HairGround[corner + kGroundSide], HairGround[corner + kGroundSide + 1u]);
	const float nearHeight = lerp(low.x, low.y, along.x);
	const float farHeight = lerp(high.x, high.y, along.x);
	const float2 slope = float2(lerp(low.y - low.x, high.y - high.x, along.y), farHeight - nearHeight) / kGroundSpacing * (float2)(place == inside);
	a_outward = normalize(float3(-slope, 1.0f));
	return (a_point.z - lerp(nearHeight, farHeight, along.y)) * a_outward.z;
}

/**
 * @brief The deepest contact a sphere makes with a claim's colliders, the port of QueryColliders in Collision.cpp.
 * @details A collider whose driver is outside the claim's own driver range is skipped there exactly as the CPU
 *          skips one whose driver the frame did not supply, so a stale slot is never read as a live transform.
 * @param a_exemptMask The colliders to ignore, one bit per collider index as ComputeRestExemptions set them.
 * @param a_candidateMask The colliders worth testing, one bit per index below kMaximumExemptColliders; a collider past it is always tested.
 * @param a_ground The ground a plane collider stands for, as HairTreeInput's contact.w names it.
 */
HairCollision::Contact QueryColliders(HairTreeStatic a_tree, float3 a_point, float a_radius, uint a_exemptMask, uint a_candidateMask, uint a_ground)
{
	HairCollision::Contact best = HairCollision::NoContact();
	if (!HairCollision::IsFiniteVector(a_point) || !isfinite(a_radius))
		return best;
	uint colliderCount = a_tree.contact.y;
	uint driverFirst = a_tree.contact.z;
	uint driverCount = a_tree.contact.w;
	for (uint index = 0; index < colliderCount; ++index) {
		// A collider the sphere was authored inside is not a contact at all, or its spring would fight the clamp.
		if (index < HairCollision::kMaximumExemptColliders && ((a_exemptMask & (1u << index)) != 0u || (a_candidateMask & (1u << index)) == 0u))
			continue;
		HairCollider raw = HairColliders[a_tree.contact.x + index];
		if (raw.kind.y < driverFirst || raw.kind.y >= driverFirst + driverCount)
			continue;
		HairDriverWorld rawWorld = HairDrivers[raw.kind.y];
		HairCollision::Transform world = HairCollision::LoadTransform(rawWorld.rotation, rawWorld.translation);
		if (!HairCollision::IsFiniteTransform(world))
			continue;
		const float depthBefore = best.depth;
		if (a_ground != 0u && (int)raw.kind.x == HairCollision::kColliderPlane) {
			float3 outward;
			HairCollision::MergeDepth(best, a_radius - GroundDistance(a_ground, a_point, outward), outward, (int)index);
		} else {
			HairCollision::MergeContact(best, LoadCollider(raw), world, a_point, a_radius, (int)index);
		}
		if (best.depth > depthBefore) {
			best.driver = raw.kind.y + 1u;
			best.driverOther = 0u;
		}
	}
	return best;
}

/** @brief Whether a query box intersects a node's box on all three axes; touching counts. */
bool BoxOverlapsNode(HairBvhNode a_node, float3 a_low, float3 a_high)
{
	return all(a_high >= a_node.low) && all(a_low <= a_node.high);
}

/** @brief One node of the claim's surface hierarchy, or of the world's when a_world is set. */
HairBvhNode LoadBvhNode(bool a_world, uint a_index)
{
	if (a_world)
		return HairWorldNodes[a_index];
	return HairSurfaceNodes[a_index];
}

/** @brief One posed face of the claim's surface hierarchy, or of the world's when a_world is set. */
HairSurfaceTriangle LoadSurfaceTriangle(bool a_world, uint a_index)
{
	if (a_world)
		return HairWorldTriangles[a_index];
	return HairSurfaceTriangles[a_index];
}

/** @brief Whether a point's projection onto a face's plane lies inside the face. */
bool ProjectsOntoFace(HairSurfaceTriangle a_face, float3 a_point, float3 a_normal, float a_distance)
{
	float3 projected = a_point - a_normal * a_distance;
	float3 toA = a_face.a.xyz - projected;
	float3 toB = a_face.b.xyz - projected;
	float3 toC = a_face.c.xyz - projected;
	float areaA = length(cross(toB, toC));
	float areaB = length(cross(toC, toA));
	float areaC = length(cross(toA, toB));
	float twiceArea = a_face.normalArea.w;
	return !(areaA + areaB > twiceArea || areaB + areaC > twiceArea || areaC + areaA > twiceArea);
}

/**
 * @brief Folds one face's contact with the sphere into the deepest one a surface query has found.
 * @param a_id The face's source index; of two faces at the same depth the lower index wins, so the pick is stable.
 * @param a_nearestInFront The nearest one-sided face the sphere is in front of and out of reach of, as TriangleGrid::Query keeps it.
 */
void OfferSurfaceFace(HairSurfaceTriangle a_face, uint a_slot, uint a_id, float3 a_point, float a_reach, bool a_flipped,
	float a_allowance, float a_behind, inout HairCollision::Contact a_best, inout float a_bestRank, inout uint a_bestId, inout float a_nearestInFront)
{
	if (a_face.normalArea.w <= 0.0f)
		return;
	float3 normal = a_flipped ? -a_face.normalArea.xyz : a_face.normalArea.xyz;
	float distance = dot(a_point - a_face.a.xyz, normal);
	if (a_allowance > 0.0f) {
		if (distance >= a_reach) {
			if (distance < a_behind && distance < a_nearestInFront && ProjectsOntoFace(a_face, a_point, normal, distance))
				a_nearestInFront = distance;
			return;
		}
		if (distance < -a_behind)
			return;
	} else {
		if (distance < 0.0f) {
			distance = -distance;
			normal = -normal;
		}
		if (distance >= a_reach)
			return;
	}
	float depth = a_reach - distance;
	float rank = -abs(distance);
	if (rank < a_bestRank || (rank == a_bestRank && a_id >= a_bestId))
		return;
	if (!ProjectsOntoFace(a_face, a_point, normal, distance))
		return;
	a_best.depth = depth;
	a_best.normal = normal;
	a_best.driver = asuint(a_face.b.w);
	a_best.driverOther = asuint(a_face.c.w);
	a_best.face = a_slot + 1u;
	a_bestRank = rank;
	a_bestId = a_id;
}

/**
 * @brief The deepest contact a sphere makes with one posed surface, the port of TriangleGrid::Query in TriangleGrid.cpp, enumerating through a BVH.
 *        Only its second, deep search is capped by kFarSearchNodeBudget; TriangleGrid::Query and ProbeSpheres are not.
 * @param a_reach The sphere's radius plus the surface margin.
 * @param a_world Walk the world's hierarchy and triangles instead of the claim's.
 */
HairCollision::Contact QuerySurface(HairSurfaceMeta a_meta, float3 a_point, float a_reach, bool a_world)
{
	HairCollision::Contact best = HairCollision::NoContact();
	float penetration = a_meta.contact.y;
	bool flipped = penetration < 0.0f;
	float allowance = abs(penetration);
	// Only a one-sided face has an inside a sphere can be stuck in, so only it is searched again past its allowance.
	bool deep = penetration > 0.0f && a_meta.contact.z > 0.0f;
	uint bestId = kNoTriangle;
	float bestRank = -1.0e30f;
	for (uint turn = 0u; turn < (deep ? 2u : 1u) && bestId == kNoTriangle; ++turn) {
		float behind = turn == 0u ? allowance : allowance + a_meta.contact.z;
		float extent = max(a_reach, behind);
		float3 low = a_point - float3(extent, extent, extent);
		float3 high = a_point + float3(extent, extent, extent);
		// A sphere in front of the surface accepts no face and would walk the whole deep box; one behind a face accepts early and the box shrink ends its walk.
		uint budget = turn == 0u ? 0xFFFFFFFFu : kFarSearchNodeBudget;
		float nearestInFront = 1.0e30f;
		uint visited = 0u;
		uint node = 0u;
		while (node < a_meta.base.z && visited < budget) {
			visited = visited + 1u;
			HairBvhNode current = LoadBvhNode(a_world, a_meta.base.y + node);
			if (!BoxOverlapsNode(current, low, high)) {
				node = current.skip;
				continue;
			}
			if (current.leaf != 0u) {
				uint first = current.leaf >> 3;
				uint count = current.leaf & 7u;
				for (uint index = 0u; index < count; ++index) {
					HairSurfaceTriangle face = LoadSurfaceTriangle(a_world, a_meta.base.x + first + index);
					OfferSurfaceFace(face, a_world ? kNoTriangle : a_meta.base.x + first + index, asuint(face.a.w), a_point, a_reach, flipped, allowance, behind, best, bestRank, bestId, nearestInFront);
				}
				// A face can only replace the best one by lying no further from the point, and one behind the sphere only counts while no
				// nearer face has the sphere in front of it, so the search box shrinks to the nearer of the two.
				if (min(-bestRank, nearestInFront) < extent) {
					extent = min(-bestRank, nearestInFront) + kPruneSlack;
					low = a_point - float3(extent, extent, extent);
					high = a_point + float3(extent, extent, extent);
				}
				node = current.skip;
			} else {
				node = node + 1u;
			}
		}
		// A sphere with a nearer face in front of it is outside the mesh: the face found is the far side of a limb thinner than the deep reach.
		if (turn == 1u && bestId != kNoTriangle && nearestInFront < -bestRank) {
			best = HairCollision::NoContact();
			bestId = kNoTriangle;
		}
	}
	return best;
}

/**
 * @brief The deepest contact a sphere makes with the claim's colliders and posed surfaces, the port of
 *        the CPU contact query. A surface's contact index is the collider count plus its record's position.
 */
HairCollision::Contact QueryContacts(HairTreeStatic a_tree, uint4 a_surface, uint a_surfaceMask, uint a_colliderMask, float3 a_point, float a_radius, uint a_exemptMask,
	bool a_skipVertexSurfaces, bool a_world, uint a_ground)
{
	HairCollision::Contact best = QueryColliders(a_tree, a_point, a_radius, a_exemptMask, a_colliderMask, a_ground);
	if (!HairCollision::IsFiniteVector(a_point) || !isfinite(a_radius))
		return best;
	for (uint index = 0; index < a_surface.y; ++index) {
		if (index < HairCollision::kMaskedSurfaceLimit && (a_surfaceMask & (1u << index)) == 0u)
			continue;
		HairSurfaceMeta meta = HairSurfaces[a_surface.x + index];
		if (a_skipVertexSurfaces && meta.base.w != 0u)
			continue;
		HairCollision::Contact contact = QuerySurface(meta, a_point, a_radius + meta.contact.x, false);
		if (contact.depth > best.depth) {
			best = contact;
			best.collider = (int)(a_tree.contact.y + index);
		}
	}
	if (a_world && HairWorldNodeCount != 0u) {
		HairSurfaceMeta meta;
		meta.dimensions = uint4(0u, 0u, 0u, 0u);
		meta.base = uint4(0u, 0u, HairWorldNodeCount, 0u);
		meta.contact = float4(0.0f, HairWorldPenetration, 0.0f, 0.0f);
		HairCollision::Contact contact = QuerySurface(meta, a_point, a_radius, true);
		if (contact.depth > best.depth) {
			best = contact;
			best.collider = (int)(a_tree.contact.y + a_surface.y);
			best.driver = kWorldContactDriver;
			best.driverOther = 0u;
		}
	}
	return best;
}

#endif
