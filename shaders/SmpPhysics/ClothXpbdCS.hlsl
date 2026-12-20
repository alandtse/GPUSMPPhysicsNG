#include "Common/ClothRecords.hlsli"
#include "Common/HairWind.hlsli"

groupshared ClothClaimRecord gClaim;
groupshared float3 gFrameCenter;
groupshared float3 gFrameShift;
groupshared float3 gFrameTurn;
static const uint kFreeListCapacity = 1024u;
groupshared uint gFreeList[kFreeListCapacity];
groupshared uint gFreeCount;
static const uint kCacheCapacity = 1664u;
groupshared float4 gCache[kCacheCapacity];
#define HairWorldNodeCount gClaim.worldNodeCount
#define HairWorldPenetration gClaim.radius.y
#include "Common/HairContactQuery.hlsli"

// GPU counterpart of StepCloth's Colored mode: one dispatch per frame, one thread group per cloth claim.

cbuffer ClothParams : register(b0)
{
	float3 gravity;
	float dtSub;
	float3 wind;
	float dampingFactor;
	uint particleCount;
	uint edgeCount;
	uint batchOffset;
	uint batchCount;
	uint tetherCount;
	float particleRadius;
	uint batchLength;
	uint substeps;
	uint iterations;
	uint edgeBatchCount;
	uint tetherBatchCount;
	uint pinCount;
	float windTime;
	float windFactor;
	float windArea;
	float windMass;
};

StructuredBuffer<ClothEdge> edges : register(t24);
StructuredBuffer<uint> batchEdges : register(t25);
StructuredBuffer<ClothTether> tethers : register(t26);
StructuredBuffer<ClothPin> pins : register(t27);
StructuredBuffer<uint2> batchTable : register(t28);
StructuredBuffer<ClothClaimRecord> claimRecords : register(t29);
RWStructuredBuffer<ClothParticle> particles : register(u0);
RWStructuredBuffer<float> lambdas : register(u1);

static const float kDirectionEpsilon = 1e-8;
static const uint kClothGroupThreads = 256u;

ClothClaimRecord LegacyClaim()
{
	ClothClaimRecord claim;
	claim.particleOffset = 0u;
	claim.particleCount = particleCount;
	claim.edgeOffset = 0u;
	claim.edgeCount = edgeCount;
	claim.batchEdgesOffset = 0u;
	claim.batchLength = batchLength;
	claim.tetherOffset = 0u;
	claim.tetherCount = tetherCount;
	claim.batchTableOffset = 0u;
	claim.edgeBatchCount = 0u;
	claim.tetherBatchCount = 0u;
	claim.pinOffset = 0u;
	claim.pinCount = pinCount;
	claim.treeSlot = 0xFFFFFFFFu;
	claim.worldNodeCount = 0u;
	claim.substeps = substeps;
	claim.iterations = iterations;
	claim.swingCount = 0u;
	claim.aeroOffset = 0u;
	claim.triangleCount = 0u;
	claim.gravity = float4(gravity, dtSub);
	claim.wind = float4(wind, dampingFactor);
	claim.radius = float4(particleRadius, 0.0, 0.0, 0.0);
	claim.body = float4(windTime, windFactor, windArea, windMass);
	return claim;
}

static const float kMaxAirAcceleration = 1500.0;

// Leaves in previous the acceleration air pressure gives a free particle; PredictParticle reads it back.
void AirParticle(ClothClaimRecord a_claim, uint a_index)
{
	if (a_index >= a_claim.particleCount)
		return;
	const uint particleIndex = a_claim.particleOffset + a_index;
	ClothParticle particle = particles[particleIndex];
	if (!(particle.inverseMass > 0.0))
		return;
	const uint block = a_claim.batchEdgesOffset + a_claim.aeroOffset;
	const uint offsets = block + a_claim.triangleCount * 3u;
	const uint list = offsets + a_claim.particleCount + 1u;
	const float3 air = a_claim.wind.xyz * a_claim.body.y;
	float3 acceleration = float3(0.0, 0.0, 0.0);
	const uint first = batchEdges[offsets + a_index];
	const uint last = batchEdges[offsets + a_index + 1u];
	for (uint entry = first; entry < last; ++entry) {
		const uint face = batchEdges[list + entry];
		const uint3 corner = uint3(batchEdges[block + face * 3u], batchEdges[block + face * 3u + 1u], batchEdges[block + face * 3u + 2u]);
		const ClothParticle a = particles[a_claim.particleOffset + corner.x];
		const ClothParticle b = particles[a_claim.particleOffset + corner.y];
		const ClothParticle c = particles[a_claim.particleOffset + corner.z];
		const float3 normal = cross(b.position - a.position, c.position - a.position);
		const float twiceArea = length(normal);
		if (!(twiceArea > 1e-8))
			continue;
		const float3 unit = normal / twiceArea;
		const float along = dot((a.velocity + b.velocity + c.velocity) / 3.0 - air, unit);
		acceleration -= unit * (a_claim.radius.z * (0.5 * twiceArea / 3.0) * along * abs(along));
	}
	const float magnitude = length(acceleration);
	if (!(magnitude <= kMaxAirAcceleration))
		acceleration = magnitude > 0.0 && isfinite(magnitude) ? acceleration * (kMaxAirAcceleration / magnitude) : float3(0.0, 0.0, 0.0);
	particles[particleIndex].previous = acceleration;
}

void PredictParticle(ClothClaimRecord a_claim, uint a_index)
{
	const float step = a_claim.gravity.w;
	if (!(step > 0.0))
		return;
	if (a_index >= a_claim.particleCount)
		return;
	const uint particleIndex = a_claim.particleOffset + a_index;
	ClothParticle particle = particles[particleIndex];
	if (!(particle.inverseMass > 0.0))
		return;
	if (!HairCollision::IsFiniteVector(particle.position) || !HairCollision::IsFiniteVector(particle.velocity))
		return;
	float3 acceleration = a_claim.gravity.xyz;
	if (a_claim.radius.z > 0.0)
		acceleration += particle.previous;
	particle.previous = particle.position;
	if (a_claim.body.w > 0.0) {
		const float3 force = HairWind::WindForce(a_claim.wind.xyz, a_claim.body.x, a_claim.body.z, a_claim.body.w,
			particle.windFactor * a_claim.body.y, float3(0.0, 0.0, 0.0), particle.position, particle.velocity);
		acceleration += force / a_claim.body.w;
	}
	particle.velocity = (particle.velocity + acceleration * step) * a_claim.wind.w;
	particle.position += particle.velocity * step;
	if (!HairCollision::IsFiniteVector(particle.position) || !HairCollision::IsFiniteVector(particle.velocity))
		return;
	particles[particleIndex] = particle;
}

void ResetEdgeLambda(ClothClaimRecord a_claim, uint a_index)
{
	if (a_index < a_claim.edgeCount)
		lambdas[a_claim.edgeOffset + a_index] = 0.0;
}

void SolveBarrier(bool a_cached)
{
	if (a_cached)
		GroupMemoryBarrierWithGroupSync();
	else
		DeviceMemoryBarrierWithGroupSync();
}

// A particle as the constraint solves see it. Cached, the weight is -1 for a particle whose velocity is not finite.
bool LoadSolveParticle(ClothClaimRecord a_claim, bool a_cached, uint a_index, out float3 a_position, out float a_weight)
{
	if (a_cached) {
		const float4 cached = gCache[a_index];
		a_position = cached.xyz;
		a_weight = cached.w;
		return cached.w >= 0.0 && HairCollision::IsFiniteVector(cached.xyz);
	}
	const ClothParticle particle = particles[a_claim.particleOffset + a_index];
	a_position = particle.position;
	a_weight = max(particle.inverseMass, 0.0);
	return HairCollision::IsFiniteVector(particle.position) && HairCollision::IsFiniteVector(particle.velocity);
}

void StoreSolvePosition(ClothClaimRecord a_claim, bool a_cached, uint a_index, float3 a_position)
{
	if (a_cached)
		gCache[a_index].xyz = a_position;
	else
		particles[a_claim.particleOffset + a_index].position = a_position;
}

void SolveEdgeItem(ClothClaimRecord a_claim, bool a_cached, uint a_batchOffset, uint a_batchCount, uint a_item)
{
	const float step = a_claim.gravity.w;
	if (!(step > 0.0))
		return;
	if (a_item >= a_batchCount)
		return;
	const uint batchIndex = a_batchOffset + a_item;
	if (batchIndex >= a_claim.batchLength)
		return;
	const uint index = batchEdges[a_claim.batchEdgesOffset + batchIndex];
	if (index >= a_claim.edgeCount)
		return;
	const uint edgeIndex = a_claim.edgeOffset + index;
	const ClothEdge edge = edges[edgeIndex];
	if (edge.a >= a_claim.particleCount || edge.b >= a_claim.particleCount)
		return;
	float3 firstPosition;
	float firstWeight;
	float3 secondPosition;
	float secondWeight;
	if (!LoadSolveParticle(a_claim, a_cached, edge.a, firstPosition, firstWeight) || !LoadSolveParticle(a_claim, a_cached, edge.b, secondPosition, secondWeight))
		return;
	if (!(firstWeight + secondWeight > 0.0))
		return;
	const float3 offset = secondPosition - firstPosition;
	const float len = length(offset);
	if (!(len > kDirectionEpsilon))
		return;
	const float compliance = max(edge.compliance, 0.0);
	const float alphaTilde = compliance > 0.0 ? compliance / (step * step) : 0.0;
	const float denominator = firstWeight + secondWeight + alphaTilde;
	if (!(denominator > 0.0))
		return;
	const float deltaLambda = (-(len - edge.restLength) - alphaTilde * lambdas[edgeIndex]) / denominator;
	lambdas[edgeIndex] += deltaLambda;
	const float3 direction = offset / len;
	StoreSolvePosition(a_claim, a_cached, edge.a, firstPosition - direction * (deltaLambda * firstWeight));
	StoreSolvePosition(a_claim, a_cached, edge.b, secondPosition + direction * (deltaLambda * secondWeight));
}

void SolveTetherItem(ClothClaimRecord a_claim, bool a_cached, uint a_batchOffset, uint a_batchCount, uint a_item)
{
	if (a_item >= a_batchCount)
		return;
	const uint batchIndex = a_batchOffset + a_item;
	if (batchIndex >= a_claim.batchLength)
		return;
	const uint index = batchEdges[a_claim.batchEdgesOffset + batchIndex];
	if (index >= a_claim.tetherCount)
		return;
	const ClothTether tether = tethers[a_claim.tetherOffset + index];
	if (tether.particle >= a_claim.particleCount || tether.anchor >= a_claim.particleCount)
		return;
	float3 particlePosition;
	float particleWeight;
	float3 anchorPosition;
	float anchorWeight;
	if (!LoadSolveParticle(a_claim, a_cached, tether.particle, particlePosition, particleWeight) || !LoadSolveParticle(a_claim, a_cached, tether.anchor, anchorPosition, anchorWeight))
		return;
	if (!(particleWeight + anchorWeight > 0.0))
		return;
	const float3 offset = particlePosition - anchorPosition;
	const float len = length(offset);
	if (!(len > kDirectionEpsilon) || !(len > tether.maxLength))
		return;
	const float denominator = particleWeight + anchorWeight;
	const float lambda = -(len - tether.maxLength) / denominator;
	const float3 direction = offset / len;
	const float3 particleCorrection = direction * (lambda * particleWeight);
	const float3 anchorCorrection = direction * (-lambda * anchorWeight);
	if (!HairCollision::IsFiniteVector(particleCorrection) || !HairCollision::IsFiniteVector(anchorCorrection))
		return;
	StoreSolvePosition(a_claim, a_cached, tether.particle, particlePosition + particleCorrection);
	StoreSolvePosition(a_claim, a_cached, tether.anchor, anchorPosition + anchorCorrection);
}

void IntegrateVelocity(ClothClaimRecord a_claim, uint a_index)
{
	const float step = a_claim.gravity.w;
	if (!(step > 0.0))
		return;
	if (a_index >= a_claim.particleCount)
		return;
	const uint particleIndex = a_claim.particleOffset + a_index;
	ClothParticle particle = particles[particleIndex];
	if (!(particle.inverseMass > 0.0))
		return;
	if (!HairCollision::IsFiniteVector(particle.position) || !HairCollision::IsFiniteVector(particle.previous) ||
		!HairCollision::IsFiniteVector(particle.velocity))
		return;
	const float3 velocity = (particle.position - particle.previous) / step;
	if (!HairCollision::IsFiniteVector(velocity))
		return;
	particle.velocity = velocity;
	particles[particleIndex] = particle;
}

void SolveParticleContact(ClothClaimRecord a_claim, uint a_index)
{
	if (a_index >= a_claim.particleCount || a_claim.treeSlot == kNoTree)
		return;
	const uint particleIndex = a_claim.particleOffset + a_index;
	const float3 position = particles[particleIndex].position;
	if (!(particles[particleIndex].inverseMass > 0.0) || !HairCollision::IsFiniteVector(position) || !HairCollision::IsFiniteVector(particles[particleIndex].velocity))
		return;
	const HairTreeStatic tree = HairTrees[a_claim.treeSlot];
	const HairTreeInput input = HairTreeInputs[a_claim.treeSlot];
	const HairCollision::Contact best = QueryContacts(tree, input.surface, 0xFFFFFFFFu, 0xFFFFFFFFu, position,
		a_claim.radius.x + input.contact.z, particles[particleIndex].exemptMask, false, true);
	if (best.depth > 0.0)
		particles[particleIndex].position = position + best.normal * best.depth;
}

[numthreads(kClothGroupThreads, 1, 1)] void ClothSolveFrame(uint3 a_groupId : SV_GroupID, uint a_threadIndex : SV_GroupThreadID) {
	if (a_threadIndex == 0u)
		gClaim = claimRecords[a_groupId.x];
	GroupMemoryBarrierWithGroupSync();
	if (!(gClaim.gravity.w > 0.0))
		return;
	const uint thread = a_threadIndex;
	if (thread == 0u) {
		gFrameCenter = float3(0.0, 0.0, 0.0);
		gFrameShift = float3(0.0, 0.0, 0.0);
		gFrameTurn = float3(0.0, 0.0, 0.0);
		gFreeCount = 0u;
		if (gClaim.radius.w > 0.0 && gClaim.pinCount > 0u) {
			float3 centerSum = float3(0.0, 0.0, 0.0);
			float3 shiftSum = float3(0.0, 0.0, 0.0);
			uint counted = 0u;
			for (uint sumIndex = 0u; sumIndex < gClaim.pinCount; ++sumIndex) {
				const ClothPin record = pins[gClaim.pinOffset + sumIndex];
				if (record.index >= gClaim.particleCount)
					continue;
				const float3 from = particles[gClaim.particleOffset + record.index].position;
				if (!HairCollision::IsFiniteVector(from) || !HairCollision::IsFiniteVector(record.target))
					continue;
				centerSum += from;
				shiftSum += record.target - from;
				++counted;
			}
			if (counted > 0u) {
				const float3 center = centerSum / (float)counted;
				const float3 shift = shiftSum / (float)counted;
				if (length(shift) <= kClothPinTeleportDistance) {
					float3 moment = float3(0.0, 0.0, 0.0);
					float3x3 inertia = float3x3(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
					for (uint momentIndex = 0u; momentIndex < gClaim.pinCount; ++momentIndex) {
						const ClothPin record = pins[gClaim.pinOffset + momentIndex];
						if (record.index >= gClaim.particleCount)
							continue;
						const float3 from = particles[gClaim.particleOffset + record.index].position;
						if (!HairCollision::IsFiniteVector(from) || !HairCollision::IsFiniteVector(record.target))
							continue;
						const float3 arm = from - center;
						moment += cross(arm, record.target - from - shift);
						inertia += dot(arm, arm) * float3x3(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0) - float3x3(arm.x * arm, arm.y * arm, arm.z * arm);
					}
					const float ridge = 1.0e-3 * (inertia[0][0] + inertia[1][1] + inertia[2][2]) + 1.0e-6;
					inertia[0][0] += ridge;
					inertia[1][1] += ridge;
					inertia[2][2] += ridge;
					const float3 cofactor0 = float3(inertia[1][1] * inertia[2][2] - inertia[1][2] * inertia[2][1], inertia[0][2] * inertia[2][1] - inertia[0][1] * inertia[2][2], inertia[0][1] * inertia[1][2] - inertia[0][2] * inertia[1][1]);
					const float3 cofactor1 = float3(inertia[1][2] * inertia[2][0] - inertia[1][0] * inertia[2][2], inertia[0][0] * inertia[2][2] - inertia[0][2] * inertia[2][0], inertia[0][2] * inertia[1][0] - inertia[0][0] * inertia[1][2]);
					const float3 cofactor2 = float3(inertia[1][0] * inertia[2][1] - inertia[1][1] * inertia[2][0], inertia[0][1] * inertia[2][0] - inertia[0][0] * inertia[2][1], inertia[0][0] * inertia[1][1] - inertia[0][1] * inertia[1][0]);
					const float determinant = inertia[0][0] * cofactor0.x + inertia[0][1] * cofactor1.x + inertia[0][2] * cofactor2.x;
					gFrameCenter = center;
					const float gravityLength = length(gClaim.gravity.xyz);
					gFrameShift = gravityLength > 0.0 ? shift - gClaim.gravity.xyz * (dot(shift, gClaim.gravity.xyz) / (gravityLength * gravityLength)) : shift;
					if (determinant > 1.0e-9)
						gFrameTurn = float3(dot(cofactor0, moment), dot(cofactor1, moment), dot(cofactor2, moment)) / determinant;
				}
			}
		}
	}
	GroupMemoryBarrierWithGroupSync();
	for (uint listIndex = thread; listIndex < gClaim.particleCount; listIndex += kClothGroupThreads) {
		if (particles[gClaim.particleOffset + listIndex].inverseMass > 0.0) {
			uint slot;
			InterlockedAdd(gFreeCount, 1u, slot);
			if (slot < kFreeListCapacity)
				gFreeList[slot] = listIndex;
		}
	}
	GroupMemoryBarrierWithGroupSync();
	const bool freeListed = gFreeCount <= kFreeListCapacity;
	const uint freeLoopCount = freeListed ? gFreeCount : gClaim.particleCount;
	const bool cached = gClaim.particleCount <= kCacheCapacity && gClaim.swingCount == 0u;
	for (uint freeIndex = thread; freeIndex < gClaim.particleCount; freeIndex += kClothGroupThreads) {
		const uint freeParticle = gClaim.particleOffset + freeIndex;
		const float3 freePosition = particles[freeParticle].position;
		if (particles[freeParticle].inverseMass > 0.0 && HairCollision::IsFiniteVector(freePosition))
			particles[freeParticle].position = freePosition + (gFrameShift + cross(gFrameTurn, freePosition - gFrameCenter)) * gClaim.radius.w;
	}
	for (uint pinIndex = thread; pinIndex < gClaim.pinCount; pinIndex += kClothGroupThreads) {
		const ClothPin record = pins[gClaim.pinOffset + pinIndex];
		if (record.index >= gClaim.particleCount)
			continue;
		const uint particleIndex = gClaim.particleOffset + record.index;
		ClothParticle particle = particles[particleIndex];
		if (!HairCollision::IsFiniteVector(particle.position) || length(record.target - particle.position) > kClothPinTeleportDistance)
			particle.position = record.target;
		particle.previous = particle.position;
		particle.velocity = float3(0.0, 0.0, 0.0);
		particles[particleIndex] = particle;
	}
	DeviceMemoryBarrierWithGroupSync();
	for (uint substep = 0u; substep < gClaim.substeps; ++substep) {
		const float pinBlend = (float)(substep + 1u) / (float)gClaim.substeps;
		for (uint movingPin = thread; movingPin < gClaim.pinCount; movingPin += kClothGroupThreads) {
			const ClothPin record = pins[gClaim.pinOffset + movingPin];
			if (record.index >= gClaim.particleCount)
				continue;
			const uint particleIndex = gClaim.particleOffset + record.index;
			particles[particleIndex].position = lerp(particles[particleIndex].previous, record.target, pinBlend);
		}
		DeviceMemoryBarrierWithGroupSync();
		if (gClaim.radius.z > 0.0) {
			for (uint airIndex = thread; airIndex < freeLoopCount; airIndex += kClothGroupThreads)
				AirParticle(gClaim, freeListed ? gFreeList[airIndex] : airIndex);
			DeviceMemoryBarrierWithGroupSync();
		}
		for (uint predictIndex = thread; predictIndex < freeLoopCount; predictIndex += kClothGroupThreads)
			PredictParticle(gClaim, freeListed ? gFreeList[predictIndex] : predictIndex);
		DeviceMemoryBarrierWithGroupSync();
		for (uint edgeIndex = thread; edgeIndex < gClaim.edgeCount; edgeIndex += kClothGroupThreads)
			ResetEdgeLambda(gClaim, edgeIndex);
		DeviceMemoryBarrierWithGroupSync();
		if (cached) {
			for (uint cacheIndex = thread; cacheIndex < gClaim.particleCount; cacheIndex += kClothGroupThreads) {
				const ClothParticle cachedParticle = particles[gClaim.particleOffset + cacheIndex];
				gCache[cacheIndex] = float4(cachedParticle.position, HairCollision::IsFiniteVector(cachedParticle.velocity) ? max(cachedParticle.inverseMass, 0.0) : -1.0);
			}
			GroupMemoryBarrierWithGroupSync();
		}
		for (uint iteration = 0u; iteration < gClaim.iterations; ++iteration) {
			for (uint edgeBatch = 0u; edgeBatch < gClaim.edgeBatchCount; ++edgeBatch) {
				const uint2 range = batchTable[gClaim.batchTableOffset + edgeBatch];
				if (range.y == 0u)
					continue;
				for (uint item = thread; item < range.y; item += kClothGroupThreads)
					SolveEdgeItem(gClaim, cached, range.x, range.y, item);
				SolveBarrier(cached);
			}
			for (uint tetherBatch = 0u; tetherBatch < gClaim.tetherBatchCount; ++tetherBatch) {
				const uint2 range = batchTable[gClaim.batchTableOffset + gClaim.edgeBatchCount + tetherBatch];
				if (range.y == 0u)
					continue;
				for (uint item = thread; item < range.y; item += kClothGroupThreads)
					SolveTetherItem(gClaim, cached, range.x, range.y, item);
				SolveBarrier(cached);
			}
			if (gClaim.swingCount > 0u) {
				for (uint swingIndex = thread; swingIndex < gClaim.swingCount; swingIndex += kClothGroupThreads) {
					const ClothPin swing = pins[gClaim.pinOffset + gClaim.pinCount + swingIndex];
					if (swing.index >= gClaim.particleCount)
						continue;
					const uint swingParticle = gClaim.particleOffset + swing.index;
					const float3 swingPosition = particles[swingParticle].position;
					const float3 swingOffset = swingPosition - swing.target;
					const float swingDistance = length(swingOffset);
					if (particles[swingParticle].inverseMass > 0.0 && HairCollision::IsFiniteVector(swingPosition) && swingDistance > swing.radius && swingDistance > 0.0)
						particles[swingParticle].position = swing.target + swingOffset * (swing.radius / swingDistance);
				}
				DeviceMemoryBarrierWithGroupSync();
			}
		}
		if (cached && gClaim.iterations > 0u) {
			for (uint backIndex = thread; backIndex < freeLoopCount; backIndex += kClothGroupThreads) {
				const uint backParticle = freeListed ? gFreeList[backIndex] : backIndex;
				particles[gClaim.particleOffset + backParticle].position = gCache[backParticle].xyz;
			}
			DeviceMemoryBarrierWithGroupSync();
		}
		if (gClaim.treeSlot != kNoTree && gClaim.iterations > 0u) {
			for (uint contactIndex = thread; contactIndex < freeLoopCount; contactIndex += kClothGroupThreads)
				SolveParticleContact(gClaim, freeListed ? gFreeList[contactIndex] : contactIndex);
			DeviceMemoryBarrierWithGroupSync();
		}
		for (uint velocityIndex = thread; velocityIndex < freeLoopCount; velocityIndex += kClothGroupThreads)
			IntegrateVelocity(gClaim, freeListed ? gFreeList[velocityIndex] : velocityIndex);
		DeviceMemoryBarrierWithGroupSync();
	}
}

	[numthreads(64, 1, 1)] void ClothPredict(uint3 a_id : SV_DispatchThreadID)
{
	PredictParticle(LegacyClaim(), a_id.x);
}

[numthreads(64, 1, 1)] void ClothResetLambda(uint3 a_id : SV_DispatchThreadID) {
	ResetEdgeLambda(LegacyClaim(), a_id.x);
}

	[numthreads(64, 1, 1)] void ClothSolveBatch(uint3 a_id : SV_DispatchThreadID)
{
	SolveEdgeItem(LegacyClaim(), false, batchOffset, batchCount, a_id.x);
}

[numthreads(64, 1, 1)] void ClothSolveTethers(uint3 a_id : SV_DispatchThreadID) {
	SolveTetherItem(LegacyClaim(), false, batchOffset, batchCount, a_id.x);
}

	[numthreads(64, 1, 1)] void ClothVelocity(uint3 a_id : SV_DispatchThreadID)
{
	IntegrateVelocity(LegacyClaim(), a_id.x);
}
