#include "Common/ClothRecords.hlsli"
#include "Common/HairColliderRecords.hlsli"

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
	uint colliderCount;
	uint driverCount;
	float particleRadius;
	uint batchLength;
	uint substeps;
	uint iterations;
	uint edgeBatchCount;
	uint tetherBatchCount;
	uint pinCount;
	float padding0;
	float padding1;
};

StructuredBuffer<ClothEdge> edges : register(t0);
StructuredBuffer<uint> batchEdges : register(t1);
StructuredBuffer<ClothTether> tethers : register(t2);
StructuredBuffer<HairCollider> colliders : register(t3);
StructuredBuffer<HairDriverWorld> drivers : register(t4);
StructuredBuffer<ClothPin> pins : register(t5);
StructuredBuffer<uint2> batchTable : register(t6);
StructuredBuffer<ClothClaimRecord> claimRecords : register(t7);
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
	claim.colliderOffset = 0u;
	claim.colliderCount = colliderCount;
	claim.driverOffset = 0u;
	claim.driverCount = driverCount;
	claim.substeps = substeps;
	claim.iterations = iterations;
	claim.padding0 = 0u;
	claim.gravity = float4(gravity, dtSub);
	claim.wind = float4(wind, dampingFactor);
	claim.radius = float4(particleRadius, 0.0, 0.0, 0.0);
	return claim;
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
	particle.previous = particle.position;
	particle.velocity = (particle.velocity + (a_claim.gravity.xyz + a_claim.wind.xyz * particle.windFactor) * step) * a_claim.wind.w;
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

void SolveEdgeItem(ClothClaimRecord a_claim, uint a_batchOffset, uint a_batchCount, uint a_item)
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
	const uint firstIndex = a_claim.particleOffset + edge.a;
	const uint secondIndex = a_claim.particleOffset + edge.b;
	const ClothParticle first = particles[firstIndex];
	const ClothParticle second = particles[secondIndex];
	if (!HairCollision::IsFiniteVector(first.position) || !HairCollision::IsFiniteVector(second.position) ||
		!HairCollision::IsFiniteVector(first.velocity) || !HairCollision::IsFiniteVector(second.velocity))
		return;
	const float firstWeight = max(first.inverseMass, 0.0);
	const float secondWeight = max(second.inverseMass, 0.0);
	if (!(firstWeight + secondWeight > 0.0))
		return;
	const float3 offset = second.position - first.position;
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
	particles[firstIndex].position = first.position - direction * (deltaLambda * firstWeight);
	particles[secondIndex].position = second.position + direction * (deltaLambda * secondWeight);
}

void SolveTetherItem(ClothClaimRecord a_claim, uint a_batchOffset, uint a_batchCount, uint a_item)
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
	const uint particleIndex = a_claim.particleOffset + tether.particle;
	const uint anchorIndex = a_claim.particleOffset + tether.anchor;
	const ClothParticle particle = particles[particleIndex];
	const ClothParticle anchor = particles[anchorIndex];
	if (!HairCollision::IsFiniteVector(particle.position) || !HairCollision::IsFiniteVector(anchor.position) ||
		!HairCollision::IsFiniteVector(particle.velocity) || !HairCollision::IsFiniteVector(anchor.velocity))
		return;
	const float particleWeight = max(particle.inverseMass, 0.0);
	const float anchorWeight = max(anchor.inverseMass, 0.0);
	if (!(particleWeight + anchorWeight > 0.0))
		return;
	const float3 offset = particle.position - anchor.position;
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
	particles[particleIndex].position = particle.position + particleCorrection;
	particles[anchorIndex].position = anchor.position + anchorCorrection;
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
	if (a_index >= a_claim.particleCount || a_claim.colliderCount == 0u)
		return;
	const uint particleIndex = a_claim.particleOffset + a_index;
	const float3 position = particles[particleIndex].position;
	if (!(particles[particleIndex].inverseMass > 0.0) || !HairCollision::IsFiniteVector(position) || !HairCollision::IsFiniteVector(particles[particleIndex].velocity))
		return;
	const uint exemptMask = particles[particleIndex].exemptMask;
	HairCollision::Contact best = HairCollision::NoContact();
	for (uint index = 0u; index < a_claim.colliderCount; ++index) {
		if (index < HairCollision::kMaximumExemptColliders && ((exemptMask >> index) & 1u) != 0u)
			continue;
		const HairCollider raw = colliders[a_claim.colliderOffset + index];
		if (raw.kind.y >= a_claim.driverCount)
			continue;
		const HairDriverWorld rawWorld = drivers[a_claim.driverOffset + raw.kind.y];
		const HairCollision::Transform world = HairCollision::LoadTransform(rawWorld.rotation, rawWorld.translation);
		if (!HairCollision::IsFiniteTransform(world))
			continue;
		HairCollision::MergeContact(best, LoadCollider(raw), world, position, a_claim.radius.x, (int)index);
	}
	if (best.depth > 0.0)
		particles[particleIndex].position = position + best.normal * best.depth;
}

groupshared ClothClaimRecord gClaim;

[numthreads(kClothGroupThreads, 1, 1)] void ClothSolveFrame(uint3 a_groupId : SV_GroupID, uint a_threadIndex : SV_GroupThreadID) {
	if (a_threadIndex == 0u)
		gClaim = claimRecords[a_groupId.x];
	GroupMemoryBarrierWithGroupSync();
	if (!(gClaim.gravity.w > 0.0))
		return;
	const uint thread = a_threadIndex;
	for (uint pinIndex = thread; pinIndex < gClaim.pinCount; pinIndex += kClothGroupThreads) {
		const ClothPin record = pins[gClaim.pinOffset + pinIndex];
		if (record.index >= gClaim.particleCount)
			continue;
		const uint particleIndex = gClaim.particleOffset + record.index;
		ClothParticle particle = particles[particleIndex];
		particle.position = record.target;
		particle.previous = record.target;
		particle.velocity = float3(0.0, 0.0, 0.0);
		particles[particleIndex] = particle;
	}
	DeviceMemoryBarrierWithGroupSync();
	for (uint substep = 0u; substep < gClaim.substeps; ++substep) {
		for (uint particleIndex = thread; particleIndex < gClaim.particleCount; particleIndex += kClothGroupThreads)
			PredictParticle(gClaim, particleIndex);
		DeviceMemoryBarrierWithGroupSync();
		for (uint edgeIndex = thread; edgeIndex < gClaim.edgeCount; edgeIndex += kClothGroupThreads)
			ResetEdgeLambda(gClaim, edgeIndex);
		DeviceMemoryBarrierWithGroupSync();
		for (uint iteration = 0u; iteration < gClaim.iterations; ++iteration) {
			for (uint edgeBatch = 0u; edgeBatch < gClaim.edgeBatchCount; ++edgeBatch) {
				const uint2 range = batchTable[gClaim.batchTableOffset + edgeBatch];
				for (uint item = thread; item < range.y; item += kClothGroupThreads)
					SolveEdgeItem(gClaim, range.x, range.y, item);
				DeviceMemoryBarrierWithGroupSync();
			}
			for (uint tetherBatch = 0u; tetherBatch < gClaim.tetherBatchCount; ++tetherBatch) {
				const uint2 range = batchTable[gClaim.batchTableOffset + gClaim.edgeBatchCount + tetherBatch];
				for (uint item = thread; item < range.y; item += kClothGroupThreads)
					SolveTetherItem(gClaim, range.x, range.y, item);
				DeviceMemoryBarrierWithGroupSync();
			}
			if (gClaim.colliderCount > 0u) {
				for (uint contactIndex = thread; contactIndex < gClaim.particleCount; contactIndex += kClothGroupThreads)
					SolveParticleContact(gClaim, contactIndex);
			}
			DeviceMemoryBarrierWithGroupSync();
		}
		for (uint velocityIndex = thread; velocityIndex < gClaim.particleCount; velocityIndex += kClothGroupThreads)
			IntegrateVelocity(gClaim, velocityIndex);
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
	SolveEdgeItem(LegacyClaim(), batchOffset, batchCount, a_id.x);
}

[numthreads(64, 1, 1)] void ClothSolveTethers(uint3 a_id : SV_DispatchThreadID) {
	SolveTetherItem(LegacyClaim(), batchOffset, batchCount, a_id.x);
}

	[numthreads(64, 1, 1)] void ClothVelocity(uint3 a_id : SV_DispatchThreadID)
{
	IntegrateVelocity(LegacyClaim(), a_id.x);
}

[numthreads(64, 1, 1)] void ClothContacts(uint3 a_id : SV_DispatchThreadID) {
	SolveParticleContact(LegacyClaim(), a_id.x);
}
