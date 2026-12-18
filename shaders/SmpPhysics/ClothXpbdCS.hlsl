#include "Common/ClothRecords.hlsli"
#include "Common/HairColliderRecords.hlsli"

// GPU counterpart of StepCloth's Colored mode: one dispatch per frame, with the edges of one colour batch solved in parallel.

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
RWStructuredBuffer<ClothParticle> particles : register(u0);
RWStructuredBuffer<float> lambdas : register(u1);

static const float kDirectionEpsilon = 1e-8;
static const uint kClothGroupThreads = 256u;

void PredictParticle(uint a_index)
{
	if (!(dtSub > 0.0))
		return;
	if (a_index >= particleCount)
		return;
	ClothParticle particle = particles[a_index];
	if (!(particle.inverseMass > 0.0))
		return;
	if (!HairCollision::IsFiniteVector(particle.position) || !HairCollision::IsFiniteVector(particle.velocity))
		return;
	particle.previous = particle.position;
	particle.velocity = (particle.velocity + (gravity + wind * particle.windFactor) * dtSub) * dampingFactor;
	particle.position += particle.velocity * dtSub;
	if (!HairCollision::IsFiniteVector(particle.position) || !HairCollision::IsFiniteVector(particle.velocity))
		return;
	particles[a_index] = particle;
}

void ResetEdgeLambda(uint a_index)
{
	if (a_index < edgeCount)
		lambdas[a_index] = 0.0;
}

void SolveEdgeItem(uint a_batchOffset, uint a_batchCount, uint a_item)
{
	if (!(dtSub > 0.0))
		return;
	if (a_item >= a_batchCount)
		return;
	const uint batchIndex = a_batchOffset + a_item;
	if (batchIndex >= batchLength)
		return;
	const uint index = batchEdges[batchIndex];
	if (index >= edgeCount)
		return;
	const ClothEdge edge = edges[index];
	if (edge.a >= particleCount || edge.b >= particleCount)
		return;
	const ClothParticle first = particles[edge.a];
	const ClothParticle second = particles[edge.b];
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
	const float alphaTilde = compliance > 0.0 ? compliance / (dtSub * dtSub) : 0.0;
	const float denominator = firstWeight + secondWeight + alphaTilde;
	if (!(denominator > 0.0))
		return;
	const float deltaLambda = (-(len - edge.restLength) - alphaTilde * lambdas[index]) / denominator;
	lambdas[index] += deltaLambda;
	const float3 direction = offset / len;
	particles[edge.a].position = first.position - direction * (deltaLambda * firstWeight);
	particles[edge.b].position = second.position + direction * (deltaLambda * secondWeight);
}

void SolveTetherItem(uint a_batchOffset, uint a_batchCount, uint a_item)
{
	if (a_item >= a_batchCount)
		return;
	const uint batchIndex = a_batchOffset + a_item;
	if (batchIndex >= batchLength)
		return;
	const uint index = batchEdges[batchIndex];
	if (index >= tetherCount)
		return;
	const ClothTether tether = tethers[index];
	if (tether.particle >= particleCount || tether.anchor >= particleCount)
		return;
	const ClothParticle particle = particles[tether.particle];
	const ClothParticle anchor = particles[tether.anchor];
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
	particles[tether.particle].position = particle.position + particleCorrection;
	particles[tether.anchor].position = anchor.position + anchorCorrection;
}

void IntegrateVelocity(uint a_index)
{
	if (!(dtSub > 0.0))
		return;
	if (a_index >= particleCount)
		return;
	ClothParticle particle = particles[a_index];
	if (!(particle.inverseMass > 0.0))
		return;
	if (!HairCollision::IsFiniteVector(particle.position) || !HairCollision::IsFiniteVector(particle.previous) ||
		!HairCollision::IsFiniteVector(particle.velocity))
		return;
	const float3 velocity = (particle.position - particle.previous) / dtSub;
	if (!HairCollision::IsFiniteVector(velocity))
		return;
	particle.velocity = velocity;
	particles[a_index] = particle;
}

void SolveParticleContact(uint a_index)
{
	if (a_index >= particleCount || colliderCount == 0u)
		return;
	const float3 position = particles[a_index].position;
	if (!(particles[a_index].inverseMass > 0.0) || !HairCollision::IsFiniteVector(position) || !HairCollision::IsFiniteVector(particles[a_index].velocity))
		return;
	HairCollision::Contact best = HairCollision::NoContact();
	for (uint index = 0u; index < colliderCount; ++index) {
		const HairCollider raw = colliders[index];
		if (raw.kind.y >= driverCount)
			continue;
		const HairDriverWorld rawWorld = drivers[raw.kind.y];
		const HairCollision::Transform world = HairCollision::LoadTransform(rawWorld.rotation, rawWorld.translation);
		if (!HairCollision::IsFiniteTransform(world))
			continue;
		HairCollision::MergeContact(best, LoadCollider(raw), world, position, particleRadius, (int)index);
	}
	if (best.depth > 0.0)
		particles[a_index].position = position + best.normal * best.depth;
}

[numthreads(kClothGroupThreads, 1, 1)] void ClothSolveFrame(uint3 a_groupId : SV_GroupID, uint a_threadIndex : SV_GroupThreadID) {
	if (!(dtSub > 0.0))
		return;
	const uint thread = a_threadIndex;
	for (uint pinIndex = thread; pinIndex < pinCount; pinIndex += kClothGroupThreads) {
		const ClothPin record = pins[pinIndex];
		if (record.index >= particleCount)
			continue;
		ClothParticle particle = particles[record.index];
		particle.position = record.target;
		particle.previous = record.target;
		particle.velocity = float3(0.0, 0.0, 0.0);
		particles[record.index] = particle;
	}
	DeviceMemoryBarrierWithGroupSync();
	for (uint substep = 0u; substep < substeps; ++substep) {
		for (uint particleIndex = thread; particleIndex < particleCount; particleIndex += kClothGroupThreads)
			PredictParticle(particleIndex);
		DeviceMemoryBarrierWithGroupSync();
		for (uint edgeIndex = thread; edgeIndex < edgeCount; edgeIndex += kClothGroupThreads)
			ResetEdgeLambda(edgeIndex);
		DeviceMemoryBarrierWithGroupSync();
		for (uint iteration = 0u; iteration < iterations; ++iteration) {
			for (uint edgeBatch = 0u; edgeBatch < edgeBatchCount; ++edgeBatch) {
				const uint2 range = batchTable[edgeBatch];
				for (uint item = thread; item < range.y; item += kClothGroupThreads)
					SolveEdgeItem(range.x, range.y, item);
				DeviceMemoryBarrierWithGroupSync();
			}
			for (uint tetherBatch = 0u; tetherBatch < tetherBatchCount; ++tetherBatch) {
				const uint2 range = batchTable[edgeBatchCount + tetherBatch];
				for (uint item = thread; item < range.y; item += kClothGroupThreads)
					SolveTetherItem(range.x, range.y, item);
				DeviceMemoryBarrierWithGroupSync();
			}
			if (colliderCount > 0u) {
				for (uint contactIndex = thread; contactIndex < particleCount; contactIndex += kClothGroupThreads)
					SolveParticleContact(contactIndex);
			}
			DeviceMemoryBarrierWithGroupSync();
		}
		for (uint velocityIndex = thread; velocityIndex < particleCount; velocityIndex += kClothGroupThreads)
			IntegrateVelocity(velocityIndex);
		DeviceMemoryBarrierWithGroupSync();
	}
}

	[numthreads(64, 1, 1)] void ClothPredict(uint3 a_id : SV_DispatchThreadID)
{
	PredictParticle(a_id.x);
}

[numthreads(64, 1, 1)] void ClothResetLambda(uint3 a_id : SV_DispatchThreadID) {
	ResetEdgeLambda(a_id.x);
}

	[numthreads(64, 1, 1)] void ClothSolveBatch(uint3 a_id : SV_DispatchThreadID)
{
	SolveEdgeItem(batchOffset, batchCount, a_id.x);
}

[numthreads(64, 1, 1)] void ClothSolveTethers(uint3 a_id : SV_DispatchThreadID) {
	SolveTetherItem(batchOffset, batchCount, a_id.x);
}

	[numthreads(64, 1, 1)] void ClothVelocity(uint3 a_id : SV_DispatchThreadID)
{
	IntegrateVelocity(a_id.x);
}

[numthreads(64, 1, 1)] void ClothContacts(uint3 a_id : SV_DispatchThreadID) {
	SolveParticleContact(a_id.x);
}
