#include "Common/HairColliderRecords.hlsli"

// GPU counterpart of StepCloth's Colored mode: one dispatch per stage, with the edges of one colour batch solved in parallel.
// The record layouts mirror ClothXpbdGpu.h; keep the two in step.

struct ClothParticle
{
	float3 position;
	float inverseMass;
	float3 previous;
	float windFactor;
	float3 velocity;
	float padding;
};

struct ClothEdge
{
	uint a;
	uint b;
	float restLength;
	float compliance;
};

struct ClothTether
{
	uint particle;
	uint anchor;
	float maxLength;
	float padding;
};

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
	float padding0;
	float padding1;
	float padding2;
};

StructuredBuffer<ClothEdge> edges : register(t0);
StructuredBuffer<uint> batchEdges : register(t1);
StructuredBuffer<ClothTether> tethers : register(t2);
StructuredBuffer<HairCollider> colliders : register(t3);
StructuredBuffer<HairDriverWorld> drivers : register(t4);
RWStructuredBuffer<ClothParticle> particles : register(u0);
RWStructuredBuffer<float> lambdas : register(u1);

static const float kDirectionEpsilon = 1e-8;

[numthreads(64, 1, 1)] void ClothPredict(uint3 a_id : SV_DispatchThreadID) {
	if (!(dtSub > 0.0))
		return;
	if (a_id.x >= particleCount)
		return;
	ClothParticle particle = particles[a_id.x];
	if (!(particle.inverseMass > 0.0))
		return;
	if (!HairCollision::IsFiniteVector(particle.position) || !HairCollision::IsFiniteVector(particle.velocity))
		return;
	particle.previous = particle.position;
	particle.velocity = (particle.velocity + (gravity + wind * particle.windFactor) * dtSub) * dampingFactor;
	particle.position += particle.velocity * dtSub;
	if (!HairCollision::IsFiniteVector(particle.position) || !HairCollision::IsFiniteVector(particle.velocity))
		return;
	particles[a_id.x] = particle;
}

[numthreads(64, 1, 1)] void ClothResetLambda(uint3 a_id : SV_DispatchThreadID) {
	if (a_id.x < edgeCount)
		lambdas[a_id.x] = 0.0;
}

[numthreads(64, 1, 1)] void ClothSolveBatch(uint3 a_id : SV_DispatchThreadID) {
	if (!(dtSub > 0.0))
		return;
	if (a_id.x >= batchCount)
		return;
	const uint batchIndex = batchOffset + a_id.x;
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

[numthreads(64, 1, 1)] void ClothSolveTethers(uint3 a_id : SV_DispatchThreadID) {
	if (a_id.x >= batchCount)
		return;
	const uint batchIndex = batchOffset + a_id.x;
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

[numthreads(64, 1, 1)] void ClothVelocity(uint3 a_id : SV_DispatchThreadID) {
	if (!(dtSub > 0.0))
		return;
	if (a_id.x >= particleCount)
		return;
	ClothParticle particle = particles[a_id.x];
	if (!(particle.inverseMass > 0.0))
		return;
	if (!HairCollision::IsFiniteVector(particle.position) || !HairCollision::IsFiniteVector(particle.previous) ||
		!HairCollision::IsFiniteVector(particle.velocity))
		return;
	const float3 velocity = (particle.position - particle.previous) / dtSub;
	if (!HairCollision::IsFiniteVector(velocity))
		return;
	particle.velocity = velocity;
	particles[a_id.x] = particle;
}

[numthreads(64, 1, 1)] void ClothContacts(uint3 a_id : SV_DispatchThreadID) {
	if (a_id.x >= particleCount || colliderCount == 0u)
		return;
	const float3 position = particles[a_id.x].position;
	if (!(particles[a_id.x].inverseMass > 0.0) || !HairCollision::IsFiniteVector(position) || !HairCollision::IsFiniteVector(particles[a_id.x].velocity))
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
		particles[a_id.x].position = position + best.normal * best.depth;
}
