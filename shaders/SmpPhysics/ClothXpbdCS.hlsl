#include "Common/HairColliderRecords.hlsli"

// GPU counterpart of StepCloth's Colored mode: one dispatch per stage, with the edges of one colour batch solved in parallel.
// The record layouts mirror ClothXpbdGpu.h; keep the two in step.
// A tether is solved in parallel, so each particle must appear in at most one tether and its anchor must be pinned.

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
	if (a_id.x >= particleCount)
		return;
	ClothParticle particle = particles[a_id.x];
	if (!(particle.inverseMass > 0.0))
		return;
	particle.previous = particle.position;
	particle.velocity = (particle.velocity + (gravity + wind * particle.windFactor) * dtSub) * dampingFactor;
	particle.position += particle.velocity * dtSub;
	particles[a_id.x] = particle;
}

[numthreads(64, 1, 1)] void ClothResetLambda(uint3 a_id : SV_DispatchThreadID) {
	if (a_id.x < edgeCount)
		lambdas[a_id.x] = 0.0;
}

[numthreads(64, 1, 1)] void ClothSolveBatch(uint3 a_id : SV_DispatchThreadID) {
	if (a_id.x >= batchCount)
		return;
	const uint index = batchEdges[batchOffset + a_id.x];
	const ClothEdge edge = edges[index];
	const float firstWeight = max(particles[edge.a].inverseMass, 0.0);
	const float secondWeight = max(particles[edge.b].inverseMass, 0.0);
	if (!(firstWeight + secondWeight > 0.0))
		return;
	const float3 offset = particles[edge.b].position - particles[edge.a].position;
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
	particles[edge.a].position -= direction * (deltaLambda * firstWeight);
	particles[edge.b].position += direction * (deltaLambda * secondWeight);
}

[numthreads(64, 1, 1)] void ClothSolveTethers(uint3 a_id : SV_DispatchThreadID) {
	if (a_id.x >= tetherCount)
		return;
	const ClothTether tether = tethers[a_id.x];
	const float weight = max(particles[tether.particle].inverseMass, 0.0);
	if (!(weight > 0.0))
		return;
	const float3 offset = particles[tether.particle].position - particles[tether.anchor].position;
	const float len = length(offset);
	if (!(len > kDirectionEpsilon) || !(len > tether.maxLength))
		return;
	particles[tether.particle].position -= offset / len * (len - tether.maxLength);
}

[numthreads(64, 1, 1)] void ClothVelocity(uint3 a_id : SV_DispatchThreadID) {
	if (a_id.x >= particleCount)
		return;
	ClothParticle particle = particles[a_id.x];
	if (!(particle.inverseMass > 0.0))
		return;
	particle.velocity = (particle.position - particle.previous) / dtSub;
	particles[a_id.x] = particle;
}

[numthreads(64, 1, 1)] void ClothContacts(uint3 a_id : SV_DispatchThreadID) {
	if (a_id.x >= particleCount || colliderCount == 0u)
		return;
	const float3 position = particles[a_id.x].position;
	if (!(particles[a_id.x].inverseMass > 0.0) || !HairCollision::IsFiniteVector(position))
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
