#include "Common/ClothRecords.hlsli"
#include "Common/HairWind.hlsli"

groupshared ClothClaimRecord gClaim;
groupshared float3 gFrameCenter;
groupshared float3 gFrameShift;
groupshared float3 gFrameTurn;
static const uint kFreeListCapacity = 2048u;
groupshared uint gFreeList[kFreeListCapacity];
groupshared uint gFreeCount;
groupshared int gMiddleAlong;  // sums of the free cloth's offsets from the spine, in 1/kMiddleScale units
groupshared int gMiddleAcross;
groupshared float gTurnBack;  // radians the free cloth is turned back around the spine this frame
static const float kMiddleScale = 64.0;
static const float kMiddleReach = 1000.0;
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

#ifdef CLOTH_LOCAL_PARTICLES
// Mirrors kClothLocalParticles in ClothXpbdGpu.h: with the lists above it must fit the 32 KB of group memory.
static const uint kClothLocalParticles = 1408u;
groupshared float4 gPoints[kClothLocalParticles];  // xyz position, w inverse mass; a NaN position is a particle no constraint may use

float3 PositionOf(ClothClaimRecord a_claim, uint a_index) { return gPoints[a_index].xyz; }
float WeightOf(ClothClaimRecord a_claim, uint a_index) { return gPoints[a_index].w; }
void SetPosition(ClothClaimRecord a_claim, uint a_index, float3 a_position) { gPoints[a_index].xyz = a_position; }
bool IsUsable(ClothClaimRecord a_claim, uint a_index, float3 a_position) { return HairCollision::IsFiniteVector(a_position); }
#	define ClothPositionBarrier GroupMemoryBarrierWithGroupSync
#else
float3 PositionOf(ClothClaimRecord a_claim, uint a_index) { return particles[a_claim.particleOffset + a_index].position; }
float WeightOf(ClothClaimRecord a_claim, uint a_index) { return particles[a_claim.particleOffset + a_index].inverseMass; }
void SetPosition(ClothClaimRecord a_claim, uint a_index, float3 a_position) { particles[a_claim.particleOffset + a_index].position = a_position; }
bool IsUsable(ClothClaimRecord a_claim, uint a_index, float3 a_position)
{
	return HairCollision::IsFiniteVector(a_position) && HairCollision::IsFiniteVector(particles[a_claim.particleOffset + a_index].velocity);
}
#	define ClothPositionBarrier DeviceMemoryBarrierWithGroupSync
#endif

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
	claim.lift = float4(0.0, 0.0, 0.0, 0.0);
	claim.rest = float4(0.0, 0.0, 0.0, 0.0);
	claim.carry = float4(0.0, 0.0, 0.0, 0.0);
	return claim;
}

static const float kMaxAirAcceleration = 1500.0;

// Stores the air acceleration in previous; PredictParticle reads it back.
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
		const float3 a = PositionOf(a_claim, corner.x);
		const float3 normal = cross(PositionOf(a_claim, corner.y) - a, PositionOf(a_claim, corner.z) - a);
		const float twiceArea = length(normal);
		if (!(twiceArea > 1e-8))
			continue;
		const float3 unit = normal / twiceArea;
		const float along = dot((particles[a_claim.particleOffset + corner.x].velocity + particles[a_claim.particleOffset + corner.y].velocity +
									particles[a_claim.particleOffset + corner.z].velocity) /
										3.0 -
									air,
			unit);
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
	particle.position = PositionOf(a_claim, a_index);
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
	particles[particleIndex].previous = particle.previous;
	particles[particleIndex].velocity = particle.velocity;
	SetPosition(a_claim, a_index, particle.position);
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
	if (batchIndex >= a_claim.edgeCount)
		return;
	const uint edgeIndex = a_claim.edgeOffset + batchIndex;
	const ClothEdge edge = edges[edgeIndex];
	const float lambda = lambdas[edgeIndex];
	if (edge.a >= a_claim.particleCount || edge.b >= a_claim.particleCount)
		return;
	const float3 first = PositionOf(a_claim, edge.a);
	const float3 second = PositionOf(a_claim, edge.b);
	if (!IsUsable(a_claim, edge.a, first) || !IsUsable(a_claim, edge.b, second))
		return;
	const float firstWeight = max(WeightOf(a_claim, edge.a), 0.0);
	const float secondWeight = max(WeightOf(a_claim, edge.b), 0.0);
	if (!(firstWeight + secondWeight > 0.0))
		return;
	const float3 offset = second - first;
	const float len = length(offset);
	if (!(len > kDirectionEpsilon))
		return;
	const float compliance = max(edge.compliance, 0.0);
	const float alphaTilde = compliance > 0.0 ? compliance / (step * step) : 0.0;
	const float denominator = firstWeight + secondWeight + alphaTilde;
	if (!(denominator > 0.0))
		return;
	const float deltaLambda = (-(len - edge.restLength) - alphaTilde * lambda) / denominator;
	lambdas[edgeIndex] = lambda + deltaLambda;
	const float3 direction = offset / len;
	SetPosition(a_claim, edge.a, first - direction * (deltaLambda * firstWeight));
	SetPosition(a_claim, edge.b, second + direction * (deltaLambda * secondWeight));
}

void SolveTetherItem(ClothClaimRecord a_claim, uint a_batchOffset, uint a_batchCount, uint a_item)
{
	if (a_item >= a_batchCount)
		return;
	const uint batchIndex = a_batchOffset + a_item;
	if (batchIndex >= a_claim.batchLength)
		return;
	const uint index = batchIndex - a_claim.edgeCount;
	if (batchIndex < a_claim.edgeCount || index >= a_claim.tetherCount)
		return;
	const ClothTether tether = tethers[a_claim.tetherOffset + index];
	if (tether.particle >= a_claim.particleCount || tether.anchor >= a_claim.particleCount)
		return;
	const float3 particle = PositionOf(a_claim, tether.particle);
	const float3 anchor = PositionOf(a_claim, tether.anchor);
	if (!IsUsable(a_claim, tether.particle, particle) || !IsUsable(a_claim, tether.anchor, anchor))
		return;
	const float particleWeight = max(WeightOf(a_claim, tether.particle), 0.0);
	const float anchorWeight = max(WeightOf(a_claim, tether.anchor), 0.0);
	if (!(particleWeight + anchorWeight > 0.0))
		return;
	const float3 offset = particle - anchor;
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
	SetPosition(a_claim, tether.particle, particle + particleCorrection);
	SetPosition(a_claim, tether.anchor, anchor + anchorCorrection);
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
	particle.position = PositionOf(a_claim, a_index);
	if (!(particle.inverseMass > 0.0))
		return;
	if (!HairCollision::IsFiniteVector(particle.position) || !HairCollision::IsFiniteVector(particle.previous) ||
		!HairCollision::IsFiniteVector(particle.velocity))
		return;
	const float3 velocity = (particle.position - particle.previous) / step;
	if (!HairCollision::IsFiniteVector(velocity))
		return;
	particles[particleIndex].velocity = velocity;
}

void LimitThrow(ClothClaimRecord a_claim, HairTreeStatic a_tree, uint a_particle, float3 a_pushed, HairCollision::Contact a_push)
{
	const bool onGround = a_push.collider < (int)a_tree.contact.y && (int)HairColliders[a_tree.contact.x + a_push.collider].kind.x == HairCollision::kColliderPlane;
	const float kept = onGround ? 0.0 : kClothMaxThrow * a_claim.gravity.w;
	particles[a_particle].previous += a_push.normal * max(dot(a_pushed - particles[a_particle].previous, a_push.normal) - kept, 0.0);
}

void SolveParticleContact(ClothClaimRecord a_claim, uint a_index)
{
	if (a_index >= a_claim.particleCount || a_claim.treeSlot == kNoTree)
		return;
	const uint particleIndex = a_claim.particleOffset + a_index;
	const float3 position = PositionOf(a_claim, a_index);
	if (!(WeightOf(a_claim, a_index) > 0.0) || !IsUsable(a_claim, a_index, position))
		return;
	const HairTreeStatic tree = HairTrees[a_claim.treeSlot];
	const HairTreeInput input = HairTreeInputs[a_claim.treeSlot];
	const HairCollision::Contact best = QueryContacts(tree, input.surface, 0xFFFFFFFFu, 0xFFFFFFFFu, position,
		a_claim.radius.x + input.contact.z, particles[particleIndex].exemptMask, false, true, (uint)input.contact.w);
	if (!(best.depth > 0.0))
		return;
	float3 pushed = position + best.normal * best.depth;
	const HairCollision::Contact against = QueryContacts(tree, input.surface, 0xFFFFFFFFu, 0xFFFFFFFFu, pushed,
		a_claim.radius.x + input.contact.z, particles[particleIndex].exemptMask, false, true, (uint)input.contact.w);
	const bool squeezed = against.depth > 0.0 && dot(against.normal, best.normal) < kClothSqueezeCosine;
	if (squeezed)
		pushed += against.normal * (against.depth * 0.5);
	SetPosition(a_claim, a_index, pushed);
	LimitThrow(a_claim, tree, particleIndex, pushed, best);
	if (squeezed)
		LimitThrow(a_claim, tree, particleIndex, pushed, against);
}

// The turn of a horizontal offset, or of a velocity, around the upright line through the spine.
float3 TurnedAround(float3 a_vector, float2 a_arm, float3 a_side)
{
	float sine, cosine;
	sincos(gTurnBack, sine, cosine);
	return a_vector + gClaim.rest.xyz * (a_arm.x * cosine - a_arm.y * sine - a_arm.x) + a_side * (a_arm.x * sine + a_arm.y * cosine - a_arm.y);
}

// Takes the speed away that carries the cloth on past its largest lag; the velocity is the one the wearer sees.
float3 StoppedAround(float3 a_velocity, float3 a_position, float3 a_side)
{
	const float2 arm = float2(dot(a_position, gClaim.rest.xyz) - gClaim.rest.w, dot(a_position, a_side) - gClaim.lift.w);
	const float3 onward = (a_side * arm.x - gClaim.rest.xyz * arm.y) * (gTurnBack < 0.0 ? 1.0 : -1.0);
	const float reachSquared = dot(arm, arm);
	return reachSquared > 0.0 ? a_velocity - onward * (max(dot(a_velocity, onward), 0.0) / reachSquared) : a_velocity;
}

[numthreads(kClothGroupThreads, 1, 1)] void ClothSolveFrame(uint3 a_groupId : SV_GroupID, uint a_threadIndex : SV_GroupThreadID) {
	if (a_threadIndex == 0u)
		gClaim = claimRecords[a_groupId.x];
	GroupMemoryBarrierWithGroupSync();
	if (!(gClaim.gravity.w > 0.0))
		return;
	const uint thread = a_threadIndex;
	for (uint liftIndex = thread; any(gClaim.lift.xyz != 0.0) && liftIndex < gClaim.particleCount; liftIndex += kClothGroupThreads) {
		const uint liftParticle = gClaim.particleOffset + liftIndex;
		if (HairCollision::IsFiniteVector(particles[liftParticle].position))
			particles[liftParticle].position += gClaim.lift.xyz;
	}
	DeviceMemoryBarrierWithGroupSync();
	if (thread == 0u) {
		gFrameCenter = float3(0.0, 0.0, 0.0);
		gFrameShift = float3(0.0, 0.0, 0.0);
		gFrameTurn = float3(0.0, 0.0, 0.0);
		gFreeCount = 0u;
		gMiddleAlong = 0;
		gMiddleAcross = 0;
		gTurnBack = 0.0;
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
	const bool turnsBack = any(gClaim.rest.xyz != 0.0);
	const float3 side = turnsBack ? cross(-normalize(gClaim.gravity.xyz), gClaim.rest.xyz) : float3(0.0, 0.0, 0.0);
	for (uint listIndex = thread; listIndex < gClaim.particleCount; listIndex += kClothGroupThreads) {
		if (particles[gClaim.particleOffset + listIndex].inverseMass > 0.0) {
			uint slot;
			InterlockedAdd(gFreeCount, 1u, slot);
			if (slot < kFreeListCapacity)
				gFreeList[slot] = listIndex;
			if (turnsBack) {
				const float3 position = particles[gClaim.particleOffset + listIndex].position;
				const float2 arm = float2(dot(position, gClaim.rest.xyz) - gClaim.rest.w, dot(position, side) - gClaim.lift.w);
				if (HairCollision::IsFiniteVector(position) && all(abs(arm) < kMiddleReach)) {
					InterlockedAdd(gMiddleAlong, (int)(arm.x * kMiddleScale));
					InterlockedAdd(gMiddleAcross, (int)(arm.y * kMiddleScale));
				}
			}
		}
	}
	GroupMemoryBarrierWithGroupSync();
	if (thread == 0u && turnsBack && gFreeCount > 0u) {
		const float2 middle = float2((float)gMiddleAlong, (float)gMiddleAcross) / (kMiddleScale * (float)gFreeCount);
		if (length(middle) >= kClothMinMiddle) {
			const float lag = atan2(middle.y, middle.x);
			const float frameTime = gClaim.gravity.w * (float)gClaim.substeps;
			const float excess = min((abs(lag) - kClothMaxLag) * min(kClothTurnBackRate * frameTime, 1.0), kClothTurnBackSpeed * frameTime);
			if (excess > 0.0)
				gTurnBack = lag > 0.0 ? -excess : excess;
		}
	}
	GroupMemoryBarrierWithGroupSync();
	const bool freeListed = gFreeCount <= kFreeListCapacity;
	const uint freeLoopCount = freeListed ? gFreeCount : gClaim.particleCount;
	for (uint freeIndex = thread; freeIndex < gClaim.particleCount; freeIndex += kClothGroupThreads) {
		const uint freeParticle = gClaim.particleOffset + freeIndex;
		const float3 freePosition = particles[freeParticle].position;
		if (particles[freeParticle].inverseMass > 0.0 && HairCollision::IsFiniteVector(freePosition))
			particles[freeParticle].position = freePosition + (gFrameShift + cross(gFrameTurn, freePosition - gFrameCenter)) * gClaim.radius.w;
		if (gTurnBack != 0.0 && particles[freeParticle].inverseMass > 0.0 && HairCollision::IsFiniteVector(freePosition)) {
			const float3 position = particles[freeParticle].position;
			const float3 velocity = particles[freeParticle].velocity - gClaim.carry.xyz;
			const float3 turned = TurnedAround(position, float2(dot(position, gClaim.rest.xyz) - gClaim.rest.w, dot(position, side) - gClaim.lift.w), side);
			particles[freeParticle].position = turned;
			particles[freeParticle].velocity = gClaim.carry.xyz + StoppedAround(TurnedAround(velocity, float2(dot(velocity, gClaim.rest.xyz), dot(velocity, side)), side), turned, side);
		}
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
#ifdef CLOTH_LOCAL_PARTICLES
	for (uint loadIndex = thread; loadIndex < gClaim.particleCount; loadIndex += kClothGroupThreads) {
		const ClothParticle loaded = particles[gClaim.particleOffset + loadIndex];
		gPoints[loadIndex] = float4(HairCollision::IsFiniteVector(loaded.velocity) ? loaded.position : asfloat(0x7FC00000u).xxx, loaded.inverseMass);
	}
	GroupMemoryBarrierWithGroupSync();
#endif
	for (uint substep = 0u; substep < gClaim.substeps; ++substep) {
		const float pinBlend = (float)(substep + 1u) / (float)gClaim.substeps;
		for (uint movingPin = thread; movingPin < gClaim.pinCount; movingPin += kClothGroupThreads) {
			const ClothPin record = pins[gClaim.pinOffset + movingPin];
			if (record.index >= gClaim.particleCount)
				continue;
			const uint particleIndex = gClaim.particleOffset + record.index;
			SetPosition(gClaim, record.index, lerp(particles[particleIndex].previous, record.target, pinBlend));
		}
		ClothPositionBarrier();
		if (gClaim.radius.z > 0.0) {
			for (uint airIndex = thread; airIndex < freeLoopCount; airIndex += kClothGroupThreads)
				AirParticle(gClaim, freeListed ? gFreeList[airIndex] : airIndex);
			ClothPositionBarrier();
		}
		for (uint predictIndex = thread; predictIndex < freeLoopCount; predictIndex += kClothGroupThreads)
			PredictParticle(gClaim, freeListed ? gFreeList[predictIndex] : predictIndex);
		ClothPositionBarrier();
		for (uint edgeIndex = thread; edgeIndex < gClaim.edgeCount; edgeIndex += kClothGroupThreads)
			ResetEdgeLambda(gClaim, edgeIndex);
		AllMemoryBarrierWithGroupSync();
		for (uint iteration = 0u; iteration < gClaim.iterations; ++iteration) {
			for (uint edgeBatch = 0u; edgeBatch < gClaim.edgeBatchCount; ++edgeBatch) {
				const uint2 range = batchTable[gClaim.batchTableOffset + edgeBatch];
				if (range.y == 0u)
					continue;
				for (uint item = thread; item < range.y; item += kClothGroupThreads)
					SolveEdgeItem(gClaim, range.x, range.y, item);
				ClothPositionBarrier();
			}
			for (uint tetherBatch = 0u; tetherBatch < gClaim.tetherBatchCount; ++tetherBatch) {
				const uint2 range = batchTable[gClaim.batchTableOffset + gClaim.edgeBatchCount + tetherBatch];
				if (range.y == 0u)
					continue;
				for (uint item = thread; item < range.y; item += kClothGroupThreads)
					SolveTetherItem(gClaim, range.x, range.y, item);
				ClothPositionBarrier();
			}
			if (gClaim.swingCount > 0u) {
				for (uint swingIndex = thread; swingIndex < gClaim.swingCount; swingIndex += kClothGroupThreads) {
					const ClothPin swing = pins[gClaim.pinOffset + gClaim.pinCount + swingIndex];
					if (swing.index >= gClaim.particleCount)
						continue;
					const float3 swingTarget = lerp(swing.start, swing.target, pinBlend);
					const float3 swingPosition = PositionOf(gClaim, swing.index);
					const float3 swingOffset = swingPosition - swingTarget;
					const float swingDistance = length(swingOffset);
					if (WeightOf(gClaim, swing.index) > 0.0 && HairCollision::IsFiniteVector(swingPosition) && swingDistance > swing.radius && swingDistance > 0.0)
						SetPosition(gClaim, swing.index, swingTarget + swingOffset * (swing.radius / swingDistance));
				}
				ClothPositionBarrier();
			}
			if (gClaim.treeSlot != kNoTree && iteration + 1u == gClaim.iterations) {
				for (uint contactIndex = thread; contactIndex < freeLoopCount; contactIndex += kClothGroupThreads)
					SolveParticleContact(gClaim, freeListed ? gFreeList[contactIndex] : contactIndex);
				ClothPositionBarrier();
			}
		}
		for (uint velocityIndex = thread; velocityIndex < freeLoopCount; velocityIndex += kClothGroupThreads)
			IntegrateVelocity(gClaim, freeListed ? gFreeList[velocityIndex] : velocityIndex);
		AllMemoryBarrierWithGroupSync();
	}
#ifdef CLOTH_LOCAL_PARTICLES
	for (uint storeIndex = thread; storeIndex < gClaim.particleCount; storeIndex += kClothGroupThreads) {
		const float3 stored = gPoints[storeIndex].xyz;
		if (HairCollision::IsFiniteVector(stored))
			particles[gClaim.particleOffset + storeIndex].position = stored;
	}
#endif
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
