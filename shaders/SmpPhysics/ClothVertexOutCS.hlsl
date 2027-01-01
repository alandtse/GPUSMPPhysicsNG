#include "Common/ClothRecords.hlsli"

// Writes each cloth vertex where its simulated particle sits in world space, pre-transformed by the inverse of the
// static draw bone's skinning matrix so the engine's own skinning puts it exactly there.

cbuffer ClothVertexOutParams : register(b0)
{
	uint stride;
	uint positionOffset;
	uint vertexCount;
	uint particleCount;
	uint particleOffset;
	uint normalOffset;
	uint tangentOffset;
	uint frameEnabled;
	float4 row0;
	float4 row1;
	float4 row2;
	float4 padding0;
};

StructuredBuffer<ClothParticle> particles : register(t0);
StructuredBuffer<uint> vertexParticle : register(t1);
StructuredBuffer<uint> frameTriStart : register(t2);
StructuredBuffer<uint> frameTris : register(t3);
StructuredBuffer<uint> frameTriangleVertices : register(t4);
StructuredBuffer<float3> frameVertexInfo : register(t5);
RWByteAddressBuffer vertices : register(u0);

static const float kClothFrameDirectionEpsilon = 1e-8;
static const float kClothFrameUvDeterminantEpsilon = 1e-12;

[numthreads(64, 1, 1)] void ClothVertexOut(uint3 a_id : SV_DispatchThreadID) {
	const uint index = a_id.x;
	if (index >= vertexCount)
		return;
	const uint particle = vertexParticle[index];
	if (particle >= particleCount)
		return;
	const float4 worldPoint = float4(particles[particleOffset + particle].position, 1.0f);
	const float3 local = float3(dot(row0, worldPoint), dot(row1, worldPoint), dot(row2, worldPoint));
	vertices.Store3(index * stride + positionOffset, asuint(local));
}

uint PackClothFrameByte(float a_value)
{
	const float clamped = clamp(a_value, -1.0f, 1.0f);
	const float scaled = floor((clamped * 0.5f + 0.5f) * 255.0f + 0.5f);
	return uint(clamp(scaled, 0.0f, 255.0f));
}

uint PackClothFrameWord(float3 a_vector, float a_extra)
{
	return PackClothFrameByte(a_vector.x) | (PackClothFrameByte(a_vector.y) << 8u) |
	       (PackClothFrameByte(a_vector.z) << 16u) | (PackClothFrameByte(a_extra) << 24u);
}

bool NormalizeClothFrameVector(float3 a_value, out float3 a_out)
{
	const float magnitude = length(a_value);
	if (!(magnitude > kClothFrameDirectionEpsilon) || !isfinite(magnitude))
		return false;
	a_out = a_value / magnitude;
	return true;
}

[numthreads(64, 1, 1)] void ClothVertexFrames(uint3 a_id : SV_DispatchThreadID) {
	if (frameEnabled == 0u)
		return;
	const uint index = a_id.x;
	if (index >= vertexCount)
		return;
	const uint start = frameTriStart[index];
	const uint end = frameTriStart[index + 1u];
	float3 normalSum = float3(0.0f, 0.0f, 0.0f);
	float3 tangentSum = float3(0.0f, 0.0f, 0.0f);
	for (uint slot = start; slot < end; ++slot) {
		const uint triangleIndex = frameTris[slot];
		const uint base = triangleIndex * 3u;
		const uint corner0 = frameTriangleVertices[base];
		const uint corner1 = frameTriangleVertices[base + 1u];
		const uint corner2 = frameTriangleVertices[base + 2u];
		if (corner0 >= vertexCount || corner1 >= vertexCount || corner2 >= vertexCount)
			continue;
		const uint particle0 = vertexParticle[corner0];
		const uint particle1 = vertexParticle[corner1];
		const uint particle2 = vertexParticle[corner2];
		if (particle0 >= particleCount || particle1 >= particleCount || particle2 >= particleCount)
			continue;
		const float3 point0 = particles[particleOffset + particle0].position;
		const float3 delta1 = particles[particleOffset + particle1].position - point0;
		const float3 delta2 = particles[particleOffset + particle2].position - point0;
		normalSum += cross(delta1, delta2);

		const float3 uv0 = frameVertexInfo[corner0];
		const float3 uv1 = frameVertexInfo[corner1];
		const float3 uv2 = frameVertexInfo[corner2];
		const float du1 = uv1.x - uv0.x;
		const float dv1 = uv1.y - uv0.y;
		const float du2 = uv2.x - uv0.x;
		const float dv2 = uv2.y - uv0.y;
		const float det = du1 * dv2 - du2 * dv1;
		if (!(abs(det) > kClothFrameUvDeterminantEpsilon) || !isfinite(det))
			continue;
		const float orientation = det < 0.0f ? -1.0f : 1.0f;
		tangentSum += (delta1 * dv2 - delta2 * dv1) * orientation;
	}
	float3 normal;
	if (!NormalizeClothFrameVector(normalSum, normal))
		return;
	float3 tangent;
	if (!NormalizeClothFrameVector(tangentSum - normal * dot(normal, tangentSum), tangent))
		return;
	const float handedness = frameVertexInfo[index].z;
	const float3 bitangent = cross(normal, tangent) * handedness;

	float3 localNormal;
	float3 localTangent;
	float3 localBitangent;
	if (!NormalizeClothFrameVector(float3(dot(row0.xyz, normal), dot(row1.xyz, normal), dot(row2.xyz, normal)), localNormal) ||
	    !NormalizeClothFrameVector(float3(dot(row0.xyz, tangent), dot(row1.xyz, tangent), dot(row2.xyz, tangent)), localTangent) ||
	    !NormalizeClothFrameVector(float3(dot(row0.xyz, bitangent), dot(row1.xyz, bitangent), dot(row2.xyz, bitangent)), localBitangent))
		return;

	const uint vertexBase = index * stride;
	vertices.Store(vertexBase + positionOffset + 12u, asuint(localTangent.x));
	vertices.Store(vertexBase + normalOffset, PackClothFrameWord(localNormal, localTangent.y));
	vertices.Store(vertexBase + tangentOffset, PackClothFrameWord(localBitangent, localTangent.z));
}
