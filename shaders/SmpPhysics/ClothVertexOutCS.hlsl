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
	uint padding0;
	uint padding1;
	uint padding2;
	float4 row0;
	float4 row1;
	float4 row2;
};

StructuredBuffer<ClothParticle> particles : register(t0);
StructuredBuffer<uint> vertexParticle : register(t1);
RWByteAddressBuffer vertices : register(u0);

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
