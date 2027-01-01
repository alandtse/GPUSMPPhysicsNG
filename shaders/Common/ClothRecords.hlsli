// The record layouts and constants mirror ClothXpbdGpu.h; keep the two in step.

static const float kClothPinTeleportDistance = 400.0;
static const float kClothSqueezeCosine = 0.5;
static const float kClothMaxThrow = 100.0;
static const float kClothMaxLag = 0.7;
static const float kClothTurnBackRate = 10.0;
static const float kClothTurnBackSpeed = 20.0;
static const float kClothMinMiddle = 4.0;

struct ClothParticle
{
	float3 position;
	float inverseMass;
	float3 previous;
	float windFactor;
	float3 velocity;
	uint exemptMask;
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

struct ClothPin
{
	uint index;
	float3 target;
	float radius;
	float3 start;
};

struct ClothClaimRecord
{
	uint particleOffset;
	uint particleCount;
	uint edgeOffset;
	uint edgeCount;
	uint batchEdgesOffset;
	uint batchLength;
	uint tetherOffset;
	uint tetherCount;
	uint batchTableOffset;
	uint edgeBatchCount;
	uint tetherBatchCount;
	uint pinOffset;
	uint pinCount;
	uint treeSlot;
	uint worldNodeCount;
	uint substeps;
	uint iterations;
	uint swingCount;
	uint aeroOffset;
	uint triangleCount;
	float4 gravity;  // xyz gravity, w dtSub
	float4 wind;     // xyz wind, w dampingFactor
	float4 radius;   // x particleRadius, y world penetration, z airDrag
	float4 body;     // x windTime, y windFactor, z area, w mass
	float4 lift;     // xyz shift of every particle, w the spine along cross(up, rest)
	float4 rest;     // xyz unit direction from the spine to where the free cloth's middle rests, zero for none, w the spine along it
	float4 carry;    // xyz the spine's velocity
};
