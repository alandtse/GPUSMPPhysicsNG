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

struct ClothPin
{
	uint index;
	float3 target;
};
