// Unit tests for rejecting a skin that names a node outside the walked scene graph (src/smp/LiveBones.h).
// Pure logic; no game/D3D dependency.

#include "smp/LiveBones.h"

#include <catch2/catch_test_macros.hpp>

#include <array>

using namespace SmpPhysics;

TEST_CASE("A skin naming only walked nodes and empty slots is live", "[smpphysics][livebones]")
{
	int head = 0;
	int spine = 0;
	const std::unordered_set<const int*> live{ &head, &spine };
	const std::array<int*, 3> bones{ &head, nullptr, &spine };

	CHECK(AllBonesLive(bones.data(), bones.size(), live));
	CHECK(AllBonesLive(bones.data(), 0, live));
}

TEST_CASE("A skin naming a node the walk did not reach is stale", "[smpphysics][livebones]")
{
	int head = 0;
	int freed = 0;
	const std::unordered_set<const int*> live{ &head };
	const std::array<int*, 2> bones{ &head, &freed };

	CHECK_FALSE(AllBonesLive(bones.data(), bones.size(), live));
	CHECK(AllBonesLive(bones.data(), 1, live));
	CHECK_FALSE(AllBonesLive(bones.data(), bones.size(), std::unordered_set<const int*>{}));
}
