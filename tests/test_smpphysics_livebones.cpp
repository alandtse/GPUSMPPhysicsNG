// Unit tests for rejecting a skin that names a node outside the walked scene graph (src/smp/LiveBones.h).
// Pure logic; no game/D3D dependency.

#include "smp/LiveBones.h"

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <initializer_list>
#include <vector>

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

namespace
{
	struct FakeNode
	{
		std::vector<FakeNode*> children;
	};

	std::unordered_set<const FakeNode*> Walk(std::initializer_list<FakeNode*> a_roots)
	{
		return WalkNodes<FakeNode>(a_roots, [](FakeNode* a_node, std::vector<FakeNode*>& a_out) { a_out.insert(a_out.end(), a_node->children.begin(), a_node->children.end()); });
	}
}

TEST_CASE("A walk reaches every descendant of every root once", "[smpphysics][livebones]")
{
	FakeNode leaf;
	FakeNode shared;
	FakeNode child{ { &leaf, &shared, nullptr } };
	FakeNode root{ { &child, &shared } };
	FakeNode other;
	FakeNode detached;

	const auto live = Walk({ &root, nullptr, &other });

	CHECK(live.size() == 5);
	CHECK(live.contains(&leaf));
	CHECK(live.contains(&other));
	CHECK_FALSE(live.contains(&detached));
}

TEST_CASE("A walk survives a cycle", "[smpphysics][livebones]")
{
	FakeNode first;
	FakeNode second{ { &first } };
	first.children.push_back(&second);

	CHECK(Walk({ &first }).size() == 2);
}

TEST_CASE("With no scope open every node is live", "[smpphysics][livebones]")
{
	using Scope = LiveNodeScope<FakeNode>;
	FakeNode stray;
	FakeNode* const bones[] = { &stray };

	CHECK_FALSE(Scope::Active());
	CHECK(Scope::IsLive(&stray));
	CHECK(Scope::AllLive(bones, 1));
}

TEST_CASE("A scope rejects a node outside its walk and a nested scope shadows it", "[smpphysics][livebones]")
{
	using Scope = LiveNodeScope<FakeNode>;
	FakeNode child;
	FakeNode root{ { &child } };
	FakeNode stray;
	FakeNode* const bones[] = { &child, nullptr };
	FakeNode* const staleBones[] = { &child, &stray };

	{
		const Scope outer(Walk({ &root }));
		CHECK(Scope::Active());
		CHECK(Scope::IsLive(&child));
		CHECK(Scope::IsLive(nullptr));
		CHECK_FALSE(Scope::IsLive(&stray));
		CHECK(Scope::AllLive(bones, 2));
		CHECK_FALSE(Scope::AllLive(staleBones, 2));
		{
			const Scope inner(Walk({ &stray }));
			CHECK(Scope::IsLive(&stray));
			CHECK_FALSE(Scope::IsLive(&child));
		}
		CHECK(Scope::IsLive(&child));
		CHECK_FALSE(Scope::IsLive(&stray));
	}
	CHECK_FALSE(Scope::Active());
	CHECK(Scope::IsLive(&stray));
}
