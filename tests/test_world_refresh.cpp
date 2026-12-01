// Unit tests for when the world pool is gathered again.

#include "smp/WorldRefresh.h"

#include <catch2/catch_test_macros.hpp>

#include <array>

using namespace SmpPhysics;
using namespace std::chrono_literals;

namespace
{
	const WorldRefresh::Time kStart = WorldRefresh::Time{} + 1h;
	constexpr WorldKey kInterior{ 0x1000, 0x42 };
}

TEST_CASE("Only a different world or space invalidates the pool", "[smpphysics][world_refresh]")
{
	WorldRefresh refresh;
	CHECK_FALSE(refresh.Enter({}));
	CHECK(refresh.Enter(kInterior));
	CHECK_FALSE(refresh.Enter(kInterior));
	CHECK(refresh.Enter({ kInterior.world, kInterior.space + 1 }));
	CHECK(refresh.Enter({}));
}

TEST_CASE("The first gather is due as soon as there is a centre", "[smpphysics][world_refresh]")
{
	WorldRefresh refresh;
	(void)refresh.Enter(kInterior);
	const std::array<Vec3, 1> centre{ Vec3{} };
	CHECK_FALSE(refresh.GatherDue({}, kStart));
	CHECK(refresh.GatherDue(centre, kStart));
	CHECK_FALSE(refresh.SignatureDue(kStart));
}

TEST_CASE("A centre moving past the covered distance asks for a gather", "[smpphysics][world_refresh]")
{
	WorldRefresh refresh;
	(void)refresh.Enter(kInterior);
	const std::array<Vec3, 2> gathered{ Vec3{}, Vec3{ 1000.0f, 0.0f, 0.0f } };
	refresh.NoteGather(gathered, 7u, kStart);
	const auto later = kStart + kWorldGatherInterval;

	const std::array<Vec3, 2> near{ Vec3{ kWorldRegatherDistance, 0.0f, 0.0f }, gathered[1] };
	CHECK_FALSE(refresh.GatherDue(near, later));
	const std::array<Vec3, 2> far{ gathered[0], Vec3{ 1000.0f, kWorldRegatherDistance + 1.0f, 0.0f } };
	CHECK(refresh.GatherDue(far, later));
	CHECK_FALSE(refresh.GatherDue(far, later - 1ms));
}

TEST_CASE("The bodies are compared on an interval against the last gather", "[smpphysics][world_refresh]")
{
	WorldRefresh refresh;
	(void)refresh.Enter(kInterior);
	const std::array<Vec3, 1> centre{ Vec3{} };
	refresh.NoteGather(centre, 7u, kStart);
	CHECK_FALSE(refresh.SignatureDue(kStart + kWorldSignatureInterval - 1ms));
	const auto due = kStart + kWorldSignatureInterval;
	CHECK(refresh.SignatureDue(due));
	CHECK_FALSE(refresh.NoteSignature(7u, due));
	CHECK_FALSE(refresh.SignatureDue(due + 1ms));
	CHECK(refresh.NoteSignature(8u, due + kWorldSignatureInterval));
}

TEST_CASE("Entering another world forgets the last gather", "[smpphysics][world_refresh]")
{
	WorldRefresh refresh;
	(void)refresh.Enter(kInterior);
	const std::array<Vec3, 1> centre{ Vec3{} };
	refresh.NoteGather(centre, 7u, kStart);
	(void)refresh.Enter({ 0x2000, 0x43 });
	CHECK(refresh.GatherDue(centre, kStart + 1ms));
}
