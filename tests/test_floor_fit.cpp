// Unit tests for fitting the floor plane under a character to downward ray hits.

#include "smp/FloorFit.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <vector>

using Catch::Approx;
using SmpPhysics::FitFloor;
using SmpPhysics::Transform;
using SmpPhysics::Vec3;

namespace
{
	constexpr float kReach = 25.0f;
	const Vec3 kCentre{ 100.0f, -200.0f, -500.0f };

	/** @brief Four hits around kCentre on the plane of the given slopes. */
	std::vector<Vec3> RingOn(float a_slopeX, float a_slopeY)
	{
		std::vector<Vec3> ring;
		for (const Vec3& step : { Vec3{ kReach, 0, 0 }, Vec3{ -kReach, 0, 0 }, Vec3{ 0, kReach, 0 }, Vec3{ 0, -kReach, 0 } })
			ring.push_back(kCentre + step + Vec3{ 0.0f, 0.0f, a_slopeX * step.x + a_slopeY * step.y });
		return ring;
	}

	Vec3 NormalOf(const Transform& a_floor)
	{
		return a_floor.rotation.Rotate(Vec3{ 0.0f, 0.0f, 1.0f });
	}
}

TEST_CASE("Level hits give a level floor at their height", "[floorfit]")
{
	const Transform floor = FitFloor(kCentre, RingOn(0.0f, 0.0f));
	CHECK(floor.translation.x == Approx(kCentre.x));
	CHECK(floor.translation.y == Approx(kCentre.y));
	CHECK(floor.translation.z == Approx(kCentre.z));
	CHECK(NormalOf(floor).z == Approx(1.0f));
}

TEST_CASE("A slope is followed", "[floorfit]")
{
	const Transform floor = FitFloor(kCentre, RingOn(0.4f, -0.2f));
	const Vec3 expected = SmpPhysics::Normalized(Vec3{ -0.4f, 0.2f, 1.0f });
	const Vec3 normal = NormalOf(floor);
	CHECK(normal.x == Approx(expected.x).margin(1e-5));
	CHECK(normal.y == Approx(expected.y).margin(1e-5));
	CHECK(floor.translation.z == Approx(kCentre.z).margin(1e-3));
}

TEST_CASE("A hit beyond a ledge does not tilt the floor", "[floorfit]")
{
	std::vector<Vec3> ring = RingOn(0.0f, 0.0f);
	ring[0].z -= 200.0f;
	const Transform floor = FitFloor(kCentre, ring);
	CHECK(NormalOf(floor).z == Approx(1.0f));
	CHECK(floor.translation.z == Approx(kCentre.z));
}

TEST_CASE("Hits along one line give a level floor at their mean height", "[floorfit]")
{
	const std::vector<Vec3> ring{ kCentre + Vec3{ kReach, 0, 9.0f }, kCentre + Vec3{ -kReach, 0, -3.0f } };
	const Transform floor = FitFloor(kCentre, ring);
	CHECK(NormalOf(floor).z == Approx(1.0f));
	CHECK(floor.translation.z == Approx(kCentre.z + 2.0f));
}

TEST_CASE("The centre hit alone is a level floor", "[floorfit]")
{
	const Transform floor = FitFloor(kCentre, {});
	CHECK(NormalOf(floor).z == Approx(1.0f));
	CHECK(floor.translation.z == Approx(kCentre.z));
}

TEST_CASE("A floor is sampled again after the period or after moving sideways", "[floorfit]")
{
	using namespace std::chrono_literals;
	SmpPhysics::FloorState state;
	const auto start = std::chrono::steady_clock::time_point{} + 1s;
	CHECK(SmpPhysics::FloorSampleDue(state, kCentre, start));
	state.sampled = true;
	state.sampledAt = kCentre;
	state.sampledTime = start;
	CHECK_FALSE(SmpPhysics::FloorSampleDue(state, kCentre + Vec3{ 5.0f, 0.0f, 80.0f }, start + 100ms));
	CHECK(SmpPhysics::FloorSampleDue(state, kCentre + Vec3{ 0.0f, 25.0f, 0.0f }, start + 100ms));
	CHECK(SmpPhysics::FloorSampleDue(state, kCentre, start + 250ms));
}

TEST_CASE("A sampled floor jumps without velocity and rests while unchanged", "[floorfit]")
{
	SmpPhysics::FloorState state;
	state.floor = Transform{ {}, kCentre };
	CHECK(SmpPhysics::PlaceFloor(state, std::nullopt).fresh);
	CHECK_FALSE(SmpPhysics::PlaceFloor(state, std::nullopt).fresh);
	state.floor->translation.z += 8.0f;
	const SmpPhysics::FloorPlacement stepped = SmpPhysics::PlaceFloor(state, std::nullopt);
	CHECK(stepped.fresh);
	CHECK(stepped.world.translation.z == Approx(kCentre.z + 8.0f));
}

TEST_CASE("Without a sample the fallback floor moves with its velocity", "[floorfit]")
{
	SmpPhysics::FloorState state;
	Transform fallback{ {}, kCentre };
	CHECK(SmpPhysics::PlaceFloor(state, fallback).fresh);
	fallback.translation.x += 3.0f;
	const SmpPhysics::FloorPlacement moved = SmpPhysics::PlaceFloor(state, fallback);
	CHECK_FALSE(moved.fresh);
	CHECK(moved.world.translation.x == Approx(fallback.translation.x));

	state.floor = Transform{ {}, kCentre };
	CHECK(SmpPhysics::PlaceFloor(state, fallback).fresh);
	state.floor.reset();
	CHECK(SmpPhysics::PlaceFloor(state, fallback).fresh);
}

TEST_CASE("A claim with no floor to fall back on has it parked far below", "[floorfit]")
{
	SmpPhysics::FloorState state;
	state.sampledAt = kCentre;
	const SmpPhysics::FloorPlacement parked = SmpPhysics::PlaceFloor(state, std::nullopt);
	CHECK(parked.world.translation.z == Approx(kCentre.z - SmpPhysics::kFloorParkDepth));
	CHECK_FALSE(SmpPhysics::PlaceFloor(state, std::nullopt).fresh);
}

TEST_CASE("A very steep fit is held to the steepest floor", "[floorfit]")
{
	// Rise over run 1.15 stays within the step tolerance at this reach.
	const Vec3 normal = NormalOf(FitFloor(kCentre, RingOn(1.15f, 0.0f)));
	CHECK(-normal.x / normal.z == Approx(SmpPhysics::kFloorMaxSlope).margin(1e-5));
}
