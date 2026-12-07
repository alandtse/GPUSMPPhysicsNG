// Unit tests for the hash that tells a moved world body from an unmoved one.

#include "smp/BodyHash.h"

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cstdint>

using SmpPhysics::HashBody;
using SmpPhysics::kBodyPoseFloats;

namespace
{
	std::array<float, kBodyPoseFloats> Pose()
	{
		return { 1, 0, 0, 0, 1, 0, 0, 0, 1, 10, 20, 30 };
	}
}

TEST_CASE("The same body and pose hash the same", "[bodyhash]")
{
	const auto pose = Pose();
	CHECK(HashBody(1000, 2000, pose) == HashBody(1000, 2000, pose));
}

TEST_CASE("A different body, shape or any pose component changes the hash", "[bodyhash]")
{
	const auto pose = Pose();
	const std::uint64_t base = HashBody(1000, 2000, pose);
	CHECK(HashBody(1001, 2000, pose) != base);
	CHECK(HashBody(1000, 2001, pose) != base);
	for (std::size_t index = 0; index < kBodyPoseFloats; ++index) {
		auto moved = pose;
		moved[index] += 0.5f;
		CHECK(HashBody(1000, 2000, moved) != base);
	}
}

TEST_CASE("Swapping two pose components changes the hash", "[bodyhash]")
{
	auto pose = Pose();
	const std::uint64_t base = HashBody(1, 2, pose);
	std::swap(pose[9], pose[10]);
	CHECK(HashBody(1, 2, pose) != base);
}
