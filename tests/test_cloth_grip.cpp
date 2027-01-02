// Unit tests for holding the particles of a vertex cloth in a hand (src/smp/ClothGrip.h).

#include "smp/ClothGrip.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <numbers>
#include <optional>
#include <vector>

using namespace SmpPhysics;
using Catch::Approx;

namespace
{
	constexpr std::uint32_t kColumns = 12;
	constexpr std::uint32_t kHem = 19 * kColumns + kColumns / 2;

	std::vector<GrabCandidate> FreeParticles(const ClothSolverMesh& a_mesh)
	{
		std::vector<GrabCandidate> candidates;
		for (std::uint32_t index = 0; index < a_mesh.particles.size(); ++index) {
			const Vec3& position = a_mesh.particles[index].position;
			if (a_mesh.particles[index].inverseMass > 0.0f)
				candidates.push_back({ .group = index, .bone = static_cast<int>(index), .start = position, .end = position });
		}
		return candidates;
	}
}

TEST_CASE("A hand takes the cloth nearest the point it holds and turns it with itself", "[smpphysics][clothgrip]")
{
	const ClothSolverMesh cape = BuildHangingSheet(kColumns, 20, 4.0f, 1.0f, 0.0f);
	const Vec3 hem = cape.particles[kHem].position;
	const Vec3 point = hem + Vec3{ 0.5f, 0.0f, 6.0f };
	ClothHand hand{ 1, { {}, point }, point };
	CHECK(GripCloth({ 1, {}, hem + Vec3{ 0.0f, 0.0f, kClothGripReach + 1.0f } }, FreeParticles(cape)).particles.empty());

	ClothGrip grip = GripCloth(hand, FreeParticles(cape));
	REQUIRE(grip.particles.size() == kMaxGrabPinsPerHand);
	CHECK(grip.particles.front().index == kHem);
	std::vector<ClothSwing> swings;
	CarryCloth(grip, hand.hand, swings);
	CHECK(Length(swings.front().target - hem) < 0.01f);
	CHECK(Length(*swings.front().start - hem) < 0.01f);

	swings.clear();
	hand.hand.rotation = FromAxisAngle({ 0.0f, 0.0f, 1.0f }, 0.5f * std::numbers::pi_v<float>);
	CarryCloth(grip, hand.hand, swings);
	CHECK(swings.front().start->x == Approx(hem.x));
	for (const ClothSwing& swing : swings) {
		const Vec3 before = cape.particles[swing.index].position - point;
		CHECK(Length(swing.target - point - Vec3{ -before.y, before.x, before.z }) < 0.01f);
	}
}

TEST_CASE("The nearest point of a cloth is found, and none of an empty one", "[smpphysics][clothgrip]")
{
	const std::vector<Vec3> points{ { 10.0f, 0.0f, 0.0f }, { 0.0f, 3.0f, 0.0f }, { 0.0f, 0.0f, -7.0f } };
	const std::optional<Vec3> nearest = NearestPoint(points, { 0.0f, 1.0f, -1.0f });
	REQUIRE(nearest.has_value());
	CHECK(Length(*nearest - points[1]) == 0.0f);
	CHECK_FALSE(NearestPoint({}, {}).has_value());
}

TEST_CASE("Two hands on the same spot of a cloth never hold the same particle", "[smpphysics][clothgrip]")
{
	const ClothSolverMesh cape = BuildHangingSheet(kColumns, 20, 4.0f, 1.0f, 0.0f);
	const Vec3 hem = cape.particles[kHem].position;
	const ClothGrip left = GripCloth({ 0, {}, hem }, FreeParticles(cape));
	const ClothGrip right = GripCloth({ 1, {}, hem }, FreeParticles(cape), { &left, 1 });
	REQUIRE(right.particles.size() == kMaxGrabPinsPerHand);
	for (const ClothGrip::Particle& particle : right.particles)
		CHECK(std::ranges::find(left.particles, particle.index, &ClothGrip::Particle::index) == left.particles.end());
}
