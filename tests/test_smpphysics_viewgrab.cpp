// Unit tests for finding the hair or cloth the view is on (src/smp/ViewGrab.cpp).

#include "smp/ViewGrab.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <vector>

using namespace SmpPhysics;
using Catch::Approx;

namespace
{
	constexpr Vec3 kEye{ 0.0f, 0.0f, 100.0f };
	constexpr Vec3 kForward{ 0.0f, 1.0f, 0.0f };

	/** @brief A strand that hangs down past the height of the eye. */
	GrabCandidate MakeStrand(std::uint64_t a_claim, std::uint32_t a_group, int a_bone, float a_x, float a_y, HapticMaterial a_material)
	{
		const Vec3 top{ a_x, a_y, 110.0f };
		return { a_claim, a_group, a_bone, top, { a_x, a_y, 90.0f }, false, a_material, top, top };
	}

	/** @brief A cape of three strands across the view, 20 apart, with the view between two of them. */
	std::vector<GrabCandidate> MakeCape(std::uint64_t a_claim, float a_y)
	{
		std::vector<GrabCandidate> cape;
		for (int strand = 0; strand < 3; ++strand) {
			const float x = static_cast<float>(strand) * 20.0f - 30.0f;
			for (int link = 0; link < 3; ++link) {
				const Vec3 top{ x, a_y, 130.0f - static_cast<float>(link) * 20.0f };
				cape.push_back({ a_claim, static_cast<std::uint32_t>(strand), strand * 3 + link, top, top - Vec3{ 0.0f, 0.0f, 20.0f }, false, HapticMaterial::Cloth, { x, a_y, 130.0f }, top });
			}
		}
		return cape;
	}
}

TEST_CASE("The view takes the nearest hair in front of it, with the locks beside it", "[SmpPhysics]")
{
	const std::vector<GrabCandidate> hair = {
		MakeStrand(1, 0, 0, 1.0f, 120.0f, HapticMaterial::Hair),  // behind the head
		MakeStrand(1, 1, 1, 2.0f, 100.0f, HapticMaterial::Hair),
		MakeStrand(1, 2, 2, -3.0f, 101.0f, HapticMaterial::Hair),
		MakeStrand(1, 3, 3, 9.0f, 100.0f, HapticMaterial::Hair),  // too far to the side
	};
	const auto aim = AimAlongView(hair, kEye, kForward);
	REQUIRE(aim);
	CHECK(aim->along == Approx(100.0f));
	CHECK_FALSE(aim->cloth);
	REQUIRE(aim->strands.size() == 2);
	CHECK(aim->strands[0].index == 1);
	CHECK(aim->strands[1].index == 2);
}

TEST_CASE("The view takes no hair out of reach, behind it or beside it", "[SmpPhysics]")
{
	CHECK_FALSE(AimAlongView({}, kEye, kForward));
	CHECK_FALSE(AimAlongView(std::vector{ MakeStrand(1, 0, 0, 0.0f, kViewReach + 10.0f, HapticMaterial::Hair) }, kEye, kForward));
	CHECK_FALSE(AimAlongView(std::vector{ MakeStrand(1, 0, 0, 0.0f, -20.0f, HapticMaterial::Hair) }, kEye, kForward));
	CHECK_FALSE(AimAlongView(std::vector{ MakeStrand(1, 0, 0, kGrabReach + 1.0f, 50.0f, HapticMaterial::Hair) }, kEye, kForward));
}

TEST_CASE("The view passes a strand marked as not to be held", "[SmpPhysics]")
{
	std::vector<GrabCandidate> hair = { MakeStrand(1, 0, 0, 0.0f, 20.0f, HapticMaterial::Hair), MakeStrand(2, 0, 0, 0.0f, 100.0f, HapticMaterial::Hair) };
	hair[0].bone = -1;
	const auto aim = AimAlongView(hair, kEye, kForward);
	REQUIRE(aim);
	REQUIRE(aim->strands.size() == 1);
	CHECK(aim->strands[0].index == 1);
}

TEST_CASE("The view takes a cape between two strands by both", "[SmpPhysics]")
{
	const auto cape = MakeCape(1, 100.0f);
	const auto aim = AimAlongView(cape, kEye, kForward);
	REQUIRE(aim);
	REQUIRE(aim->cloth);
	CHECK(aim->strands.empty());
	CHECK(aim->along == Approx(100.0f).margin(0.1));
	CHECK(aim->cloth->point.x == Approx(0.0f).margin(0.1));
	REQUIRE(aim->cloth->supports.size() >= 2);
}

TEST_CASE("The view takes a cape by the strand under it", "[SmpPhysics]")
{
	const auto aim = AimAlongView(MakeCape(1, 100.0f), { 10.0f, 0.0f, 100.0f }, kForward);
	REQUIRE(aim);
	CHECK_FALSE(aim->cloth);
	REQUIRE(aim->strands.size() == 1);
}

TEST_CASE("Of a cape and hair the view takes the one in front", "[SmpPhysics]")
{
	auto both = MakeCape(1, 100.0f);
	const std::size_t capeStretches = both.size();
	both.push_back(MakeStrand(2, 0, 0, 0.0f, 60.0f, HapticMaterial::Hair));
	auto aim = AimAlongView(both, kEye, kForward);
	REQUIRE(aim);
	CHECK_FALSE(aim->cloth);
	REQUIRE(aim->strands.size() == 1);
	CHECK(aim->strands[0].index == capeStretches);

	both.back() = MakeStrand(2, 0, 0, 0.0f, 140.0f, HapticMaterial::Hair);
	aim = AimAlongView(both, kEye, kForward);
	REQUIRE(aim);
	CHECK(aim->cloth);
	CHECK(aim->along == Approx(100.0f).margin(0.1));
}

TEST_CASE("Of two capes the view takes the nearer", "[SmpPhysics]")
{
	auto capes = MakeCape(1, 150.0f);
	const auto nearer = MakeCape(2, 90.0f);
	capes.insert(capes.end(), nearer.begin(), nearer.end());
	const auto aim = AimAlongView(capes, kEye, kForward);
	REQUIRE(aim);
	REQUIRE(aim->cloth);
	CHECK(aim->along == Approx(90.0f).margin(0.1));
	for (const ClothSupport& support : aim->cloth->supports)
		CHECK(capes[support.index].claim == 2);
}

TEST_CASE("Hair on the very edge of the view's reach is taken by a strand or not at all", "[SmpPhysics]")
{
	std::size_t taken = 0;
	std::size_t empty = 0;
	for (int step = 0; step < 4000; ++step) {
		const float offset = static_cast<float>(step) * 0.37f;
		const Vec3 eye{ 91234.5f + offset, -48211.3f - offset, 7312.7f };
		const Vec3 forward = Normalized({ 0.31f + offset * 0.001f, 0.92f, -0.21f });
		const Vec3 aside = Normalized(Cross(forward, { 0.0f, 0.0f, 1.0f }));
		const Vec3 top = eye + forward * (40.0f + offset * 0.05f) + aside * (kGrabReach - 0.004f + static_cast<float>(step % 9) * 0.001f);
		const auto aim = AimAlongView(std::vector<GrabCandidate>{ { 1, 0, 0, top, top - Vec3{ 0.0f, 0.0f, 20.0f }, false, HapticMaterial::Hair, top, top } }, eye, forward);
		taken += aim ? 1 : 0;
		empty += aim && aim->strands.empty() && !aim->cloth ? 1 : 0;
	}
	CHECK(taken > 0);
	CHECK(empty == 0);
}
