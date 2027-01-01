// Unit tests for the strand grab's grip tracking and strand pick (src/smp/StrandGrab.cpp).

#include "smp/StrandGrab.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <initializer_list>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

using namespace SmpPhysics;
using Catch::Approx;

namespace
{
	/** @brief A shape that is the single segment a_start to a_end, with no side preference. */
	GrabHandShape MakeGrabLine(const Vec3& a_start, const Vec3& a_end)
	{
		GrabHandShape shape;
		shape.segments[0] = { a_start, a_end };
		shape.segmentCount = 1;
		shape.palm = a_start;
		return shape;
	}
}

TEST_CASE("The pick takes each strand in reach, nearest first, with the nearest point of it", "[SmpPhysics]")
{
	const Vec3 palm{ 0.0f, 0.0f, 0.0f };
	const Vec3 tip{ 10.0f, 0.0f, 0.0f };
	const std::vector<GrabCandidate> candidates = {
		{ 7, 1, 3, { 4.0f, 4.0f, -10.0f }, { 4.0f, 4.0f, 10.0f } },    // 4 from the line
		{ 7, 2, 4, { 5.0f, 2.0f, -10.0f }, { 5.0f, 2.0f, 10.0f } },    // 2 from the line, crossing at its middle
		{ 9, 1, 1, { -3.0f, 0.0f, -2.0f }, { -3.0f, 0.0f, 2.0f } },    // 3 behind the palm
		{ 9, 2, 2, { 5.0f, 30.0f, -10.0f }, { 5.0f, 30.0f, 10.0f } },  // far
	};

	const auto picks = PickGrabCandidates(candidates, MakeGrabLine(palm, tip), kGrabReach, kMaxGrabPinsPerHand);
	REQUIRE(picks.size() == 3);
	REQUIRE(picks[0].index == 1);
	REQUIRE(picks[0].distance == Approx(2.0f));
	REQUIRE(picks[0].point.x == Approx(5.0f));
	REQUIRE(picks[0].point.y == Approx(2.0f));
	REQUIRE(picks[0].point.z == Approx(0.0f).margin(1e-4f));
	REQUIRE(picks[1].index == 2);
	REQUIRE(picks[2].index == 0);

	REQUIRE(PickGrabCandidates(candidates, MakeGrabLine(palm, tip), 1.0f, kMaxGrabPinsPerHand).empty());
	REQUIRE(PickGrabCandidates({}, MakeGrabLine(palm, tip), kGrabReach, kMaxGrabPinsPerHand).empty());
	REQUIRE(PickGrabCandidates(candidates, MakeGrabLine(palm, tip), kGrabReach, 0).empty());
}

TEST_CASE("The pick holds each strand once, by its nearest stretch", "[SmpPhysics]")
{
	const Vec3 palm{ 0.0f, 0.0f, 0.0f };
	const Vec3 tip{ 10.0f, 0.0f, 0.0f };
	const std::vector<GrabCandidate> candidates = {
		{ 5, 1, 10, { 5.0f, 3.0f, 0.0f }, { 5.0f, 3.0f, 20.0f } },    // strand 1 of claim 5, 3 away
		{ 5, 1, 11, { 5.0f, 1.0f, 0.0f }, { 5.0f, 1.0f, -20.0f } },   // the next stretch of it, 1 away
		{ 5, 2, 12, { 6.0f, -2.0f, 0.0f }, { 6.0f, -2.0f, 20.0f } },  // another strand of the claim
		{ 6, 1, 13, { 4.0f, 4.0f, 0.0f }, { 4.0f, 4.0f, 20.0f } },    // the same group number in another claim
	};
	const auto picks = PickGrabCandidates(candidates, MakeGrabLine(palm, tip), kGrabReach, kMaxGrabPinsPerHand);
	REQUIRE(picks.size() == 3);
	REQUIRE(picks[0].index == 1);
	REQUIRE(picks[1].index == 2);
	REQUIRE(picks[2].index == 3);
}

TEST_CASE("The pick catches a strand that the line only passes beside, and stops at the hand's limit", "[SmpPhysics]")
{
	std::vector<GrabCandidate> candidates = { { 1, 1, 0, { 5.0f, 3.0f, 0.0f }, { 5.0f, 3.0f, 40.0f } } };
	const auto beside = PickGrabCandidates(candidates, MakeGrabLine({ 0.0f, 0.0f, 0.0f }, { 10.0f, 0.0f, 0.0f }), kGrabReach, kMaxGrabPinsPerHand);
	REQUIRE(beside.size() == 1);
	REQUIRE(beside[0].point.z == Approx(0.0f).margin(1e-4f));
	REQUIRE(beside[0].distance == Approx(3.0f));

	candidates.clear();
	for (std::uint32_t strand = 0; strand < 12; ++strand)
		candidates.push_back({ 1, strand, static_cast<int>(strand), { 5.0f, 0.1f * static_cast<float>(strand), 0.0f }, { 5.0f, 0.1f * static_cast<float>(strand), 20.0f } });
	const auto capped = PickGrabCandidates(candidates, MakeGrabLine({ 0.0f, 0.0f, 0.0f }, { 10.0f, 0.0f, 0.0f }), kGrabReach, kMaxGrabPinsPerHand);
	REQUIRE(capped.size() == kMaxGrabPinsPerHand);
	REQUIRE(capped[0].index == 0);
	REQUIRE(capped[1].index == 1);
}

TEST_CASE("The pick breaks a tie by claim then bone, whatever the listing order", "[SmpPhysics]")
{
	const Vec3 palm{ 0.0f, 0.0f, 0.0f };
	const Vec3 tip{ 10.0f, 0.0f, 0.0f };
	const GrabCandidate a{ 5, 1, 2, { 5.0f, 2.0f, -5.0f }, { 5.0f, 2.0f, 5.0f } };
	const GrabCandidate b{ 5, 2, 1, { 5.0f, -2.0f, -5.0f }, { 5.0f, -2.0f, 5.0f } };
	const GrabCandidate c{ 4, 3, 9, { 5.0f, 0.0f, 2.0f }, { 5.0f, 0.0f, 12.0f } };

	const std::vector<GrabCandidate> forward = { a, b, c };
	const std::vector<GrabCandidate> backward = { c, b, a };
	const auto first = PickGrabCandidates(forward, MakeGrabLine(palm, tip), kGrabReach, 3);
	const auto second = PickGrabCandidates(backward, MakeGrabLine(palm, tip), kGrabReach, 3);
	REQUIRE(first.size() == 3);
	REQUIRE(second.size() == 3);
	REQUIRE(forward[first[0].index].claim == 4);
	REQUIRE(backward[second[0].index].claim == 4);
	REQUIRE(forward[first[1].index].bone == 1);
	REQUIRE(backward[second[1].index].bone == 1);
	REQUIRE(forward[first[2].index].bone == 2);
	REQUIRE(backward[second[2].index].bone == 2);
}

TEST_CASE("The pick ignores non-finite points and unusable bones", "[SmpPhysics]")
{
	const float nan = std::numeric_limits<float>::quiet_NaN();
	const std::vector<GrabCandidate> candidates = {
		{ 1, 1, 0, { nan, 0.0f, 0.0f }, { 5.0f, 0.0f, 5.0f } },
		{ 1, 2, -1, { 5.0f, 0.0f, -5.0f }, { 5.0f, 0.0f, 5.0f } },
	};
	REQUIRE(PickGrabCandidates(candidates, MakeGrabLine({ 0.0f, 0.0f, 0.0f }, { 10.0f, 0.0f, 0.0f }), kGrabReach, kMaxGrabPinsPerHand).empty());
	REQUIRE(PickGrabCandidates(candidates, MakeGrabLine({ nan, 0.0f, 0.0f }, { 10.0f, 0.0f, 0.0f }), kGrabReach, kMaxGrabPinsPerHand).empty());
}

TEST_CASE("HIGGS is disabled on a hand over hair and given back when it leaves", "[SmpPhysics]")
{
	REQUIRE(DecideHiggsHand(true, false, false) == HiggsHandAction::Disable);
	REQUIRE(DecideHiggsHand(true, false, true) == HiggsHandAction::None);
	REQUIRE(DecideHiggsHand(false, false, true) == HiggsHandAction::Enable);
	REQUIRE(DecideHiggsHand(false, false, false) == HiggsHandAction::None);
}

TEST_CASE("A hand HIGGS holds an object in is left alone, and handed back if it had been disabled", "[SmpPhysics]")
{
	REQUIRE(DecideHiggsHand(true, true, false) == HiggsHandAction::None);
	REQUIRE(DecideHiggsHand(true, true, true) == HiggsHandAction::Enable);
}

TEST_CASE("A held strand is dropped once it has stayed too far from the hand for long enough", "[SmpPhysics]")
{
	float seconds = 0.0f;
	REQUIRE_FALSE(ShouldDropGrab(kGrabDropDistance - 1.0f, 1.0f, seconds));
	REQUIRE(seconds == Approx(0.0f));
	REQUIRE_FALSE(ShouldDropGrab(kGrabDropDistance + 1.0f, kGrabDropSeconds * 0.4f, seconds));
	REQUIRE_FALSE(ShouldDropGrab(kGrabDropDistance + 1.0f, kGrabDropSeconds * 0.4f, seconds));
	REQUIRE(ShouldDropGrab(kGrabDropDistance + 1.0f, kGrabDropSeconds * 0.4f, seconds));
}

TEST_CASE("A strand that comes back in range starts its drop timer again", "[SmpPhysics]")
{
	float seconds = 0.0f;
	REQUIRE_FALSE(ShouldDropGrab(kGrabDropDistance + 5.0f, kGrabDropSeconds * 0.9f, seconds));
	REQUIRE_FALSE(ShouldDropGrab(kGrabDropDistance - 5.0f, 1.0f, seconds));
	REQUIRE(seconds == Approx(0.0f));
	REQUIRE_FALSE(ShouldDropGrab(kGrabDropDistance + 5.0f, kGrabDropSeconds * 0.9f, seconds));
	REQUIRE_FALSE(ShouldDropGrab(std::numeric_limits<float>::quiet_NaN(), 1.0f, seconds));
	REQUIRE(seconds == Approx(0.0f));
}

TEST_CASE("A strand across the palm cast is hit at the distance along the normal where it crosses", "[SmpPhysics]")
{
	const Vec3 palm{ 0.0f, 0.0f, 0.0f };
	const Vec3 normal{ 0.0f, 1.0f, 0.0f };
	const auto hit = PalmCastHit(palm, normal, { -5.0f, 4.0f, 0.0f }, { 5.0f, 4.0f, 0.0f });
	REQUIRE(hit.has_value());
	REQUIRE(*hit == Approx(4.0f));
}

TEST_CASE("A strand beside or beyond the palm cast is not hit", "[SmpPhysics]")
{
	const Vec3 palm{ 0.0f, 0.0f, 0.0f };
	const Vec3 normal{ 0.0f, 1.0f, 0.0f };
	REQUIRE_FALSE(PalmCastHit(palm, normal, { kHiggsSelectRadius + 1.0f, 0.0f, -5.0f }, { kHiggsSelectRadius + 1.0f, 0.0f, 5.0f }).has_value());
	REQUIRE_FALSE(PalmCastHit(palm, normal, { -5.0f, kHiggsSelectDistance + kHiggsSelectRadius + 1.0f, 0.0f }, { 5.0f, kHiggsSelectDistance + kHiggsSelectRadius + 1.0f, 0.0f }).has_value());
	REQUIRE_FALSE(PalmCastHit(palm, normal, { 0.0f, -10.0f, kHiggsSelectRadius + 2.0f }, { 0.0f, -5.0f, kHiggsSelectRadius + 2.0f }).has_value());
}

TEST_CASE("A thick target is hit from farther to the side", "[SmpPhysics]")
{
	const Vec3 palm{ 0.0f, 0.0f, 0.0f };
	const Vec3 normal{ 0.0f, 1.0f, 0.0f };
	const Vec3 start{ kHiggsSelectRadius + 3.0f, 3.0f, -5.0f };
	const Vec3 end{ kHiggsSelectRadius + 3.0f, 3.0f, 5.0f };
	REQUIRE_FALSE(PalmCastHit(palm, normal, start, end).has_value());
	REQUIRE(PalmCastHit(palm, normal, start, end, 3.5f).has_value());
}

TEST_CASE("HIGGS's own cast settings replace the defaults, within limits", "[SmpPhysics]")
{
	const HiggsCast defaults = MakeHiggsCast(std::nullopt, std::nullopt);
	REQUIRE(defaults.radius == Approx(kHiggsSelectRadius));
	REQUIRE(defaults.distance == Approx(kHiggsSelectDistance));

	const HiggsCast set = MakeHiggsCast(0.08, 0.15);
	REQUIRE(set.radius == Approx(0.08f * kUnitsPerMetre));
	REQUIRE(set.distance == Approx(0.15f * kUnitsPerMetre));

	const HiggsCast large = MakeHiggsCast(5.0, 1.0e300);
	REQUIRE(large.radius == Approx(kMaxHiggsSelectRadius));
	REQUIRE(large.distance == Approx(kMaxHiggsSelectDistance));

	const HiggsCast unusable = MakeHiggsCast(-1.0, std::numeric_limits<double>::quiet_NaN());
	REQUIRE(unusable.radius == Approx(kHiggsSelectRadius));
	REQUIRE(unusable.distance == Approx(kHiggsSelectDistance));
}

TEST_CASE("A larger HIGGS cast hits a target the default one misses", "[SmpPhysics]")
{
	const Vec3 palm{ 0.0f, 0.0f, 0.0f };
	const Vec3 normal{ 0.0f, 1.0f, 0.0f };
	const HiggsCast cast = MakeHiggsCast(0.08, 0.15);
	const Vec3 start{ -5.0f, 14.0f, 0.0f };
	const Vec3 end{ 5.0f, 14.0f, 0.0f };
	REQUIRE_FALSE(PalmCastHit(palm, normal, start, end).has_value());
	REQUIRE(PalmCastHit(palm, normal, start, end, 0.0f, cast).has_value());
}

TEST_CASE("Hair past the closing hand is caught within HIGGS's cast, and only in front of the palm", "[SmpPhysics]")
{
	const Vec3 palm{ 0.0f, 0.0f, 0.0f };
	const Vec3 normal{ 0.0f, 1.0f, 0.0f };
	const Vec3 fingers{ 0.0f, 0.0f, 1.0f };
	const HiggsCast cast = MakeHiggsCast(0.08, 0.15);
	const std::vector<GrabCandidate> candidates{
		{ 1, 0, 0, { -5.0f, 12.0f, 2.0f }, { 5.0f, 12.0f, 2.0f } },
		{ 1, 1, 1, { -5.0f, -4.0f, 2.0f }, { 5.0f, -4.0f, 2.0f } },
	};
	REQUIRE(PickGrabCandidates(candidates, MakeHandGrabShape(palm, normal, fingers), kGrabReach, kMaxGrabPinsPerHand).empty());
	const auto picks = PickGrabCandidates(candidates, MakeHandGrabShape(palm, normal, fingers, cast.distance), cast.radius, kMaxGrabPinsPerHand);
	REQUIRE(picks.size() == 1);
	REQUIRE(picks[0].index == 0);
}

TEST_CASE("A hand is past a strand's length only when the strand has a root to measure from", "[SmpPhysics]")
{
	const Vec3 root{ 0.0f, 0.0f, 0.0f };
	REQUIRE(HoldOverreach({ 0.0f, 0.0f, 30.0f }, root, 20.0f) == Approx(10.0f));
	REQUIRE(HoldOverreach({ 0.0f, 0.0f, 15.0f }, root, 20.0f) == Approx(-5.0f));
	REQUIRE(HoldOverreach({ 0.0f, 0.0f, 30.0f }, root, 0.0f) == Approx(0.0f));
}

TEST_CASE("The palm is pointed at hair unless a body part is clearly nearer", "[SmpPhysics]")
{
	REQUIRE(DecidePalmTarget(std::nullopt, std::nullopt) == PalmTarget::None);
	REQUIRE(DecidePalmTarget(std::nullopt, 3.0f) == PalmTarget::None);
	REQUIRE(DecidePalmTarget(4.0f, std::nullopt) == PalmTarget::Hair);
	REQUIRE(DecidePalmTarget(4.0f, 2.0f) == PalmTarget::Hair);
	REQUIRE(DecidePalmTarget(4.0f, 4.0f + kHairOverBodyMargin) == PalmTarget::Hair);
	REQUIRE(DecidePalmTarget(5.0f, 5.0f - kHairOverBodyMargin - 0.5f) == PalmTarget::Other);
	REQUIRE(DecidePalmTarget(6.0f, 0.0f) == PalmTarget::Other);
}

TEST_CASE("A palm on hair keeps it while the hair drifts a little past a body part", "[SmpPhysics]")
{
	const float body = 1.0f;
	const float drifted = body + 0.5f * (kHairOverBodyMargin + kHairKeepMargin);
	REQUIRE(DecidePalmTarget(drifted, body, PalmTarget::Hair) == PalmTarget::Hair);
	REQUIRE(DecidePalmTarget(drifted, body, PalmTarget::Other) == PalmTarget::Other);
	REQUIRE(DecidePalmTarget(drifted, body, PalmTarget::None) == PalmTarget::Other);
	REQUIRE(DecidePalmTarget(body + kHairKeepMargin + 0.5f, body, PalmTarget::Hair) == PalmTarget::Other);
	REQUIRE(DecidePalmTarget(std::nullopt, body, PalmTarget::Hair) == PalmTarget::None);
	REQUIRE(DecidePalmTarget(body + kClothOverBodyMargin, body, PalmTarget::None, HapticMaterial::Cloth) == PalmTarget::Hair);
	REQUIRE(DecidePalmTarget(body + kClothOverBodyMargin + 0.5f, body, PalmTarget::Hair, HapticMaterial::Cloth) == PalmTarget::Other);
}

TEST_CASE("A hand catches hair in the curl of its fingers and along them, and not hair behind the palm", "[SmpPhysics]")
{
	// Palm at the origin facing +Y, fingers along +Z.
	const GrabHandShape hand = MakeHandGrabShape({ 0.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }, { 0.0f, 0.0f, 1.0f });
	const std::vector<GrabCandidate> candidates = {
		{ 1, 1, 0, { -10.0f, 2.0f, 3.0f }, { 10.0f, 2.0f, 3.0f } },    // across the fingers, inside the curl
		{ 1, 2, 1, { -10.0f, 1.0f, 6.0f }, { 10.0f, 1.0f, 6.0f } },    // across the fingertips
		{ 1, 3, 2, { -10.0f, -4.0f, 3.0f }, { 10.0f, -4.0f, 3.0f } },  // behind the palm, 4 away
		{ 1, 4, 3, { -10.0f, 4.0f, 3.0f }, { 10.0f, 4.0f, 3.0f } },    // in front of the palm, 4 away
	};
	const auto picks = PickGrabCandidates(candidates, hand, kGrabReach, kMaxGrabPinsPerHand);
	REQUIRE(picks.size() == 3);
	REQUIRE(picks[0].index == 1);
	REQUIRE(picks[1].index == 0);
	REQUIRE(picks[2].index == 3);
	for (const GrabPick& pick : picks)
		REQUIRE(pick.index != 2);
}

TEST_CASE("Hair that clips the fingers counts, and hair behind the hand does not", "[SmpPhysics]")
{
	const GrabHandShape hand = MakeHandGrabShape({ 0.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }, { 0.0f, 0.0f, 1.0f });
	const auto picked = [&](float a_y, float a_z) {
		const std::vector<GrabCandidate> candidates = { { 1, 1, 0, { -10.0f, a_y, a_z }, { 10.0f, a_y, a_z } } };
		return PickGrabCandidates(candidates, hand, kGrabReach, kMaxGrabPinsPerHand).size();
	};
	REQUIRE(picked(0.0f, 3.0f) == 1);
	REQUIRE(picked(-kGrabFingerThickness + 0.1f, 3.0f) == 1);
	REQUIRE(picked(-kGrabFingerThickness - 0.1f, 3.0f) == 0);
	REQUIRE(picked(-2.0f, 3.0f) == 0);
}

TEST_CASE("Hair past the fingertips or behind the wrist end does not count", "[SmpPhysics]")
{
	const GrabHandShape hand = MakeHandGrabShape({ 0.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }, { 0.0f, 0.0f, 1.0f });
	const auto picked = [&](float a_z) {
		const std::vector<GrabCandidate> candidates = { { 1, 1, 0, { -10.0f, 1.0f, a_z }, { 10.0f, 1.0f, a_z } } };
		return PickGrabCandidates(candidates, hand, kGrabReach, kMaxGrabPinsPerHand).size();
	};
	REQUIRE(picked(kGrabFingerLength) == 1);
	REQUIRE(picked(kGrabFingerLength + kGrabTipSlack - 0.1f) == 1);
	REQUIRE(picked(kGrabFingerLength + kGrabTipSlack + 0.1f) == 0);
	REQUIRE(picked(-kGrabWristSlack + 0.1f) == 1);
	REQUIRE(picked(-kGrabWristSlack - 0.1f) == 0);
}

TEST_CASE("A strand that runs from behind the hand to its palm side is caught by the part on the palm side", "[SmpPhysics]")
{
	const GrabHandShape hand = MakeHandGrabShape({ 0.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }, { 0.0f, 0.0f, 1.0f });
	const std::vector<GrabCandidate> candidates = { { 1, 1, 0, { 0.0f, -8.0f, 3.0f }, { 0.0f, 3.0f, 3.0f } } };
	const auto picks = PickGrabCandidates(candidates, hand, kGrabReach, kMaxGrabPinsPerHand);
	REQUIRE(picks.size() == 1);
	REQUIRE(picks[0].point.y >= -kGrabFingerThickness - 1e-4f);
}

TEST_CASE("A hand shape with a bad point or no segments picks nothing", "[SmpPhysics]")
{
	const float nan = std::numeric_limits<float>::quiet_NaN();
	const std::vector<GrabCandidate> candidates = { { 1, 1, 0, { -10.0f, 1.0f, 3.0f }, { 10.0f, 1.0f, 3.0f } } };
	REQUIRE(PickGrabCandidates(candidates, MakeHandGrabShape({ nan, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }, { 0.0f, 0.0f, 1.0f }), kGrabReach, kMaxGrabPinsPerHand).empty());
	REQUIRE(PickGrabCandidates(candidates, GrabHandShape{}, kGrabReach, kMaxGrabPinsPerHand).empty());
}

TEST_CASE("A strand hdtSMP64 simulates is a separate strand from a claim with the same id and group", "[SmpPhysics]")
{
	const Vec3 palm{ 0.0f, 0.0f, 0.0f };
	const Vec3 tip{ 10.0f, 0.0f, 0.0f };
	GrabCandidate own{ 7, 1, 3, { 4.0f, 1.0f, -10.0f }, { 4.0f, 1.0f, 10.0f } };
	GrabCandidate external{ 7, 1, 3, { 5.0f, 2.0f, -10.0f }, { 5.0f, 2.0f, 10.0f }, true };
	const std::vector<GrabCandidate> candidates = { external, own };

	const auto picks = PickGrabCandidates(candidates, MakeGrabLine(palm, tip), kGrabReach, kMaxGrabPinsPerHand);
	REQUIRE(picks.size() == 2);
	REQUIRE(picks[0].index == 1);
	REQUIRE(picks[1].index == 0);

	const std::vector<GrabCandidate> tied = { { 7, 1, 3, { 5.0f, 1.0f, -10.0f }, { 5.0f, 1.0f, 10.0f }, true }, { 7, 2, 3, { 5.0f, 1.0f, -10.0f }, { 5.0f, 1.0f, 10.0f } } };
	const auto ties = PickGrabCandidates(tied, MakeGrabLine(palm, tip), kGrabReach, kMaxGrabPinsPerHand);
	REQUIRE(ties.size() == 2);
	REQUIRE(ties[0].index == 1);
}

TEST_CASE("A strand the hand pulls past its own length is dropped after a short time", "[SmpPhysics]")
{
	float seconds = 0.0f;
	REQUIRE_FALSE(ShouldDropOverreach(kGrabOverreachSlack - 1.0f, 1.0f, seconds));
	REQUIRE_FALSE(ShouldDropOverreach(kGrabOverreachSlack + 1.0f, kGrabOverreachSeconds * 0.6f, seconds));
	REQUIRE(ShouldDropOverreach(kGrabOverreachSlack + 1.0f, kGrabOverreachSeconds * 0.6f, seconds));

	seconds = 0.0f;
	REQUIRE_FALSE(ShouldDropOverreach(kGrabOverreachSlack + 5.0f, kGrabOverreachSeconds * 0.9f, seconds));
	REQUIRE_FALSE(ShouldDropOverreach(0.0f, 1.0f, seconds));
	REQUIRE_FALSE(ShouldDropOverreach(kGrabOverreachSlack + 5.0f, kGrabOverreachSeconds * 0.9f, seconds));
	REQUIRE_FALSE(ShouldDropOverreach(std::numeric_limits<float>::quiet_NaN(), 1.0f, seconds));
}

namespace
{
	/** @brief A strand of a_lengths.size() stretches hanging straight down from a_top; a_toRoot is how far above that the point is that it hangs from. */
	void HangStrand(std::vector<GrabCandidate>& a_out, std::uint32_t a_group, const Vec3& a_top, std::initializer_list<float> a_lengths, HapticMaterial a_feel, std::uint64_t a_claim = 1, float a_toRoot = 0.0f)
	{
		const Vec3 root = a_top + Vec3{ 0.0f, 0.0f, a_toRoot };
		Vec3 top = a_top;
		for (const float length : a_lengths) {
			const Vec3 bottom = top - Vec3{ 0.0f, 0.0f, length };
			a_out.push_back({ a_claim, a_group, static_cast<int>(a_out.size()), top, bottom, true, a_feel, root, bottom });
			top = bottom;
		}
	}

	/** @brief The free bones of a banner of 3 columns, hanging in the plane y = 0 from its pinned top row at the origin. */
	std::vector<GrabCandidate> HangBanner(float a_across, float a_down)
	{
		std::vector<GrabCandidate> bones;
		for (int row = 1; row < 8; ++row) {
			for (int column = 0; column < 3; ++column) {
				const Vec3 bone{ a_across * static_cast<float>(column), 0.0f, -a_down * static_cast<float>(row) };
				const auto index = static_cast<std::uint32_t>(bones.size());
				bones.push_back({ 5, index, static_cast<int>(index), bone, bone, true, HapticMaterial::Banner, bone, bone });
			}
		}
		return bones;
	}

	/** @brief A hand as thick as one fitted in game, with its fingers up. */
	HandLine HandAt(const Vec3& a_wrist) { return { a_wrist, a_wrist + Vec3{ 0.0f, 0.0f, kHandLength }, 1.5f }; }

	bool Touches(const std::vector<GrabCandidate>& a_candidates, const Vec3& a_wrist, std::optional<HapticMaterial> a_touching = std::nullopt) { return FindTouch(a_candidates, HandAt(a_wrist), a_touching).has_value(); }
}

TEST_CASE("A hand on a cape touches it between its strands, and leaves it farther off than it came to it", "[SmpPhysics]")
{
	std::vector<GrabCandidate> cape;
	for (std::uint32_t strand = 0; strand < 3; ++strand)
		HangStrand(cape, strand, { 24.0f * static_cast<float>(strand), 0.0f, 90.0f }, { 15.0f, 15.0f, 15.0f, 15.0f, 15.0f, 15.0f }, HapticMaterial::Cloth);
	for (float across = 0.0f; across <= 48.0f; across += 1.5f) {
		INFO("across " << across);
		REQUIRE(Touches(cape, { across, 3.5f, 34.0f }));
		REQUIRE_FALSE(Touches(cape, { across, 6.0f, 34.0f }));
		REQUIRE(Touches(cape, { across, 6.0f, 34.0f }, HapticMaterial::Cloth));
		REQUIRE_FALSE(Touches(cape, { across, 8.0f, 34.0f }, HapticMaterial::Cloth));
		REQUIRE_FALSE(Touches(cape, { across, 6.0f, 34.0f }, HapticMaterial::Hair));
	}
	REQUIRE_FALSE(Touches(cape, { 56.0f, 0.0f, 34.0f }));
	const auto beside = FindTouch(cape, HandAt({ 22.0f, 0.0f, 34.0f }), std::nullopt);
	REQUIRE(beside.has_value());
	REQUIRE(cape[beside->index].group == 1);
}

TEST_CASE("A hand inside a robe is felt on the cloth and not in the middle between its strands", "[SmpPhysics]")
{
	constexpr int count = 13;
	constexpr float radius = 15.0f;
	std::vector<GrabCandidate> robe;
	const auto at = [](float a_strand, float a_radius) { const float angle = 6.2832f * a_strand / static_cast<float>(count); return Vec3{ a_radius * std::cos(angle), a_radius * std::sin(angle), 0.0f }; };
	for (int strand = 0; strand < count; ++strand)
		HangStrand(robe, static_cast<std::uint32_t>(strand), at(static_cast<float>(strand), radius) + Vec3{ 0.0f, 0.0f, 50.0f }, { 12.0f, 12.0f, 12.0f, 12.0f }, HapticMaterial::Cloth);
	for (float strand = 0.0f; strand < static_cast<float>(count); strand += 0.25f) {
		INFO("at strand " << strand);
		REQUIRE(Touches(robe, at(strand, 13.0f) + Vec3{ 0.0f, 0.0f, 15.0f }));
		REQUIRE_FALSE(Touches(robe, at(strand, 8.0f) + Vec3{ 0.0f, 0.0f, 15.0f }));
	}
	REQUIRE_FALSE(Touches(robe, { 0.0f, 0.0f, 15.0f }));
}

TEST_CASE("A hand anywhere on a banner touches it, for nearly every size of banner in use", "[SmpPhysics]")
{
	for (const auto& [across, down] : { std::pair{ 48.0f, 22.9f }, std::pair{ 55.7f, 7.6f }, std::pair{ 55.7f, 36.6f }, std::pair{ 64.3f, 36.6f }, std::pair{ 85.9f, 21.7f }, std::pair{ 16.3f, 36.7f } }) {
		const std::vector<GrabCandidate> banner = HangBanner(across, down);
		for (float x = 2.0f; x <= 2.0f * across - 2.0f; x += 3.1f) {
			for (float z = -down - kHandLength; z >= -7.0f * down; z -= 3.7f) {
				INFO("cell " << across << " x " << down << ", hand at " << x << ", " << z);
				std::vector<GrabCandidate> listed = banner;
				std::erase_if(listed, [&](const GrabCandidate& a_bone) { return Length(a_bone.start - Vec3{ x, 1.0f, z + 0.5f * kHandLength }) > kHdtQueryRadius; });
				REQUIRE(Touches(listed, { x, 3.5f, z }));
			}
		}
		REQUIRE_FALSE(Touches(banner, { across * 0.5f, 6.0f, -2.5f * down }));
	}
}

TEST_CASE("hdtSMP64 is asked for strands as far off as any material spans", "[SmpPhysics]")
{
	for (const HapticMaterial material : { HapticMaterial::Hair, HapticMaterial::Cloth, HapticMaterial::Banner }) {
		REQUIRE(FeelOf(material).sheetSpan <= kHdtQueryRadius);
		REQUIRE(FeelOf(material).touchReach < FeelOf(material).leaveReach);
	}
}

TEST_CASE("Locks of hair are felt in and close beside, not across a parting or a neck", "[SmpPhysics]")
{
	std::vector<GrabCandidate> hair;
	HangStrand(hair, 0, { 0.0f, 0.0f, 40.0f }, { 10.0f, 10.0f, 10.0f }, HapticMaterial::Hair);
	HangStrand(hair, 1, { 7.0f, 0.0f, 40.0f }, { 10.0f, 10.0f, 10.0f }, HapticMaterial::Hair);
	HangStrand(hair, 2, { 22.0f, 0.0f, 40.0f }, { 10.0f, 10.0f, 10.0f }, HapticMaterial::Hair);
	REQUIRE(Touches(hair, { 3.5f, 2.0f, 20.0f }));
	REQUIRE_FALSE(Touches(hair, { 14.5f, 0.0f, 20.0f }));
}

TEST_CASE("Skirt panels are felt; simulated body parts and the player's own gear are not", "[SmpPhysics]")
{
	const auto felt = [](std::initializer_list<float> a_lengths, float a_toRoot) {
		std::vector<GrabCandidate> strand;
		HangStrand(strand, 0, { 0.0f, 0.0f, 40.0f }, a_lengths, HapticMaterial::Cloth, 1, a_toRoot);
		return Touches(strand, { 0.0f, 0.0f, 26.0f });
	};
	// As hdtSMP64 lists them, from the pinned bone down, and as a claim does, from the first bone that moves.
	REQUIRE(felt({ 5.7f, 5.7f, 5.6f }, 0.0f));
	REQUIRE(felt({ 5.7f, 5.6f, 2.8f }, 5.7f));
	REQUIRE_FALSE(felt({ 3.3f, 3.9f, 5.9f }, 0.0f));
	REQUIRE_FALSE(felt({ 3.9f, 3.9f, 2.0f }, 3.3f));
	REQUIRE_FALSE(felt({ 28.8f }, 0.0f));

	std::vector<GrabCandidate> own;
	HangStrand(own, 0, { 0.0f, 0.0f, 40.0f }, { 15.0f, 15.0f, 15.0f }, HapticMaterial::Cloth);
	REQUIRE(Touches(own, { 0.0f, 0.0f, 20.0f }));
	for (GrabCandidate& stretch : own)
		stretch.worn = true;
	REQUIRE_FALSE(Touches(own, { 0.0f, 0.0f, 20.0f }));
}

TEST_CASE("Two garments close together are not joined into one surface", "[SmpPhysics]")
{
	std::vector<GrabCandidate> two;
	HangStrand(two, 0, { 0.0f, 0.0f, 90.0f }, { 20.0f, 20.0f, 20.0f }, HapticMaterial::Cloth, 1);
	HangStrand(two, 0, { 24.0f, 0.0f, 90.0f }, { 20.0f, 20.0f, 20.0f }, HapticMaterial::Cloth, 2);
	REQUIRE_FALSE(Touches(two, { 12.0f, 0.0f, 44.0f }));
}

TEST_CASE("A touch ignores points that are not finite and strands that share a point", "[SmpPhysics]")
{
	const float nan = std::numeric_limits<float>::quiet_NaN();
	std::vector<GrabCandidate> strands;
	HangStrand(strands, 0, { 0.0f, 0.0f, 40.0f }, { 15.0f, 15.0f, 15.0f }, HapticMaterial::Cloth);
	HangStrand(strands, 1, { 0.0f, 0.0f, 40.0f }, { 15.0f, 15.0f, 15.0f }, HapticMaterial::Cloth);
	strands.push_back({ 1, 2, 9, { nan, 0.0f, 0.0f }, { 0.0f, 0.0f, 0.0f }, true, HapticMaterial::Cloth });
	const auto touch = FindTouch(strands, { { 0.0f, 3.0f, 30.0f }, { 0.0f, 3.0f, 24.0f }, 2.0f }, std::nullopt);
	REQUIRE(touch.has_value());
	REQUIRE(touch->distance == Approx(1.0f));
	std::vector<GrabCandidate> banner = HangBanner(0.0f, 10.0f);
	REQUIRE(Touches(banner, { 0.0f, 3.0f, -45.0f }));
	REQUIRE_FALSE(Touches(strands, { nan, 1.0f, 30.0f }));
	REQUIRE_FALSE(Touches({}, { 0.0f, 1.0f, 30.0f }));
}

namespace
{
	/** @brief Strands hdtSMP64 lists by the bone at their lower end, as a claim lists them: by the one at the upper. */
	std::vector<GrabCandidate> AsClaim(std::vector<GrabCandidate> a_strands)
	{
		for (GrabCandidate& stretch : a_strands) {
			stretch.external = false;
			stretch.origin = stretch.start;
		}
		return a_strands;
	}

	/** @brief A hand with its fingers up whose palm faces against y and closes round a_middle. */
	GrabHandShape HandRound(const Vec3& a_middle)
	{
		const Vec3 normal{ 0.0f, -1.0f, 0.0f };
		const Vec3 fingers{ 0.0f, 0.0f, 1.0f };
		return MakeHandGrabShape(a_middle - normal * kGrabFingerLift - fingers * (kGrabFingerLength * 0.5f), normal, fingers);
	}

	float WeightOf(const ClothPick& a_cloth)
	{
		float weight = 0.0f;
		for (const ClothSupport& support : a_cloth.supports)
			weight += support.weight;
		return weight;
	}

	/** @brief The point of some cloth that a hand holds, which its strands hold up. */
	Vec3 HeldPoint(const ClothPick& a_cloth)
	{
		Vec3 point;
		for (const ClothSupport& support : a_cloth.supports)
			point = point + support.point * support.weight;
		return point;
	}

	/** @brief The strands that hold up some cloth, where they are when it is taken. */
	std::vector<HeldStrand> StrandsOf(const ClothPick& a_cloth)
	{
		std::vector<HeldStrand> strands;
		for (const ClothSupport& support : a_cloth.supports)
			strands.push_back({ support.point });
		return strands;
	}

	constexpr float kLongAfter = 100.0f;

	/** @brief The share of a pull that the drawn cloth of a banner goes along with at a place of it, being skinned to the corners of its cell by how near it is to each. */
	float DrawnClothFollows(const ClothPick& a_cloth, float a_across, float a_down, float a_x, float a_z)
	{
		ClothHold hold = TakeCloth(a_cloth, Transform{});
		const std::vector<HeldStrand> bones = StrandsOf(a_cloth);
		const Vec3 pull{ 7.0f, 20.0f, 5.0f };
		const Vec3 hand = HeldPoint(a_cloth) + pull;
		PullCloth(hold, bones, hand, kLongAfter);
		float follows = 0.0f;
		for (std::size_t index = 0; index < bones.size(); ++index) {
			const float beside = std::max(1.0f - std::abs(bones[index].point.x - a_x) / a_across, 0.0f);
			const float below = std::max(1.0f - std::abs(bones[index].point.z - a_z) / a_down, 0.0f);
			const Vec3 moves = hand + hold.shares[index].offset - bones[index].point;
			follows += beside * below * Dot(moves, pull) / Dot(pull, pull);
		}
		return follows;
	}

	constexpr std::array<std::pair<float, float>, 6> kBannerCells{ { { 48.0f, 22.9f }, { 55.7f, 7.6f }, { 55.7f, 36.6f }, { 64.3f, 36.6f }, { 85.9f, 21.7f }, { 16.3f, 36.7f } } };
}

TEST_CASE("A closing hand takes a banner anywhere between its bones, and the drawn cloth there goes with it", "[SmpPhysics]")
{
	for (const auto& [across, down] : kBannerCells) {
		const std::vector<GrabCandidate> banner = HangBanner(across, down);
		for (float x = 0.0f; x <= 2.0f * across; x += 3.1f) {
			for (float z = -down; z >= -7.0f * down; z -= 3.7f) {
				INFO("cell " << across << " x " << down << ", hand at " << x << ", " << z);
				const auto cloth = PickCloth(banner, HandRound({ x, 1.0f, z }), kGrabReach);
				REQUIRE(cloth.has_value());
				REQUIRE(Length(cloth->point - Vec3{ x, 0.0f, z }) <= 0.05f * std::max(across, down));
				REQUIRE(WeightOf(*cloth) == Approx(1.0f));
				REQUIRE(cloth->supports.size() <= 4);
				REQUIRE(DrawnClothFollows(*cloth, across, down, x, z) == Approx(1.0f).margin(0.05f));
			}
		}
	}
	std::vector<GrabCandidate> banner = HangBanner(55.7f, 36.6f);
	REQUIRE(PickGrabCandidates(banner, HandRound({ 27.9f, 1.0f, -91.5f }), kGrabReach, kMaxGrabPinsPerHand).empty());
	const auto middle = PickCloth(banner, HandRound({ 27.9f, 1.0f, -91.5f }), kGrabReach);
	REQUIRE(middle.has_value());
	REQUIRE(middle->supports.size() == 4);
	REQUIRE_FALSE(PickCloth(banner, HandRound({ 27.9f, 1.0f, -18.0f }), kGrabReach).has_value());
	REQUIRE_FALSE(PickCloth(banner, HandRound({ -8.0f, 1.0f, -91.5f }), kGrabReach).has_value());

	// The bone in the third row and second column is gone, and the next one down is not taken for it.
	banner[10].start.z = banner[10].end.z = banner[10].origin.z = -138.0f;
	banner.erase(banner.begin() + 7);
	const auto torn = PickCloth(banner, HandRound({ 22.3f, 1.0f, -87.8f }), kGrabReach);
	REQUIRE(torn.has_value());
	REQUIRE(torn->supports.size() == 3);
	REQUIRE(Length(HeldPoint(*torn) - Vec3{ 22.3f, 0.0f, -87.8f }) < 0.5f);

	// The cloth goes through the middle of all four corners, which is farther off here than the triangle of three of them.
	std::vector<GrabCandidate> bent = HangBanner(55.7f, 36.6f);
	bent[7].start.y = bent[7].end.y = bent[7].origin.y = -14.0f;
	REQUIRE(PickCloth(bent, HandRound({ 24.0f, 2.0f, -88.0f }), kGrabReach).has_value());
	REQUIRE_FALSE(PickCloth(bent, HandRound({ 24.0f, 4.8f, -88.0f }), kGrabReach).has_value());
}

TEST_CASE("A closing hand takes a cape between two strands by both", "[SmpPhysics]")
{
	std::vector<GrabCandidate> cape;
	for (std::uint32_t strand = 0; strand < 3; ++strand)
		HangStrand(cape, strand, { 24.0f * static_cast<float>(strand), 0.0f, 90.0f }, { 15.0f, 15.0f, 15.0f, 15.0f, 15.0f, 15.0f }, HapticMaterial::Cloth);
	const std::vector<GrabCandidate> claimed = AsClaim(cape);
	for (float across = 0.0f; across <= 48.0f; across += 1.5f) {
		INFO("across " << across);
		const Vec3 at{ across, 0.0f, 34.0f };
		const auto own = PickCloth(claimed, HandRound(at + Vec3{ 0.0f, 1.0f, 0.0f }), kGrabReach);
		REQUIRE(own.has_value());
		REQUIRE(Length(own->point - at) < 1.3f);
		REQUIRE(WeightOf(*own) == Approx(1.0f));
		for (const ClothSupport& support : own->supports) {
			REQUIRE(std::abs(support.point.x - across) < 24.0f);
			REQUIRE(support.point.z == Approx(34.0f));
			REQUIRE(claimed[support.index].start.z == Approx(45.0f));
		}
		const auto external = PickCloth(cape, HandRound(at + Vec3{ 0.0f, 1.0f, 0.0f }), kGrabReach);
		REQUIRE(external.has_value());
		REQUIRE(Length(HeldPoint(*external) - at) < 2.5f);
		REQUIRE(external->supports.size() <= 4);
		for (const ClothSupport& support : external->supports)
			REQUIRE(Length(support.point - cape[support.index].origin) == 0.0f);
	}
	const auto middle = PickCloth(claimed, HandRound({ 12.0f, 1.0f, 34.0f }), kGrabReach);
	REQUIRE(middle.has_value());
	REQUIRE(middle->supports.size() == 2);
	REQUIRE(middle->supports[0].weight == Approx(0.5f));
	const auto bones = PickCloth(cape, HandRound({ 12.0f, 1.0f, 34.0f }), kGrabReach);
	REQUIRE(bones.has_value());
	REQUIRE(bones->supports.size() == 4);
	for (const ClothSupport& support : bones->supports)
		REQUIRE(support.weight == Approx(support.point.z == 30.0f ? 0.5f * 11.0f / 15.0f : 0.5f * 4.0f / 15.0f));
}

TEST_CASE("Cloth hdtSMP64 simulates is held by the bone below it where the one above cannot move", "[SmpPhysics]")
{
	std::vector<GrabCandidate> cape;
	HangStrand(cape, 0, { 0.0f, 0.0f, 90.0f }, { 15.0f, 15.0f, 15.0f }, HapticMaterial::Cloth);
	HangStrand(cape, 1, { 24.0f, 0.0f, 90.0f }, { 15.0f, 15.0f, 15.0f }, HapticMaterial::Cloth);
	for (GrabCandidate& stretch : cape) {
		if (stretch.end.z == 45.0f)
			stretch.end.z = 37.5f;  // the cloth past the last bone
	}
	const auto top = PickCloth(cape, HandRound({ 12.0f, 1.0f, 80.0f }), kGrabReach);
	REQUIRE(top.has_value());
	REQUIRE(top->supports.size() == 2);
	REQUIRE(top->point.z == Approx(80.0f).margin(0.5f));
	REQUIRE(HeldPoint(*top).z == Approx(75.0f));
	const ClothHold hold = TakeCloth(*top, Transform{});
	REQUIRE(Length(hold.anchor - HeldPoint(*top)) < 1.0e-4f);
	REQUIRE(Length(hold.anchor + hold.shares[0].offset - top->supports[0].point) < 1.0e-4f);
	const auto tip = PickCloth(cape, HandRound({ 12.0f, 1.0f, 40.0f }), kGrabReach);
	REQUIRE(tip.has_value());
	REQUIRE(tip->supports.size() == 2);
	REQUIRE(HeldPoint(*tip).z == Approx(45.0f));
}

TEST_CASE("A closing hand takes no cloth from what is not cloth, too far or behind it", "[SmpPhysics]")
{
	const auto pair = [](HapticMaterial a_material, std::initializer_list<float> a_lengths, std::uint64_t a_second = 1, float a_apart = 20.0f) {
		std::vector<GrabCandidate> strands;
		HangStrand(strands, 0, { 10.0f - 0.5f * a_apart, 0.0f, 60.0f }, a_lengths, a_material);
		HangStrand(strands, 1, { 10.0f + 0.5f * a_apart, 0.0f, 60.0f }, a_lengths, a_material, a_second);
		return strands;
	};
	const Vec3 on{ 10.0f, 1.0f, 40.0f };
	const auto cape = pair(HapticMaterial::Cloth, { 15.0f, 15.0f, 15.0f });
	REQUIRE(PickCloth(cape, HandRound(on), kGrabReach).has_value());
	REQUIRE_FALSE(PickCloth(pair(HapticMaterial::Hair, { 15.0f, 15.0f, 15.0f }, 1, 6.0f), HandRound(on), kGrabReach).has_value());
	REQUIRE_FALSE(PickCloth(pair(HapticMaterial::Cloth, { 45.0f }), HandRound(on), kGrabReach).has_value());
	REQUIRE_FALSE(PickCloth(pair(HapticMaterial::Cloth, { 15.0f, 15.0f, 15.0f }, 2), HandRound(on), kGrabReach).has_value());

	const float palm = kGrabFingerLift;  // how far in front of the palm the middle of the fingers is
	REQUIRE(PickCloth(cape, HandRound({ 10.0f, palm + kGrabReach - 0.6f, 40.0f }), kGrabReach).has_value());
	REQUIRE_FALSE(PickCloth(cape, HandRound({ 10.0f, palm + kGrabReach + kGrabFingerLift, 40.0f }), kGrabReach).has_value());
	REQUIRE(PickCloth(cape, HandRound({ 10.0f, -(palm + kGrabClothThickness - 0.1f), 40.0f }), kGrabReach).has_value());
	REQUIRE_FALSE(PickCloth(cape, HandRound({ 10.0f, -(palm + kGrabClothThickness + 0.1f), 40.0f }), kGrabReach).has_value());

	const float nan = std::numeric_limits<float>::quiet_NaN();
	REQUIRE_FALSE(PickCloth(cape, HandRound({ nan, 1.0f, 40.0f }), kGrabReach).has_value());
	REQUIRE_FALSE(PickCloth(cape, GrabHandShape{}, kGrabReach).has_value());
	REQUIRE_FALSE(PickCloth({}, HandRound(on), kGrabReach).has_value());

	auto worn = cape;
	for (GrabCandidate& stretch : worn)
		stretch.worn = true;
	REQUIRE(PickCloth(worn, HandRound(on), kGrabReach).has_value());

	std::vector<GrabCandidate> robe;
	for (std::uint32_t strand = 0; strand < 8; ++strand) {
		const float angle = 0.7854f * static_cast<float>(strand);
		HangStrand(robe, strand, { 16.0f * std::cos(angle), 16.0f * std::sin(angle), 60.0f }, { 15.0f, 15.0f, 15.0f }, HapticMaterial::Cloth);
	}
	REQUIRE_FALSE(PickCloth(robe, HandRound({ 0.0f, 0.0f, 40.0f }), kGrabReach).has_value());
}

TEST_CASE("Cloth behind a closing hand does not keep it from cloth in front of it", "[SmpPhysics]")
{
	constexpr float kBehind = 9.1f;
	std::vector<GrabCandidate> skirt;
	for (std::uint32_t strand = 0; strand < 4; ++strand)
		HangStrand(skirt, strand, { strand % 2 == 0 ? 0.0f : 16.0f, strand < 2 ? 0.0f : kBehind, 60.0f }, { 15.0f, 15.0f, 15.0f }, HapticMaterial::Cloth);
	const Vec3 middle{ 8.0f, 4.8f, 40.0f };
	REQUIRE(kBehind - middle.y < middle.y);
	const auto cloth = PickCloth(skirt, HandRound(middle), kGrabReach);
	REQUIRE(cloth.has_value());
	for (const ClothSupport& support : cloth->supports)
		REQUIRE(support.point.y == 0.0f);
}

TEST_CASE("Of two garments a closing hand takes the nearer, by strands of that one only", "[SmpPhysics]")
{
	std::vector<GrabCandidate> two;
	for (std::uint32_t strand = 0; strand < 2; ++strand) {
		HangStrand(two, strand, { 20.0f * static_cast<float>(strand), 3.0f, 60.0f }, { 15.0f, 15.0f, 15.0f }, HapticMaterial::Cloth, 1);
		HangStrand(two, strand, { 20.0f * static_cast<float>(strand), 0.0f, 60.0f }, { 15.0f, 15.0f, 15.0f }, HapticMaterial::Cloth, 2);
	}
	for (const auto& [y, claim] : { std::pair{ 3.5f, 1u }, std::pair{ 0.0f, 2u } }) {
		const auto cloth = PickCloth(two, HandRound({ 10.0f, y, 40.0f }), kGrabReach);
		REQUIRE(cloth.has_value());
		for (const ClothSupport& support : cloth->supports)
			REQUIRE(two[support.index].claim == claim);
	}
}

TEST_CASE("A banner that waves in the wind is held by the cell the hand is on", "[SmpPhysics]")
{
	for (const auto& cell : kBannerCells) {
		const auto [across, down] = cell;
		const float height = std::min(0.7f * down, 10.0f);
		const auto wave = [height](float a_x, float a_z) { return height * std::sin(0.04f * a_x + 0.055f * a_z); };
		std::vector<GrabCandidate> banner = HangBanner(across, down);
		for (GrabCandidate& bone : banner) {
			bone.origin.y = wave(bone.origin.x, bone.origin.z);
			bone.start = bone.end = bone.root = bone.origin;
		}
		for (float x = 0.0f; x <= 2.0f * across; x += 3.1f) {
			for (float z = -down; z >= -7.0f * down; z -= 3.7f) {
				INFO("cell " << across << " x " << down << ", hand at " << x << ", " << z);
				const float left = std::floor(x / across) * across;
				const float top = std::ceil(z / down) * down;
				const float right = (x - left) / across;
				const float low = (top - z) / down;
				const Vec3 drawn{ x, std::lerp(std::lerp(wave(left, top), wave(left + across, top), right), std::lerp(wave(left, top - down), wave(left + across, top - down), right), low), z };
				const auto cloth = PickCloth(banner, HandRound(drawn + Vec3{ 0.0f, 1.0f, 0.0f }), 2.0f * kGrabReach);
				REQUIRE(cloth.has_value());
				REQUIRE(Length(cloth->point - drawn) < 3.0f);
				REQUIRE(DrawnClothFollows(*cloth, across, down, x, z) == Approx(1.0f).margin(0.2f));
			}
		}
	}
}

TEST_CASE("A banner folded in two is held by the layer the hand is on", "[SmpPhysics]")
{
	constexpr float kApart = 14.0f;
	for (const auto& [across, down] : kBannerCells) {
		std::vector<GrabCandidate> banner = HangBanner(across, down);
		for (GrabCandidate& bone : banner) {
			if (bone.origin.z < -4.5f * down)
				bone.start = bone.end = bone.root = bone.origin = { bone.origin.x, kApart, -9.0f * down - bone.origin.z };
		}
		for (float x = 0.0f; x <= 2.0f * across; x += 3.1f) {
			for (float z = -4.0f * down; z <= -2.0f * down; z += 1.7f) {
				INFO("cell " << across << " x " << down << ", hand at " << x << ", " << z);
				const auto cloth = PickCloth(banner, HandRound({ x, kApart + 1.0f, z }), kGrabReach);
				REQUIRE(cloth.has_value());
				for (const ClothSupport& support : cloth->supports)
					REQUIRE(support.point.y == kApart);
			}
		}
	}
}

TEST_CASE("A banner whose bones lie in one line is held by the two beside the hand", "[SmpPhysics]")
{
	std::vector<GrabCandidate> line = HangBanner(0.0f, 20.0f);
	std::erase_if(line, [](const GrabCandidate& a_bone) { return a_bone.bone % 3 != 0; });
	for (GrabCandidate& bone : line) {
		bone.start.y = bone.end.y = bone.origin.y = bone.bone % 2 == 0 ? 0.3f : -0.3f;
	}
	for (float z = -20.0f; z >= -140.0f; z -= 2.3f) {
		INFO("hand at " << z);
		const auto cloth = PickCloth(line, HandRound({ 0.0f, 1.0f, z }), kGrabReach);
		REQUIRE(cloth.has_value());
		REQUIRE(cloth->supports.size() <= 2);
		REQUIRE(Length(cloth->point - Vec3{ 0.0f, 0.0f, z }) < 1.5f);
	}
}

TEST_CASE("Held cloth is pulled so that the held point comes to the hand, and hangs from it as it hung", "[SmpPhysics]")
{
	const ClothPick cloth{ { 15.0f, 0.0f, 8.0f }, 0.0f, { { 0, {}, 0.5f }, { 1, { 50.0f, 0.0f, 0.0f }, 0.3f }, { 2, { 0.0f, 0.0f, 40.0f }, 0.2f } } };
	const Vec3 point = cloth.point;
	const std::vector<HeldStrand> strands = StrandsOf(cloth);
	Transform wrist;
	wrist.translation = { 100.0f, 5.0f, -3.0f };
	const ClothHold start = TakeCloth(cloth, wrist);
	REQUIRE(Length(wrist.TransformPoint(start.anchor) - point) < 1.0e-4f);

	ClothHold still = start;
	REQUIRE(PullCloth(still, strands, point, kLongAfter).tension == Approx(0.0f).margin(1.0e-4f));
	for (std::size_t index = 0; index < strands.size(); ++index)
		REQUIRE(Length(still.shares[index].offset - start.shares[index].offset) < 1.0e-4f);

	const Vec3 pull{ 6.0f, -8.0f, 0.0f };
	const Vec3 hand = point + pull;
	for (const float seconds : { 0.0f, 0.011f, kClothEaseSeconds, kLongAfter }) {
		INFO("after " << seconds << " s");
		ClothHold hold = start;
		REQUIRE(PullCloth(hold, strands, hand, seconds).tension == Approx(10.0f));
		Vec3 middle;
		for (const ClothHold::Share& share : hold.shares)
			middle = middle + (hand + share.offset) * share.weight;
		REQUIRE(Length(middle - hand) < 1.0e-4f);
	}

	ClothHold turned = start;
	PullCloth(turned, strands, hand, kLongAfter);
	for (std::size_t index = 0; index < strands.size(); ++index)
		REQUIRE(Length(hand + turned.shares[index].offset - (strands[index].point + pull * (cloth.supports[index].weight / 0.38f))) < 1.0e-3f);
	ClothHold eased = start;
	PullCloth(eased, strands, hand, 0.011f);
	REQUIRE(Length(eased.shares[0].offset - start.shares[0].offset) < 0.01f * Length(turned.shares[0].offset - start.shares[0].offset));

	ClothHold none;
	REQUIRE(PullCloth(none, strands, hand, 0.011f).tension == 0.0f);
}

TEST_CASE("Held cloth is stretched past its length where the hand holds it, not at the strands beside", "[SmpPhysics]")
{
	std::vector<HeldStrand> strands{ { { 0.0f, 0.0f, -40.0f }, { 0.0f, 0.0f, 0.0f }, 40.0f }, { { 24.0f, 0.0f, -60.0f }, { 24.0f, 0.0f, 0.0f }, 60.0f } };
	ClothHold hold = TakeCloth({ { 12.0f, 0.0f, -50.0f }, 0.0f, { { 0, strands[0].point, 0.5f }, { 1, strands[1].point, 0.5f } } }, Transform{});
	REQUIRE(PullCloth(hold, strands, { 12.0f, 0.0f, -50.0f }, 0.011f).overreach == Approx(0.0f).margin(1.0e-3f));
	REQUIRE(PullCloth(hold, strands, { 12.0f, 0.0f, -58.0f }, 0.011f).overreach == Approx(8.0f));
	strands[1].restLength = 0.0f;
	strands[1].root = {};
	REQUIRE(PullCloth(hold, strands, { 1012.0f, 0.0f, -58.0f }, 0.011f).overreach == 0.0f);
}
