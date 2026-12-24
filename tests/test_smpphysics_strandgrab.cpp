// Unit tests for the strand grab's grip tracking and strand pick (src/smp/StrandGrab.cpp).

#include "smp/StrandGrab.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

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
			a_out.push_back({ a_claim, a_group, static_cast<int>(a_out.size()), top, bottom, true, a_feel, root });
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
				bones.push_back({ 5, index, static_cast<int>(index), bone, bone, true, HapticMaterial::Banner, bone });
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
		stretch.feel.reset();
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
