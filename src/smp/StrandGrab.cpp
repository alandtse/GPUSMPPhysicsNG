#include "StrandGrab.h"

#include "DebugShapes.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace SmpPhysics
{
	HiggsHandAction DecideHiggsHand(bool a_onHair, bool a_holdingObject, bool a_disabled) noexcept
	{
		const bool wantDisabled = a_onHair && !a_holdingObject;
		if (wantDisabled == a_disabled)
			return HiggsHandAction::None;
		return wantDisabled ? HiggsHandAction::Disable : HiggsHandAction::Enable;
	}

	HiggsCast MakeHiggsCast(std::optional<double> a_radiusMetres, std::optional<double> a_distanceMetres) noexcept
	{
		const auto units = [](std::optional<double> a_metres, float a_default, float a_most) {
			return a_metres && std::isfinite(*a_metres) && *a_metres > 0.0 ? static_cast<float>(std::min(*a_metres * kUnitsPerMetre, static_cast<double>(a_most))) : a_default;
		};
		return { units(a_radiusMetres, kHiggsSelectRadius, kMaxHiggsSelectRadius), units(a_distanceMetres, kHiggsSelectDistance, kMaxHiggsSelectDistance) };
	}

	bool ShouldDropGrab(float a_tension, float a_frameSeconds, float& a_seconds) noexcept
	{
		if (!(a_tension > kGrabDropDistance)) {
			a_seconds = 0.0f;
			return false;
		}
		a_seconds += a_frameSeconds;
		return a_seconds >= kGrabDropSeconds;
	}

	bool ShouldDropOverreach(float a_overreach, float a_frameSeconds, float& a_seconds) noexcept
	{
		if (!(a_overreach > kGrabOverreachSlack)) {
			a_seconds = 0.0f;
			return false;
		}
		a_seconds += a_frameSeconds;
		return a_seconds >= kGrabOverreachSeconds;
	}

	float HoldOverreach(const Vec3& a_hand, const Vec3& a_root, float a_restLength) noexcept
	{
		return a_restLength > 0.0f ? Length(a_hand - a_root) - a_restLength : 0.0f;
	}

	namespace
	{
		constexpr float kParallelEpsilon = 1.0e-8f;

		struct SegmentPair
		{
			Vec3 onFirst{};
			Vec3 onSecond{};
			float distance = 0.0f;
		};

		/** @brief The closest points of two segments, after Ericson's Real-Time Collision Detection, 5.1.9. */
		SegmentPair ClosestPoints(const Vec3& a_p1, const Vec3& a_q1, const Vec3& a_p2, const Vec3& a_q2) noexcept
		{
			const Vec3 d1 = a_q1 - a_p1;
			const Vec3 d2 = a_q2 - a_p2;
			const Vec3 r = a_p1 - a_p2;
			const float a = Dot(d1, d1);
			const float e = Dot(d2, d2);
			const float f = Dot(d2, r);
			float s = 0.0f;
			float t = 0.0f;
			if (a <= kParallelEpsilon && e <= kParallelEpsilon) {
				s = t = 0.0f;
			} else if (a <= kParallelEpsilon) {
				t = std::clamp(f / e, 0.0f, 1.0f);
			} else {
				const float c = Dot(d1, r);
				if (e <= kParallelEpsilon) {
					s = std::clamp(-c / a, 0.0f, 1.0f);
				} else {
					const float b = Dot(d1, d2);
					const float denominator = a * e - b * b;
					s = denominator > kParallelEpsilon ? std::clamp((b * f - c * e) / denominator, 0.0f, 1.0f) : 0.0f;
					t = (b * s + f) / e;
					if (t < 0.0f) {
						t = 0.0f;
						s = std::clamp(-c / a, 0.0f, 1.0f);
					} else if (t > 1.0f) {
						t = 1.0f;
						s = std::clamp((b - c) / a, 0.0f, 1.0f);
					}
				}
			}
			SegmentPair result;
			result.onFirst = a_p1 + d1 * s;
			result.onSecond = a_p2 + d2 * t;
			result.distance = Length(result.onFirst - result.onSecond);
			return result;
		}
	}

	std::optional<float> PalmCastHit(const Vec3& a_palm, const Vec3& a_normal, const Vec3& a_start, const Vec3& a_end, float a_extraRadius, const HiggsCast& a_cast) noexcept
	{
		const Vec3 axisEnd = a_palm + a_normal * a_cast.distance;
		const SegmentPair closest = ClosestPoints(a_start, a_end, a_palm, axisEnd);
		if (!std::isfinite(closest.distance) || closest.distance > a_cast.radius + a_extraRadius)
			return std::nullopt;
		return Length(closest.onSecond - a_palm);
	}

	PalmTarget DecidePalmTarget(std::optional<float> a_hairAlong, std::optional<float> a_otherAlong) noexcept
	{
		if (!a_hairAlong)
			return PalmTarget::None;
		if (a_otherAlong && *a_hairAlong > *a_otherAlong + kHairOverBodyMargin)
			return PalmTarget::Other;
		return PalmTarget::Hair;
	}

	GrabHandShape MakeHandGrabShape(const Vec3& a_palm, const Vec3& a_normal, const Vec3& a_fingerDirection, float a_curlDepth) noexcept
	{
		GrabHandShape shape;
		shape.segments[0] = { a_palm, a_palm + a_normal * a_curlDepth };
		const Vec3 fingerStart = a_palm + a_normal * kGrabFingerLift;
		shape.segments[1] = { fingerStart, fingerStart + a_fingerDirection * kGrabFingerLength };
		shape.segmentCount = 2;
		shape.palm = a_palm;
		shape.normal = a_normal;
		shape.fingerDirection = a_fingerDirection;
		shape.palmSideOnly = true;
		return shape;
	}

	namespace
	{
		/** @brief Cuts the parameter range [a_low, a_high] of a_start to a_end to where Dot(point - a_palm, a_axis) is at least a_bound; false when none is left. */
		bool ClipToHalfSpace(const Vec3& a_start, const Vec3& a_end, const Vec3& a_palm, const Vec3& a_axis, float a_bound, float& a_low, float& a_high) noexcept
		{
			const float atStart = Dot(a_start - a_palm, a_axis) - a_bound;
			const float atEnd = Dot(a_end - a_palm, a_axis) - a_bound;
			if (atStart < 0.0f && atEnd < 0.0f)
				return false;
			if (atStart < 0.0f)
				a_low = std::max(a_low, atStart / (atStart - atEnd));
			else if (atEnd < 0.0f)
				a_high = std::min(a_high, atStart / (atStart - atEnd));
			return a_low <= a_high;
		}

		/** @brief The nearest point of the part of a strand the hand can reach to the hand's shape, with its distance; infinite when none of it can be reached. */
		SegmentPair NearestToHand(const GrabHandShape& a_hand, const Vec3& a_start, const Vec3& a_end) noexcept
		{
			SegmentPair best;
			best.distance = std::numeric_limits<float>::infinity();
			Vec3 start = a_start;
			Vec3 end = a_end;
			if (a_hand.palmSideOnly) {
				float low = 0.0f;
				float high = 1.0f;
				const bool reachable = ClipToHalfSpace(a_start, a_end, a_hand.palm, a_hand.normal, -kGrabFingerThickness, low, high) &&
				                       ClipToHalfSpace(a_start, a_end, a_hand.palm, a_hand.fingerDirection, -kGrabWristSlack, low, high) &&
				                       ClipToHalfSpace(a_start, a_end, a_hand.palm, a_hand.fingerDirection * -1.0f, -(kGrabFingerLength + kGrabTipSlack), low, high);
				if (!reachable)
					return best;
				start = a_start + (a_end - a_start) * low;
				end = a_start + (a_end - a_start) * high;
			}
			for (std::size_t index = 0; index < a_hand.segmentCount; ++index) {
				const SegmentPair closest = ClosestPoints(start, end, a_hand.segments[index][0], a_hand.segments[index][1]);
				if (closest.distance < best.distance)
					best = closest;
			}
			return best;
		}
	}

	namespace
	{
		bool SameSystem(const GrabCandidate& a_left, const GrabCandidate& a_right) noexcept
		{
			return a_left.external == a_right.external && a_left.claim == a_right.claim;
		}

		bool SameStrand(const GrabCandidate& a_left, const GrabCandidate& a_right) noexcept
		{
			return SameSystem(a_left, a_right) && a_left.group == a_right.group;
		}
	}

	std::vector<GrabPick> PickGrabCandidates(std::span<const GrabCandidate> a_candidates, const GrabHandShape& a_hand, float a_reach, std::size_t a_maxCount)
	{
		std::vector<GrabPick> picks;
		bool finite = a_hand.segmentCount > 0 && a_hand.segmentCount <= a_hand.segments.size();
		for (std::size_t index = 0; finite && index < a_hand.segmentCount; ++index)
			finite = IsFiniteVector(a_hand.segments[index][0]) && IsFiniteVector(a_hand.segments[index][1]);
		if (!finite || a_maxCount == 0)
			return picks;
		const auto before = [&a_candidates](const GrabPick& a_left, const GrabPick& a_right) {
			if (a_left.distance != a_right.distance)
				return a_left.distance < a_right.distance;
			const GrabCandidate& left = a_candidates[a_left.index];
			const GrabCandidate& right = a_candidates[a_right.index];
			if (left.external != right.external)
				return !left.external;
			if (left.claim != right.claim)
				return left.claim < right.claim;
			return left.bone < right.bone;
		};
		for (std::size_t index = 0; index < a_candidates.size(); ++index) {
			const GrabCandidate& candidate = a_candidates[index];
			if (candidate.bone < 0 || !IsFiniteVector(candidate.start) || !IsFiniteVector(candidate.end))
				continue;
			const SegmentPair closest = NearestToHand(a_hand, candidate.start, candidate.end);
			if (!(closest.distance <= a_reach))
				continue;
			const GrabPick pick{ index, closest.onFirst, closest.distance };
			const auto sameStrand = std::ranges::find_if(picks, [&](const GrabPick& a_other) { return SameStrand(a_candidates[a_other.index], candidate); });
			if (sameStrand == picks.end())
				picks.push_back(pick);
			else if (before(pick, *sameStrand))
				*sameStrand = pick;
		}
		std::ranges::sort(picks, before);
		if (picks.size() > a_maxCount)
			picks.resize(a_maxCount);
		return picks;
	}

	namespace
	{
		/** @brief Strands nearest the hand that a surface is looked for between: a narrow banner has 7 bones in a column nearer than any of the next. */
		constexpr std::size_t kSheetStrands = 12;
		/** @brief Two strands are neighbours unless a third is nearer to both than this share of the distance between them. */
		constexpr float kNeighbourShare = 0.9f;
		/** @brief A simulated breast or thigh is listed as clothing too: it has fewer stretches than this, or is shorter, in game units. */
		constexpr std::size_t kMinClothStretches = 3;
		constexpr float kMinClothLength = 16.0f;

		/** @brief Whether the strand a_of belongs to is long enough to be clothing. */
		bool IsClothStrand(std::span<const GrabCandidate> a_candidates, const GrabCandidate& a_of) noexcept
		{
			std::size_t stretches = 0;
			float length = 0.0f;
			float toRoot = std::numeric_limits<float>::infinity();
			for (const GrabCandidate& candidate : a_candidates) {
				if (!SameStrand(candidate, a_of))
					continue;
				++stretches;
				length += Length(candidate.end - candidate.start);
				toRoot = std::min(toRoot, Length(candidate.start - candidate.root));
			}
			return stretches >= kMinClothStretches && length + toRoot >= kMinClothLength;
		}

		/**
		 * @brief How far the middle line of a hand is from strands and from what hangs between them.
		 * @param a_grid The strands are the bones of a banner, a grid in the cloth, so the cloth fills the triangles between them. Hanging strands are joined to their
		 *               neighbours only, because a triangle between three of them can be a slice through the wearer.
		 */
		float DistanceToSheet(const HandLine& a_hand, std::span<const GrabPick> a_strands, float a_span, bool a_grid) noexcept
		{
			const std::array<Vec3, 3> samples{ a_hand.wrist, (a_hand.wrist + a_hand.tip) * 0.5f, a_hand.tip };
			float best = a_strands.front().distance;
			for (std::size_t first = 0; first < a_strands.size(); ++first) {
				const Vec3& a = a_strands[first].point;
				for (std::size_t second = first + 1; second < a_strands.size(); ++second) {
					const Vec3& b = a_strands[second].point;
					const float width = Length(b - a);
					if (width > a_span)
						continue;
					const bool neighbours = std::ranges::none_of(a_strands, [&](const GrabPick& a_other) { return std::max(Length(a_other.point - a), Length(a_other.point - b)) < kNeighbourShare * width; });
					if (neighbours)
						best = std::min(best, ClosestPoints(a, b, a_hand.wrist, a_hand.tip).distance);
					for (std::size_t third = second + 1; a_grid && third < a_strands.size(); ++third) {
						const Vec3& c = a_strands[third].point;
						if (Length(c - a) > a_span || Length(c - b) > a_span)
							continue;
						for (const Vec3& sample : samples) {
							Vec3 closest;
							best = std::min(best, DistanceToTriangle(sample, a, b, c, closest));
						}
					}
				}
			}
			return best;
		}
	}

	std::optional<StrandTouch> FindTouch(std::span<const GrabCandidate> a_candidates, const HandLine& a_hand, std::optional<HapticMaterial> a_touching)
	{
		if (std::ranges::none_of(a_candidates, [](const GrabCandidate& a_candidate) { return a_candidate.feel.has_value(); }))
			return std::nullopt;
		GrabHandShape shape;
		shape.segments[0] = { a_hand.wrist, a_hand.tip };
		shape.segmentCount = 1;
		std::vector<GrabPick> strands = PickGrabCandidates(a_candidates, shape, kWidestSheet, a_candidates.size());
		std::erase_if(strands, [&](const GrabPick& a_strand) {
			const GrabCandidate& candidate = a_candidates[a_strand.index];
			return !candidate.feel || a_strand.distance > FeelOf(*candidate.feel).sheetSpan || (candidate.feel == HapticMaterial::Cloth && !IsClothStrand(a_candidates, candidate));
		});

		std::optional<StrandTouch> touch;
		while (!strands.empty()) {
			const std::size_t index = strands.front().index;
			const GrabCandidate& nearest = a_candidates[index];
			const auto others = std::ranges::stable_partition(strands, [&](const GrabPick& a_strand) { return SameSystem(a_candidates[a_strand.index], nearest); });
			const auto count = std::min(static_cast<std::size_t>(others.begin() - strands.begin()), kSheetStrands);
			const HapticFeel& feel = FeelOf(*nearest.feel);
			const float distance = DistanceToSheet(a_hand, std::span(strands).first(count), feel.sheetSpan, nearest.feel == HapticMaterial::Banner) - a_hand.radius;
			if (distance <= (nearest.feel == a_touching ? feel.leaveReach : feel.touchReach) && (!touch || distance < touch->distance))
				touch = StrandTouch{ index, distance };
			strands.erase(strands.begin(), others.begin());
		}
		return touch;
	}
}
