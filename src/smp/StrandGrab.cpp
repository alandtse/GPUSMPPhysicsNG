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

	PalmTarget DecidePalmTarget(std::optional<float> a_hairAlong, std::optional<float> a_otherAlong, PalmTarget a_before, HapticMaterial a_material) noexcept
	{
		if (!a_hairAlong)
			return PalmTarget::None;
		const float hairMargin = a_before == PalmTarget::Hair ? kHairKeepMargin : kHairOverBodyMargin;
		const float margin = a_material == HapticMaterial::Hair ? hairMargin : kClothOverBodyMargin;
		if (a_otherAlong && *a_hairAlong > *a_otherAlong + margin)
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
				const bool reachable = ClipToHalfSpace(a_start, a_end, a_hand.palm, a_hand.normal, -a_hand.behindPalm, low, high) &&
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

		/** @brief Calls a_edge with every two neighbouring strands, which have a surface between them. */
		void VisitEdges(std::span<const GrabPick> a_strands, float a_span, auto&& a_edge)
		{
			for (std::size_t first = 0; first < a_strands.size(); ++first) {
				const Vec3& a = a_strands[first].point;
				for (std::size_t second = first + 1; second < a_strands.size(); ++second) {
					const Vec3& b = a_strands[second].point;
					const float width = Length(b - a);
					if (width <= a_span && std::ranges::none_of(a_strands, [&](const GrabPick& a_other) { return std::max(Length(a_other.point - a), Length(a_other.point - b)) < kNeighbourShare * width; }))
						a_edge(a_strands[first], a_strands[second]);
				}
			}
		}

		/**
		 * @brief Calls a_triangle with every three bones of a banner, which are a grid in the cloth, so the cloth fills the triangles between them.
		 * @details Not for hanging strands, because a triangle between three of them can be a slice through the wearer.
		 */
		void VisitTriangles(std::span<const GrabPick> a_bones, float a_span, auto&& a_triangle)
		{
			const auto apart = [&](std::size_t a_first, std::size_t a_second) { return Length(a_bones[a_second].point - a_bones[a_first].point) > a_span; };
			for (std::size_t first = 0; first < a_bones.size(); ++first) {
				for (std::size_t second = first + 1; second < a_bones.size(); ++second) {
					if (apart(first, second))
						continue;
					for (std::size_t third = second + 1; third < a_bones.size(); ++third) {
						if (!apart(first, third) && !apart(second, third))
							a_triangle(a_bones[first], a_bones[second], a_bones[third]);
					}
				}
			}
		}

		/** @brief How far the middle line of a hand is from strands and from what hangs between them. */
		float DistanceToSheet(const HandLine& a_hand, std::span<const GrabPick> a_strands, float a_span, bool a_grid) noexcept
		{
			const std::array<Vec3, 3> samples{ a_hand.wrist, (a_hand.wrist + a_hand.tip) * 0.5f, a_hand.tip };
			float best = a_strands.front().distance;
			VisitEdges(a_strands, a_span, [&](const GrabPick& a_first, const GrabPick& a_second) {
				best = std::min(best, ClosestPoints(a_first.point, a_second.point, a_hand.wrist, a_hand.tip).distance);
			});
			if (!a_grid)
				return best;
			VisitTriangles(a_strands, a_span, [&](const GrabPick& a_first, const GrabPick& a_second, const GrabPick& a_third) {
				for (const Vec3& sample : samples) {
					Vec3 closest;
					best = std::min(best, DistanceToTriangle(sample, a_first.point, a_second.point, a_third.point, closest));
				}
			});
			return best;
		}

		/**
		 * @brief Calls a_visit for each system that has material near a hand, with its nearest strand and up to kSheetStrands of them, nearest first.
		 * @param a_from The hand is taken as the line from here to a_to.
		 * @param a_wanted Whether a candidate counts.
		 */
		void VisitSystems(std::span<const GrabCandidate> a_candidates, const Vec3& a_from, const Vec3& a_to, auto&& a_wanted, auto&& a_visit)
		{
			if (std::ranges::none_of(a_candidates, a_wanted))
				return;
			GrabHandShape shape;
			shape.segments[0] = { a_from, a_to };
			shape.segmentCount = 1;
			std::vector<GrabPick> strands = PickGrabCandidates(a_candidates, shape, kWidestSheet, a_candidates.size());
			std::erase_if(strands, [&](const GrabPick& a_strand) {
				const GrabCandidate& candidate = a_candidates[a_strand.index];
				return !a_wanted(candidate) || a_strand.distance > FeelOf(candidate.material).sheetSpan || (candidate.material == HapticMaterial::Cloth && !IsClothStrand(a_candidates, candidate));
			});
			while (!strands.empty()) {
				const GrabCandidate& nearest = a_candidates[strands.front().index];
				const auto others = std::ranges::stable_partition(strands, [&](const GrabPick& a_strand) { return SameSystem(a_candidates[a_strand.index], nearest); });
				const auto count = std::min(static_cast<std::size_t>(others.begin() - strands.begin()), kSheetStrands);
				a_visit(nearest, std::span<const GrabPick>(strands).first(count));
				strands.erase(strands.begin(), others.begin());
			}
		}
	}

	std::optional<StrandTouch> FindTouch(std::span<const GrabCandidate> a_candidates, const HandLine& a_hand, std::optional<HapticMaterial> a_touching)
	{
		std::optional<StrandTouch> touch;
		VisitSystems(
			a_candidates, a_hand.wrist, a_hand.tip, [](const GrabCandidate& a_candidate) { return !a_candidate.worn; },
			[&](const GrabCandidate& a_nearest, std::span<const GrabPick> a_strands) {
				const HapticFeel& feel = FeelOf(a_nearest.material);
				const float distance = DistanceToSheet(a_hand, a_strands, feel.sheetSpan, a_nearest.material == HapticMaterial::Banner) - a_hand.radius;
				if (distance <= (a_nearest.material == a_touching ? feel.leaveReach : feel.touchReach) && (!touch || distance < touch->distance))
					touch = StrandTouch{ a_strands.front().index, distance };
			});
		return touch;
	}

	namespace
	{
		/** @brief How much the distance of strands from a point of the cloth counts beside its distance from the hand, so that the strands round it hold it and not farther ones. */
		constexpr float kTightness = 0.01f;
		/** @brief A bone is the fourth corner of a cell when it is nearer to the place for it than this share of the cell's shorter side. */
		constexpr float kCornerShare = 0.5f;
		/** @brief A strand with a smaller share of a point than this is not held for it. */
		constexpr float kLeastWeight = 0.02f;
		/** @brief How much of a banner's unevenness counts when its cells are told apart, because a wave would make a farther cell seem nearer to the hand than the one it is on. */
		constexpr float kUnevenShare = 0.3f;
		/** @brief Points nearer to each other than this, in game units, are the same bone. */
		constexpr float kSamePlace = 0.01f;
		/** @brief A triangle is a line, such as three bones of one column, when the squared sine of its widest corner is smaller than this. */
		constexpr float kFlatCorner = 0.1f;

		/** @brief How far along a segment its point nearest to a_point lies, from 0 at the start to 1 at the end; 1 for one without a length. */
		float ShareAlong(const Vec3& a_point, const Vec3& a_start, const Vec3& a_end) noexcept
		{
			const Vec3 along = a_end - a_start;
			const float lengthSquared = Dot(along, along);
			return lengthSquared > 0.0f ? std::clamp(Dot(a_point - a_start, along) / lengthSquared, 0.0f, 1.0f) : 1.0f;
		}

		/** @brief The weights of a triangle's corners at a point of it; all 0 for a flat one. */
		std::array<float, 3> CornerWeights(const Vec3& a_point, const Vec3& a_a, const Vec3& a_b, const Vec3& a_c) noexcept
		{
			const Vec3 normal = Cross(a_b - a_a, a_c - a_a);
			const float area = Dot(normal, normal);
			const std::array<float, 3> sides{ Dot(a_b - a_a, a_b - a_a), Dot(a_c - a_a, a_c - a_a), Dot(a_c - a_b, a_c - a_b) };
			if (!(area * std::ranges::max(sides) > kFlatCorner * sides[0] * sides[1] * sides[2]))
				return {};
			const float b = Dot(Cross(a_point - a_a, a_c - a_a), normal) / area;
			const float c = Dot(Cross(a_b - a_a, a_point - a_a), normal) / area;
			return { 1.0f - b - c, b, c };
		}

		/** @brief Strands as seen from a hand; the bones of a banner are moved most of the way into the plane they lie about. */
		std::vector<GrabPick> SeenFrom(const Vec3& a_hand, std::span<const GrabPick> a_strands, bool a_grid)
		{
			std::vector<GrabPick> seen(a_strands.begin(), a_strands.end());
			for (GrabPick& strand : seen)
				strand.point = strand.point - a_hand;
			if (!a_grid)
				return seen;
			Vec3 normal;
			for (std::size_t first = 0; first < seen.size(); ++first) {
				for (std::size_t second = first + 1; second < seen.size(); ++second) {
					const Vec3 across = Cross(seen[first].point, seen[second].point);
					normal = normal + across * (Dot(across, normal) < 0.0f ? -1.0f : 1.0f);
				}
			}
			normal = Normalized(normal);
			for (GrabPick& bone : seen)
				bone.point = bone.point - normal * (Dot(bone.point, normal) * (1.0f - kUnevenShare));
			return seen;
		}

		/**
		 * @brief Shares a point between all four corners of its cell in place of the three of a triangle, when the fourth is a bone too.
		 * @details The drawn cloth of a banner is skinned to all four, so held by three it would follow the hand only in part. Of the weights that give the same point these
		 *          have the least sum of squares, with which the drawn cloth goes all the way.
		 */
		void AddFourthCorner(ClothPick& a_pick, std::span<const GrabPick> a_bones)
		{
			std::vector<ClothSupport>& corners = a_pick.supports;
			if (corners.size() != 3)
				return;
			std::size_t opposite = 0;
			Vec3 place;
			float shortestDiagonal = std::numeric_limits<float>::infinity();
			for (std::size_t corner = 0; corner < 3; ++corner) {
				const Vec3 fourth = corners[(corner + 1) % 3].point + corners[(corner + 2) % 3].point - corners[corner].point;
				const float diagonal = Length(fourth - corners[corner].point);
				if (diagonal < shortestDiagonal) {
					shortestDiagonal = diagonal;
					opposite = corner;
					place = fourth;
				}
			}
			ClothSupport& across = corners[opposite];
			ClothSupport& left = corners[(opposite + 1) % 3];
			ClothSupport& right = corners[(opposite + 2) % 3];
			const auto fourth = std::ranges::min_element(a_bones, {}, [&place](const GrabPick& a_bone) { return Length(a_bone.point - place); });
			if (Length(fourth->point - place) > kCornerShare * std::min(Length(left.point - across.point), Length(right.point - across.point)) ||
				std::ranges::find(corners, fourth->index, &ClothSupport::index) != corners.end())
				return;
			const float weight = std::max(std::min({ (left.weight + right.weight - across.weight) * 0.25f, left.weight, right.weight }), 0.0f);
			left.weight -= weight;
			right.weight -= weight;
			across.weight += weight;
			corners.push_back({ fourth->index, fourth->point, weight });
		}

		/** @brief The point of a system's cloth nearest to a hand of those that are a_inReach, by the strands that hold it up there; no supports when there is none. */
		ClothPick NearestCloth(const Vec3& a_hand, std::span<const GrabPick> a_strands, float a_span, bool a_grid, auto&& a_inReach)
		{
			const std::vector<GrabPick> seen = SeenFrom(a_hand, a_strands, a_grid);
			const auto place = [&](const ClothSupport& a_support) { return std::ranges::find(a_strands, a_support.index, &GrabPick::index)->point; };
			const auto heldPoint = [&](const auto& a_supports) {
				Vec3 point;
				for (const ClothSupport& support : a_supports)
					point = point + place(support) * support.weight;
				return point;
			};
			ClothPick best;
			float bestScore = std::numeric_limits<float>::infinity();
			const auto consider = [&](const Vec3& a_point, std::initializer_list<ClothSupport> a_supports) {
				float score = Dot(a_point, a_point);
				if (score >= bestScore)
					return;
				for (const ClothSupport& support : a_supports)
					score += kTightness * support.weight * Dot(support.point - a_point, support.point - a_point);
				if (score >= bestScore || !a_inReach(heldPoint(a_supports)))
					return;
				bestScore = score;
				best.point = a_point;
				best.supports = a_supports;
			};
			const auto support = [](const GrabPick& a_strand, float a_weight) { return ClothSupport{ a_strand.index, a_strand.point, a_weight }; };
			consider(seen.front().point, { support(seen.front(), 1.0f) });
			if (a_grid) {
				VisitTriangles(seen, a_span, [&](const GrabPick& a_first, const GrabPick& a_second, const GrabPick& a_third) {
					Vec3 point;
					static_cast<void>(DistanceToTriangle({}, a_first.point, a_second.point, a_third.point, point));
					const auto weights = CornerWeights(point, a_first.point, a_second.point, a_third.point);
					if (weights != std::array<float, 3>{})
						consider(point, { support(a_first, weights[0]), support(a_second, weights[1]), support(a_third, weights[2]) });
				});
				AddFourthCorner(best, seen);
			}
			const bool insideTriangle = best.supports.size() > 2;
			if (!insideTriangle) {
				VisitEdges(seen, a_span, [&](const GrabPick& a_first, const GrabPick& a_second) {
					const float share = ShareAlong({}, a_first.point, a_second.point);
					consider(a_first.point + (a_second.point - a_first.point) * share, { support(a_first, 1.0f - share), support(a_second, share) });
				});
			}
			best.point = heldPoint(best.supports);
			for (ClothSupport& held : best.supports)
				held.point = place(held);
			return best;
		}

		/** @brief Shares a point of a strand hdtSMP64 simulates between the bones at the ends of its stretch, because it holds nothing between them. */
		void HoldByBones(std::vector<ClothSupport>& a_supports, std::span<const GrabCandidate> a_candidates)
		{
			std::vector<ClothSupport> bones;
			for (const ClothSupport& support : a_supports) {
				const GrabCandidate& stretch = a_candidates[support.index];
				const auto parent = std::ranges::find_if(a_candidates, [&stretch](const GrabCandidate& a_other) { return SameStrand(a_other, stretch) && a_other.bone != stretch.bone && Length(a_other.origin - stretch.start) < kSamePlace; });
				const float share = parent != a_candidates.end() ? ShareAlong(support.point, stretch.start, stretch.origin) : 1.0f;
				bones.push_back({ support.index, stretch.origin, support.weight * share });
				if (parent != a_candidates.end())
					bones.push_back({ static_cast<std::size_t>(parent - a_candidates.begin()), parent->origin, support.weight * (1.0f - share) });
			}
			a_supports = std::move(bones);
		}
	}

	std::optional<ClothPick> PickCloth(std::span<const GrabCandidate> a_candidates, const GrabHandShape& a_hand, float a_reach)
	{
		if (a_hand.segmentCount == 0 || a_hand.segmentCount > a_hand.segments.size())
			return std::nullopt;
		GrabHandShape shape = a_hand;
		shape.behindPalm = kGrabClothThickness;
		const auto& fingers = a_hand.segments[a_hand.segmentCount - 1];
		const Vec3 middle = (fingers[0] + fingers[1]) * 0.5f;
		const auto distanceTo = [&shape](const Vec3& a_point) { return NearestToHand(shape, a_point, a_point).distance; };
		std::optional<ClothPick> nearest;
		VisitSystems(
			a_candidates, middle, middle, [](const GrabCandidate& a_candidate) { return a_candidate.material != HapticMaterial::Hair; },
			[&](const GrabCandidate& a_nearest, std::span<const GrabPick> a_strands) {
				ClothPick pick = NearestCloth(middle, a_strands, FeelOf(a_nearest.material).sheetSpan, a_nearest.material == HapticMaterial::Banner, [&](const Vec3& a_point) { return distanceTo(a_point) <= a_reach; });
				pick.distance = distanceTo(pick.point);
				if (pick.supports.empty() || !(pick.distance <= a_reach) || (nearest && pick.distance >= nearest->distance))
					return;
				if (a_nearest.external)
					HoldByBones(pick.supports, a_candidates);
				nearest = std::move(pick);
			});
		if (!nearest)
			return nearest;
		std::erase_if(nearest->supports, [](const ClothSupport& a_support) { return a_support.weight < kLeastWeight; });
		float total = 0.0f;
		for (const ClothSupport& support : nearest->supports)
			total += support.weight;
		for (ClothSupport& support : nearest->supports)
			support.weight /= total;
		return nearest;
	}

	ClothHold TakeCloth(const ClothPick& a_cloth, const Transform& a_hand)
	{
		Vec3 held;
		for (const ClothSupport& support : a_cloth.supports)
			held = held + support.point * support.weight;
		ClothHold hold;
		hold.anchor = a_hand.Inverse().TransformPoint(held);
		for (const ClothSupport& support : a_cloth.supports)
			hold.shares.push_back({ support.weight, support.point - held, support.point - held });
		return hold;
	}

	HoldStrain PullCloth(ClothHold& a_hold, std::span<const HeldStrand> a_strands, const Vec3& a_hand, float a_frameSeconds) noexcept
	{
		const std::size_t count = std::min(a_hold.shares.size(), a_strands.size());
		if (count == 0)
			return {};
		HeldStrand held;
		float squares = 0.0f;
		bool rooted = true;
		for (std::size_t index = 0; index < count; ++index) {
			const float weight = a_hold.shares[index].weight;
			rooted &= a_strands[index].restLength > 0.0f;
			held.point = held.point + a_strands[index].point * weight;
			held.root = held.root + a_strands[index].root * weight;
			held.restLength += a_strands[index].restLength * weight;
			squares += weight * weight;
		}
		const Vec3 left = a_hand - held.point;
		const float ease = 1.0f - std::exp(-std::max(a_frameSeconds, 0.0f) / kClothEaseSeconds);
		for (std::size_t index = 0; index < count; ++index) {
			ClothHold::Share& share = a_hold.shares[index];
			const Vec3 target = a_strands[index].point + left * (share.weight / squares);
			share.next = share.next + (target - a_hand - share.next) * ease;
			share.offset = share.offset + (share.next - share.offset) * ease;
		}
		return { Length(left), rooted ? HoldOverreach(a_hand, held.root, held.restLength) : 0.0f };
	}
}
