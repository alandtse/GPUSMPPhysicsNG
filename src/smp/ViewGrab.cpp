#include "ViewGrab.h"

#include <algorithm>
#include <utility>

namespace SmpPhysics
{
	std::optional<ViewAim> AimAlongView(std::span<const GrabCandidate> a_candidates, const Vec3& a_eye, const Vec3& a_direction, float a_reach)
	{
		const auto between = [&](float a_from, float a_to) {
			GrabHandShape shape;
			shape.segments[0] = { a_eye + a_direction * a_from, a_eye + a_direction * a_to };
			shape.segmentCount = 1;
			return shape;
		};
		const auto alongOf = [&](const Vec3& a_point) { return std::clamp(Dot(a_point - a_eye, a_direction), 0.0f, a_reach); };

		std::optional<float> strand;
		std::optional<float> clothStart;
		float clothEnd = 0.0f;
		for (const GrabPick& pick : PickGrabCandidates(a_candidates, between(0.0f, a_reach), kWidestSheet, a_candidates.size())) {
			const float along = alongOf(pick.point);
			if (pick.distance <= kGrabReach)
				strand = std::min(strand.value_or(along), along);
			if (a_candidates[pick.index].material != HapticMaterial::Hair) {
				clothStart = std::min(clothStart.value_or(along), along);
				clothEnd = std::max(clothEnd, along);
			}
		}
		if (clothStart) {
			const float end = std::min(clothEnd, strand.value_or(clothEnd));
			for (float along = *clothStart; along <= end + kGrabReach; along += kGrabReach) {
				auto cloth = PickCloth(a_candidates, between(along, along), kGrabReach);
				if (!cloth)
					continue;
				const float clothAlong = alongOf(cloth->point);
				if (strand && *strand <= clothAlong + kGrabReach)
					break;
				return ViewAim{ clothAlong, {}, std::move(cloth) };
			}
		}
		if (!strand)
			return std::nullopt;
		auto strands = PickGrabCandidates(a_candidates, between(*strand, *strand), kGrabReach, kMaxGrabPinsPerHand);
		if (strands.empty())
			return std::nullopt;
		return ViewAim{ *strand, std::move(strands), std::nullopt };
	}
}
