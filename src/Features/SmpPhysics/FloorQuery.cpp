#include "Features/SmpPhysics/FloorQuery.h"

#include "Utils/ActorUtils.h"
#include "smp/FloorFit.h"

#include <array>

namespace SmpPhysics
{
	namespace
	{
		constexpr float kRayLift = 30.0f;     ///< Rays start this far above the point, so one resting on the floor still finds it.
		constexpr float kRayDrop = 300.0f;    ///< And end this far below it.
		constexpr float kRingRadius = 25.0f;  ///< How far from the point the surrounding rays are.

		std::optional<Vec3> FloorBelow(RE::Actor& a_actor, const Vec3& a_point)
		{
			const RE::NiPoint3 from{ a_point.x, a_point.y, a_point.z + kRayLift };
			const RE::NiPoint3 to{ a_point.x, a_point.y, a_point.z - kRayDrop };
			const auto hit = Util::FirstOccluder(a_actor, from, to, Util::RayTargets::FixedGeometry);
			if (!hit)
				return std::nullopt;
			return Vec3{ from.x, from.y, from.z - hit->distance };
		}
	}

	std::optional<Transform> SampleWorldFloor(RE::Actor& a_actor, const Vec3& a_point)
	{
		ZoneScopedN("SmpPhysics::SampleWorldFloor");
		const std::optional<Vec3> centre = FloorBelow(a_actor, a_point);
		if (!centre)
			return std::nullopt;
		std::array<Vec3, 4> ring{};
		std::size_t count = 0;
		for (const Vec3& offset : { Vec3{ kRingRadius, 0.0f, 0.0f }, Vec3{ -kRingRadius, 0.0f, 0.0f }, Vec3{ 0.0f, kRingRadius, 0.0f }, Vec3{ 0.0f, -kRingRadius, 0.0f } }) {
			if (const std::optional<Vec3> hit = FloorBelow(a_actor, a_point + offset))
				ring[count++] = *hit;
		}
		return FitFloor(*centre, { ring.data(), count });
	}
}
