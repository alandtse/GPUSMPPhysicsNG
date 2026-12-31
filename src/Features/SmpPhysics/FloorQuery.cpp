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
			const std::optional<float> height = SurfaceBelow(a_actor, a_point + Vec3{ 0.0f, 0.0f, kRayLift });
			if (!height)
				return std::nullopt;
			return Vec3{ a_point.x, a_point.y, *height };
		}
	}

	std::optional<float> SurfaceBelow(RE::Actor& a_actor, const Vec3& a_from)
	{
		const RE::NiPoint3 from{ a_from.x, a_from.y, a_from.z };
		const RE::NiPoint3 to{ a_from.x, a_from.y, a_from.z - kRayLift - kRayDrop };
		const auto hit = Util::FirstOccluder(a_actor, from, to, Util::RayTargets::FixedGeometry);
		return hit ? std::optional<float>{ from.z - hit->distance } : std::nullopt;
	}

	std::optional<float> WallAlong(RE::Actor& a_actor, const Vec3& a_from, const Vec3& a_direction, float a_reach)
	{
		const Vec3 to = a_from + a_direction * a_reach;
		const auto hit = Util::FirstOccluder(a_actor, { a_from.x, a_from.y, a_from.z }, { to.x, to.y, to.z }, Util::RayTargets::FixedGeometry);
		return hit ? std::optional<float>{ hit->distance } : std::nullopt;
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
