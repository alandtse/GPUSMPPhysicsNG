// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#include "Features/SmpPhysics/WorldGather.h"

#include "Utils/ActorUtils.h"
#include "Utils/ObjectCapsule.h"
#include "Utils/ShapeSurvey.h"

#include <array>
#include <chrono>
#include <string>
#include <vector>

namespace SmpPhysics
{
	namespace
	{
		constexpr float kCentreHeight = 64.0f;  ///< Game units above an actor's feet that the gather starts from.
	}

	FixedTriangles GatherFixedTriangles(RE::bhkWorld& a_world, std::span<const Vec3> a_centres, float a_radius)
	{
		using Clock = std::chrono::steady_clock;
		const auto microseconds = [](Clock::duration a_span) { return std::chrono::duration_cast<std::chrono::microseconds>(a_span).count(); };
		FixedTriangles result;
		std::vector<Util::CompressedMesh::Point> soup;
		const auto lockBegan = Clock::now();
		{
			// A shape's memory is only safe under the lock, so the decode happens inside it.
			const RE::BSReadLockGuard lock(a_world.worldLock);
			RE::hkpWorld* havok = a_world.GetWorld1();
			const RE::hkpSimulationIsland* island = havok ? havok->fixedIsland : nullptr;
			if (island) {
				for (RE::hkpEntity* entity : island->entities) {
					if (!entity || static_cast<Util::ObjectCapsule::Motion>(entity->motion.type.get()) != Util::ObjectCapsule::Motion::kFixed ||
						!Util::IsFixedGeometry(entity->collidable.GetCollisionLayer()))
						continue;
					const RE::hkpShape* shape = entity->collidable.GetShape();
					if (!shape)
						continue;
					const auto [low, high] = Util::HavokTriangles::GameBounds(*shape, entity->motion.motionState.transform);
					if (!std::ranges::any_of(a_centres, [&](const Vec3& a_centre) {
							return Util::ShapeSurvey::BoxTouchesSphere(low, high, { a_centre.x, a_centre.y, a_centre.z }, a_radius);
						}))
						continue;
					++result.bodies;
					const std::size_t before = soup.size();
					Util::HavokTriangles::AppendShapeTriangles(*shape, entity->motion.motionState.transform, soup, result.shapes);
					for (std::size_t at = before; at < soup.size(); ++at) {
						for (std::size_t axis = 0; axis < 3; ++axis) {
							if (soup[at][axis] < low[axis] - Util::ShapeSurvey::kBoundsTolerance || soup[at][axis] > high[axis] + Util::ShapeSurvey::kBoundsTolerance) {
								++result.pointsOutsideBounds;
								break;
							}
						}
					}
				}
			}
		}
		const auto buildBegan = Clock::now();
		result.lockMicroseconds = microseconds(buildBegan - lockBegan);

		std::vector<Vec3> points;
		points.reserve(soup.size());
		for (const Util::CompressedMesh::Point& point : soup)
			points.push_back({ point[0], point[1], point[2] });
		bool truncated = false;
		result.pool = BuildWorldPool(SelectWorldTriangles(points, a_centres, a_radius, kMaxWorldTriangles, truncated));
		result.pool.truncated = truncated;
		result.buildMicroseconds = microseconds(Clock::now() - buildBegan);
		return result;
	}

	json ReportWorldPool(RE::Actor& a_actor, float a_radius)
	{
		RE::TESObjectCELL* cell = a_actor.GetParentCell();
		RE::bhkWorld* world = cell ? cell->GetbhkWorld() : nullptr;
		if (!world)
			return { { "error", "the actor's cell has no havok world" } };

		const RE::NiPoint3 centre = a_actor.GetPosition() + RE::NiPoint3{ 0.0f, 0.0f, kCentreHeight };
		const std::array<Vec3, 1> centres{ Vec3{ centre.x, centre.y, centre.z } };
		const FixedTriangles gather = GatherFixedTriangles(*world, centres, a_radius);

		json unsupportedTypes = json::object();
		for (const auto& [type, count] : gather.shapes.unsupportedTypes)
			unsupportedTypes[std::to_string(type)] = count;
		return { { "radius", a_radius }, { "centre", { centre.x, centre.y, centre.z } }, { "bodies", gather.bodies },
			{ "triangles", gather.pool.triangles.size() }, { "nodes", gather.pool.nodes.size() }, { "truncated", gather.pool.truncated },
			{ "pointsOutsideBounds", gather.pointsOutsideBounds }, { "lockMicroseconds", gather.lockMicroseconds },
			{ "buildMicroseconds", gather.buildMicroseconds }, { "unsupported", gather.shapes.unsupported },
			{ "unsupportedTypes", unsupportedTypes } };
	}
}
