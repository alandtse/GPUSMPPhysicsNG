// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#include "Features/SmpPhysics/WorldGather.h"

#include "Utils/ActorUtils.h"
#include "Utils/ObjectCapsule.h"
#include "Utils/ShapeSurvey.h"

#include <array>
#include <chrono>
#include <cmath>
#include <numbers>
#include <string>
#include <vector>

namespace SmpPhysics
{
	namespace
	{
		constexpr float kCentreHeight = 64.0f;    ///< Game units above an actor's feet that the gather and its rays start from.
		constexpr float kFloorRayReach = 300.0f;  ///< Game units a downward winding ray travels.
		constexpr int kGridSize = 5;
		constexpr float kGridSpacing = 50.0f;
		constexpr int kLevelRays = 16;
		constexpr float kHitTolerance = 2.0f;  ///< Game units between a ray hit and the pool triangle taken to be it.

		/** @brief Adds one winding ray's outcome to the totals, by which way the pool faces at its hit. */
		void CastWindingRay(RE::Actor& a_actor, const WorldPool& a_pool, const RE::NiPoint3& a_from, const RE::NiPoint3& a_to, json& a_totals)
		{
			const auto hit = Util::FirstOccluder(a_actor, a_from, a_to, Util::RayTargets::FixedGeometry);
			if (!hit)
				return;
			RE::NiPoint3 direction = a_to - a_from;
			direction.Unitize();
			const RE::NiPoint3 point = a_from + direction * hit->distance;
			const FacingCount facing = CountFacing(a_pool, { point.x, point.y, point.z }, { direction.x, direction.y, direction.z }, kHitTolerance);
			const char* outcome = facing.front && facing.back ? "both" : facing.front ? "frontOnly" :
			                                                         facing.back      ? "backOnly" :
			                                                                            "unmatched";
			a_totals[outcome] = a_totals.value(outcome, 0) + 1;
		}

		[[nodiscard]] json WindingCheck(RE::Actor& a_actor, const WorldPool& a_pool, const RE::NiPoint3& a_centre)
		{
			json down = json::object();
			json level = json::object();
			constexpr int middle = kGridSize / 2;
			for (int row = 0; row < kGridSize; ++row) {
				for (int column = 0; column < kGridSize; ++column) {
					const RE::NiPoint3 from{ a_centre.x + static_cast<float>(column - middle) * kGridSpacing,
						a_centre.y + static_cast<float>(row - middle) * kGridSpacing, a_centre.z };
					CastWindingRay(a_actor, a_pool, from, { from.x, from.y, from.z - kFloorRayReach }, down);
				}
			}
			const float reach = static_cast<float>(middle) * kGridSpacing * 2.0f;
			for (int ray = 0; ray < kLevelRays; ++ray) {
				const float angle = 2.0f * std::numbers::pi_v<float> * static_cast<float>(ray) / static_cast<float>(kLevelRays);
				CastWindingRay(a_actor, a_pool, a_centre, { a_centre.x + std::cos(angle) * reach, a_centre.y + std::sin(angle) * reach, a_centre.z }, level);
			}
			return { { "down", down }, { "level", level } };
		}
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
			{ "unsupportedTypes", unsupportedTypes }, { "winding", WindingCheck(a_actor, gather.pool, centre) } };
	}
}
