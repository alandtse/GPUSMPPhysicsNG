// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#include "Features/SmpPhysics/WorldGather.h"

#include "Utils/ActorUtils.h"
#include "Utils/ObjectCapsule.h"
#include "Utils/ShapeSurvey.h"

#include <array>
#include <bit>
#include <chrono>
#include <cmath>
#include <numbers>
#include <string>
#include <vector>

namespace SmpPhysics
{
	namespace
	{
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

		/** @brief Calls a_visit for every fixed body on a static layer; the caller holds the world's read lock. */
		template <typename F>
		void ForEachFixedBody(RE::bhkWorld& a_world, F&& a_visit)
		{
			RE::hkpWorld* havok = a_world.GetWorld1();
			const RE::hkpSimulationIsland* island = havok ? havok->fixedIsland : nullptr;
			if (!island)
				return;
			for (RE::hkpEntity* entity : island->entities) {
				if (!entity || static_cast<Util::ObjectCapsule::Motion>(entity->motion.type.get()) != Util::ObjectCapsule::Motion::kFixed ||
					!Util::IsFixedGeometry(entity->collidable.GetCollisionLayer()))
					continue;
				if (const RE::hkpShape* shape = entity->collidable.GetShape())
					a_visit(*entity, *shape);
			}
		}

		[[nodiscard]] std::uint64_t BodyHash(const RE::hkpEntity& a_entity, const RE::hkpShape& a_shape)
		{
			constexpr std::uint64_t kPrime = 0x100000001b3ull;
			std::uint64_t hash = reinterpret_cast<std::uintptr_t>(&a_entity);
			hash = hash * kPrime ^ reinterpret_cast<std::uintptr_t>(&a_shape);
			const RE::hkTransform& transform = a_entity.motion.motionState.transform;
			for (const RE::hkVector4* column : { &transform.rotation.col0, &transform.rotation.col1, &transform.rotation.col2, &transform.translation }) {
				for (int axis = 0; axis < 3; ++axis)
					hash = hash * kPrime ^ std::bit_cast<std::uint32_t>(column->quad.m128_f32[axis]);
			}
			return hash * kPrime;
		}

		[[nodiscard]] std::int64_t MicrosecondsSince(std::chrono::steady_clock::time_point a_began)
		{
			return std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - a_began).count();
		}

		/** @brief Decodes a body's triangles into the cache; the caller holds the world's read lock. */
		void Decode(const RE::hkpEntity& a_entity, const RE::hkpShape& a_shape, WorldBody& a_body, FixedBodies& a_result)
		{
			std::vector<Util::CompressedMesh::Point> points;
			Util::HavokTriangles::AppendShapeTriangles(a_shape, a_entity.motion.motionState.transform, points, a_result.shapes);
			auto soup = std::make_shared<std::vector<Vec3>>();
			soup->reserve(points.size());
			for (const Util::CompressedMesh::Point& point : points) {
				for (std::size_t axis = 0; axis < 3; ++axis) {
					if (point[axis] < a_body.low[axis] - Util::ShapeSurvey::kBoundsTolerance || point[axis] > a_body.high[axis] + Util::ShapeSurvey::kBoundsTolerance) {
						++a_result.pointsOutsideBounds;
						break;
					}
				}
				soup->push_back({ point[0], point[1], point[2] });
			}
			a_body.triangles = std::move(soup);
			++a_result.decoded;
		}
	}

	std::uint64_t FixedSignature(RE::bhkWorld& a_world)
	{
		ZoneScopedN("SmpPhysics::WorldSignature");
		const RE::BSReadLockGuard lock(a_world.worldLock);
		// A sum, so the island reordering its entities changes nothing.
		std::uint64_t signature = 0;
		ForEachFixedBody(a_world, [&signature](const RE::hkpEntity& a_entity, const RE::hkpShape& a_shape) { signature += BodyHash(a_entity, a_shape); });
		return signature;
	}

	std::optional<std::shared_ptr<const WorldPool>> WorldFeed::Update(RE::bhkWorld* a_world, std::uint32_t a_space,
		std::span<const Vec3> a_centres, WorldRefresh::Time a_now)
	{
		std::optional<std::shared_ptr<const WorldPool>> publish;
		if (refresh.Enter({ reinterpret_cast<std::uintptr_t>(a_world), a_space })) {
			publish.emplace(nullptr);
			build.Discard();
			cache.Clear();
		}
		if (auto built = build.Take()) {
			triangles = built->pool.triangles.size();
			truncated = built->pool.truncated;
			buildMicroseconds = built->microseconds;
			publish.emplace(std::make_shared<const WorldPool>(std::move(built->pool)));
		}
		if (!a_world || a_centres.empty() || build.Busy())
			return publish;
		bool due = refresh.GatherDue(a_centres, a_now);
		if (!due && refresh.SignatureDue(a_now)) {
			const auto began = std::chrono::steady_clock::now();
			due = refresh.NoteSignature(FixedSignature(*a_world), a_now);
			signatureMicroseconds = MicrosecondsSince(began);
			changedBodyGathers += due ? 1 : 0;
		}
		if (!due)
			return publish;
		FixedBodies found = CollectFixedBodies(*a_world, a_centres, kWorldGatherRadius, cache);
		refresh.NoteGather(a_centres, found.signature, a_now);
		++gathers;
		bodies = found.soups.size();
		decodedBodies = found.decoded;
		lockMicroseconds = found.lockMicroseconds;
		build.Start([soups = std::move(found.soups), centres = std::vector<Vec3>(a_centres.begin(), a_centres.end())] {
			ZoneScopedN("SmpPhysics::BuildWorld");
			const auto began = std::chrono::steady_clock::now();
			Built built{ BuildNearPool(soups, centres, kWorldGatherRadius) };
			built.microseconds = MicrosecondsSince(began);
			return built;
		});
		return publish;
	}

	json WorldFeed::Report() const
	{
		return { { "gathers", gathers }, { "changedBodyGathers", changedBodyGathers }, { "bodies", bodies }, { "decodedBodies", decodedBodies }, { "triangles", triangles }, { "truncated", truncated },
			{ "lockMicroseconds", lockMicroseconds }, { "buildMicroseconds", buildMicroseconds }, { "signatureMicroseconds", signatureMicroseconds } };
	}

	FixedBodies CollectFixedBodies(RE::bhkWorld& a_world, std::span<const Vec3> a_centres, float a_radius, WorldBodyCache& a_cache)
	{
		ZoneScopedN("SmpPhysics::GatherWorld");
		FixedBodies result;
		const auto began = std::chrono::steady_clock::now();
		{
			ZoneScopedN("SmpPhysics::GatherWorldLocked");
			// A shape's memory is only safe under the lock, so the decode happens inside it.
			const RE::BSReadLockGuard lock(a_world.worldLock);
			a_cache.BeginWalk();
			ForEachFixedBody(a_world, [&](const RE::hkpEntity& a_entity, const RE::hkpShape& a_shape) {
				const std::uint64_t hash = BodyHash(a_entity, a_shape);
				result.signature += hash;
				const auto [body, added] = a_cache.Visit(hash);
				if (added) {
					const auto [low, high] = Util::HavokTriangles::GameBounds(a_shape, a_entity.motion.motionState.transform);
					body.low = low;
					body.high = high;
				}
				if (!std::ranges::any_of(a_centres, [&](const Vec3& a_centre) {
						return Util::ShapeSurvey::BoxTouchesSphere(body.low, body.high, { a_centre.x, a_centre.y, a_centre.z }, a_radius);
					}))
					return;
				if (!body.triangles)
					Decode(a_entity, a_shape, body, result);
				result.soups.push_back(body.triangles);
			});
			a_cache.EndWalk();
		}
		result.lockMicroseconds = MicrosecondsSince(began);
		return result;
	}

	json ReportWorldPool(RE::Actor& a_actor, float a_radius)
	{
		RE::TESObjectCELL* cell = a_actor.GetParentCell();
		RE::bhkWorld* world = cell ? cell->GetbhkWorld() : nullptr;
		if (!world)
			return { { "error", "the actor's cell has no havok world" } };

		const RE::NiPoint3 centre = a_actor.GetPosition() + RE::NiPoint3{ 0.0f, 0.0f, kWorldCentreHeight };
		const std::array<Vec3, 1> centres{ Vec3{ centre.x, centre.y, centre.z } };
		WorldBodyCache fresh;  // every body is decoded, so the shape counts below are complete
		const FixedBodies found = CollectFixedBodies(*world, centres, a_radius, fresh);
		const auto buildBegan = std::chrono::steady_clock::now();
		const WorldPool pool = BuildNearPool(found.soups, centres, a_radius);
		const std::int64_t buildMicroseconds = MicrosecondsSince(buildBegan);

		json unsupportedTypes = json::object();
		for (const auto& [type, count] : found.shapes.unsupportedTypes)
			unsupportedTypes[std::to_string(type)] = count;
		return { { "radius", a_radius }, { "centre", { centre.x, centre.y, centre.z } }, { "bodies", found.soups.size() },
			{ "triangles", pool.triangles.size() }, { "nodes", pool.nodes.size() }, { "truncated", pool.truncated },
			{ "pointsOutsideBounds", found.pointsOutsideBounds }, { "lockMicroseconds", found.lockMicroseconds },
			{ "buildMicroseconds", buildMicroseconds }, { "unsupported", found.shapes.unsupported },
			{ "unsupportedTypes", unsupportedTypes }, { "winding", WindingCheck(a_actor, pool, centre) } };
	}
}
