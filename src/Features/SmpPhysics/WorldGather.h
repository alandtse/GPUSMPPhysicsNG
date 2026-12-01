// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "Utils/HavokTriangles.h"
#include "smp/BackgroundResult.h"
#include "smp/WorldBodyCache.h"
#include "smp/WorldPool.h"
#include "smp/WorldRefresh.h"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <vector>

namespace RE
{
	class Actor;
	class bhkWorld;
}

namespace SmpPhysics
{
	/** @brief Game units above an actor's feet that a gather is centred on. */
	inline constexpr float kWorldCentreHeight = 64.0f;

	/** @brief The fixed bodies near some centres, and what reading them cost. */
	struct FixedBodies
	{
		std::vector<WorldSoup> soups;             ///< Triangles of the bodies whose bounds reached a centre.
		std::size_t decoded{};                    ///< Bodies among them decoded by this walk rather than cached.
		Util::HavokTriangles::ShapeStats shapes;  ///< Shapes this walk's decoding could not turn into triangles.
		std::size_t pointsOutsideBounds{};        ///< Points this walk decoded outside their own shape's bounds.
		std::int64_t lockMicroseconds{};          ///< Time spent holding the world's read lock.
		std::uint64_t signature{};                ///< FixedSignature as of the walk, taken under the same lock.
	};

	/** @brief A value that changes when a fixed body is added, removed, moved or given another shape. Game thread. */
	[[nodiscard]] std::uint64_t FixedSignature(RE::bhkWorld& a_world);

	/** @brief Keeps a world pool current for the characters being simulated. Game thread. */
	class WorldFeed
	{
	public:
		/**
		 * @brief Gathers again when the pool no longer fits the world or the characters in it; the pool is built off thread
		 *        and handed over by a later call.
		 * @param a_world The world to feed from, or null to feed nothing.
		 * @param a_space The cell or worldspace the characters are in.
		 * @param a_centres Character positions in that world, in game units.
		 * @return The pool to use from now on, null meaning none; empty when the last one still holds.
		 */
		[[nodiscard]] std::optional<std::shared_ptr<const WorldPool>> Update(RE::bhkWorld* a_world, std::uint32_t a_space,
			std::span<const Vec3> a_centres, WorldRefresh::Time a_now);
		/** @brief How many gathers there were and what the last one found and cost. */
		[[nodiscard]] json Report() const;

	private:
		struct Built
		{
			WorldPool pool;
			std::int64_t microseconds{};
		};

		WorldRefresh refresh;
		WorldBodyCache cache;
		BackgroundResult<Built> build;
		std::size_t gathers{};
		std::size_t changedBodyGathers{};  ///< Gathers made because the fixed bodies changed.
		std::size_t bodies{};
		std::size_t decodedBodies{};
		std::size_t triangles{};
		bool truncated{};
		std::int64_t lockMicroseconds{};
		std::int64_t buildMicroseconds{};
		std::int64_t signatureMicroseconds{};
	};

	/**
	 * @brief Reads the fixed bodies whose bounds come within a_radius of a centre. Game thread.
	 * @param a_centres World positions in game units.
	 * @param a_cache Keeps decoded bodies between walks of one world; clear it when the world changes.
	 */
	[[nodiscard]] FixedBodies CollectFixedBodies(RE::bhkWorld& a_world, std::span<const Vec3> a_centres, float a_radius, WorldBodyCache& a_cache);

	/**
	 * @brief Gathers the world triangles around an actor and checks which way they face. Game thread.
	 * @details Casts a grid of downward rays and a ring of level ones, and counts the pool triangles at each hit by
	 *          whether their normal opposes the ray.
	 */
	[[nodiscard]] json ReportWorldPool(RE::Actor& a_actor, float a_radius);
}
