// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "Utils/HavokTriangles.h"
#include "smp/WorldPool.h"

#include <cstddef>
#include <cstdint>
#include <span>

namespace RE
{
	class Actor;
	class bhkWorld;
}

namespace SmpPhysics
{
	/** @brief The fixed world triangles near some centres, and what gathering them cost. */
	struct FixedTriangles
	{
		WorldPool pool;
		std::size_t bodies{};                     ///< Fixed bodies whose bounds reached a centre.
		Util::HavokTriangles::ShapeStats shapes;  ///< Shapes the decode could not turn into triangles.
		std::size_t pointsOutsideBounds{};        ///< Decoded points lying outside their own shape's bounds.
		std::int64_t lockMicroseconds{};          ///< Time spent holding the world's read lock.
		std::int64_t buildMicroseconds{};         ///< Time spent selecting and building after unlocking.
	};

	/**
	 * @brief Gathers the triangles of the fixed bodies whose bounds come within a_radius of a centre. Game thread.
	 * @param a_centres World positions in game units.
	 */
	[[nodiscard]] FixedTriangles GatherFixedTriangles(RE::bhkWorld& a_world, std::span<const Vec3> a_centres, float a_radius);

	/**
	 * @brief Gathers the world triangles around an actor and checks which way they face. Game thread.
	 * @details Casts a grid of downward rays and a ring of level ones, and counts the pool triangles at each hit by
	 *          whether their normal opposes the ray.
	 */
	[[nodiscard]] json ReportWorldPool(RE::Actor& a_actor, float a_radius);
}
