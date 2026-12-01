// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "GpuRigPacking.h"
#include "Math.h"
#include "TriangleBvh.h"

#include <cstddef>
#include <memory>
#include <span>
#include <vector>

namespace SmpPhysics
{
	/** @brief Most world triangles the pool holds; the nearest ones beyond it are dropped. */
	inline constexpr std::size_t kMaxWorldTriangles = 32768;

	/** @brief Distance a sphere's contact reaches past a world face, as a surface margin does, in Skyrim units. */
	inline constexpr float kWorldMargin = 0.0f;
	/** @brief How far behind a world face a sphere's centre may sit and still be held out, in Skyrim units. */
	inline constexpr float kWorldPenetration = 4.0f;
	/** @brief How far past that allowance a one-sided world face is searched, as a surface's deep push; zero for no second search. */
	inline constexpr float kWorldDeepReach = 0.0f;

	/**
	 * @brief Keeps the triangles whose box comes within a_radius of any centre, nearest first.
	 * @details Non-finite and zero-area triangles are left out, as BuildWorldPool would drop them.
	 * @param a_soup World-space triangles as three consecutive points each.
	 * @param a_truncated Set when more triangles qualified than a_cap, so the ones past it were dropped.
	 * @return The kept triangles as three consecutive points each, in the same form.
	 */
	[[nodiscard]] std::vector<Vec3> SelectWorldTriangles(std::span<const Vec3> a_soup, std::span<const Vec3> a_centres, float a_radius,
		std::size_t a_cap, bool& a_truncated);

	/** @brief The world's static triangles as packed records in leaf order, and the hierarchy over them. */
	struct WorldPool
	{
		std::vector<GpuRig::SurfaceTriangle> triangles;
		std::vector<BvhNode> nodes;
		bool truncated{};  ///< Whether more triangles were offered than kMaxWorldTriangles.
	};

	struct FacingCount
	{
		std::size_t front{};  ///< Triangles whose normal opposes the direction.
		std::size_t back{};
	};

	/** @brief Counts the pool triangles whose face passes within a_tolerance of a point, by which way they face a ray travelling along a_direction. */
	[[nodiscard]] FacingCount CountFacing(const WorldPool& a_pool, const Vec3& a_point, const Vec3& a_direction, float a_tolerance) noexcept;

	/** @brief Builds the hierarchy and packed records over a soup of triangles, three points each, dropping the unusable ones. */
	[[nodiscard]] WorldPool BuildWorldPool(const std::vector<Vec3>& a_soup);

	/** @brief One body's triangles, three points each, shared with a build that may outlive its owner. */
	using WorldSoup = std::shared_ptr<const std::vector<Vec3>>;

	/** @brief The pool of the triangles among several bodies' that come within a_radius of a centre, nearest first. */
	[[nodiscard]] WorldPool BuildNearPool(std::span<const WorldSoup> a_bodies, std::span<const Vec3> a_centres, float a_radius);
}
