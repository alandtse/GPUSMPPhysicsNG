// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

/** @brief Arithmetic for counting the collision geometry near an actor, kept apart from the engine types so it can be tested. */
namespace Util::ShapeSurvey
{
	inline constexpr float kBoundsTolerance = 4.0f;  ///< Game units a decoded point may lie outside its shape's bounds: the shape's radius and rounding.

	inline constexpr float kMinimumMoppScale = 0.01f;  ///< References scale within 0.01 to 100; anything else is a misread.
	inline constexpr float kMaximumMoppScale = 100.0f;

	/** @brief The squared distance from a point to the nearest point of an axis-aligned box, zero inside it. */
	[[nodiscard]] constexpr float SquaredDistanceToBox(const std::array<float, 3>& a_min, const std::array<float, 3>& a_max, const std::array<float, 3>& a_point)
	{
		float squared = 0.0f;
		for (std::size_t axis = 0; axis < 3; ++axis) {
			const float nearest = std::clamp(a_point[axis], a_min[axis], a_max[axis]);
			squared += (a_point[axis] - nearest) * (a_point[axis] - nearest);
		}
		return squared;
	}

	/** @brief Whether an axis-aligned box comes within a_radius of a point. */
	[[nodiscard]] constexpr bool BoxTouchesSphere(const std::array<float, 3>& a_min, const std::array<float, 3>& a_max, const std::array<float, 3>& a_centre, float a_radius)
	{
		return SquaredDistanceToBox(a_min, a_max, a_centre) <= a_radius * a_radius;
	}

	/**
	 * @brief The scale of a scaled mesh, from the w of its unscaled and scaled MOPP code info, which the engine divides by it.
	 * @return 1 when either value cannot give a positive scale.
	 */
	[[nodiscard]] constexpr float MoppScale(float a_originalW, float a_scaledW)
	{
		const float scale = a_originalW > 0.0f && a_scaledW > 0.0f ? a_originalW / a_scaledW : 1.0f;
		return scale >= kMinimumMoppScale && scale <= kMaximumMoppScale ? scale : 1.0f;
	}

	/**
	 * @brief Triangles in one chunk of a compressed mesh: its strips first, then the indices left over as a plain list.
	 * @param a_indexCount Indices the chunk holds.
	 * @param a_stripLengths Indices each strip takes; a strip of n indices is n - 2 triangles.
	 */
	[[nodiscard]] constexpr std::size_t ChunkTriangles(std::size_t a_indexCount, std::span<const std::uint16_t> a_stripLengths)
	{
		std::size_t triangles = 0;
		std::size_t stripped = 0;
		for (const std::uint16_t length : a_stripLengths) {
			stripped += length;
			triangles += length >= 3 ? length - 2u : 0u;
		}
		return triangles + (a_indexCount > stripped ? (a_indexCount - stripped) / 3 : 0);
	}
}
