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
	/** @brief Whether an axis-aligned box comes within a_radius of a point. */
	[[nodiscard]] constexpr bool BoxTouchesSphere(const std::array<float, 3>& a_min, const std::array<float, 3>& a_max, const std::array<float, 3>& a_centre, float a_radius)
	{
		float squared = 0.0f;
		for (std::size_t axis = 0; axis < 3; ++axis) {
			const float nearest = std::clamp(a_centre[axis], a_min[axis], a_max[axis]);
			squared += (a_centre[axis] - nearest) * (a_centre[axis] - nearest);
		}
		return squared <= a_radius * a_radius;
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
