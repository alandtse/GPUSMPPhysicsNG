// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "Utils/CompressedMesh.h"

#include <array>
#include <cstddef>
#include <map>
#include <utility>
#include <vector>

namespace RE
{
	class hkTransform;
	class hkpShape;
}

/** @brief Decodes the collision geometry of havok shapes into world-space triangles. */
namespace Util::HavokTriangles
{
	inline constexpr int kMaxShapeDepth = 8;  ///< Wrapper shapes a walk descends through before giving up.

	/** @brief A shape's axis-aligned bounds under a body transform, low then high, in game units. */
	[[nodiscard]] std::pair<std::array<float, 3>, std::array<float, 3>> GameBounds(const RE::hkpShape& a_shape, const RE::hkTransform& a_transform);

	/** @brief How much geometry a decode left out, by shape type. */
	struct ShapeStats
	{
		std::size_t unsupported{};
		std::map<int, std::size_t> unsupportedTypes;  ///< keyed by RE::hkpShapeType as an int
	};

	/**
	 * @brief Appends the world-space triangles of a shape in game units, three points each.
	 * @details Recurses through MOPP and list wrappers, and decodes boxes, convex hulls and compressed meshes. Every other
	 *          shape, including the transform and translate wrappers, only counts as unsupported in a_stats. The caller
	 *          holds the world's read lock, since a shape's memory is only safe under it.
	 */
	void AppendShapeTriangles(const RE::hkpShape& a_shape, const RE::hkTransform& a_transform, std::vector<CompressedMesh::Point>& a_out,
		ShapeStats& a_stats);
}
