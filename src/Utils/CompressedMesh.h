// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "smp/Math.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

/** @brief Decodes the triangles of a havok compressed mesh from plain arrays, so it can be tested without the engine. */
namespace Util::CompressedMesh
{
	using Point = std::array<float, 3>;

	/** @brief A translation, a unit quaternion (x, y, z, w) and a per-axis scale, applied scale first. */
	struct QsTransform
	{
		Point translation{ 0.0f, 0.0f, 0.0f };
		std::array<float, 4> rotation{ 0.0f, 0.0f, 0.0f, 1.0f };
		Point scale{ 1.0f, 1.0f, 1.0f };
	};

	[[nodiscard]] inline Point Apply(const QsTransform& a_transform, const Point& a_point) noexcept
	{
		const SmpPhysics::Quat rotation{ a_transform.rotation[3], a_transform.rotation[0], a_transform.rotation[1], a_transform.rotation[2] };
		const SmpPhysics::Vec3 turned = rotation.Rotate({ a_point[0] * a_transform.scale[0], a_point[1] * a_transform.scale[1], a_point[2] * a_transform.scale[2] });
		return { turned.x + a_transform.translation[0], turned.y + a_transform.translation[1], turned.z + a_transform.translation[2] };
	}

	/**
	 * @brief Appends a chunk's triangles, three points each, in the chunk's own space.
	 * @details A chunk stores each vertex as three 16-bit steps of a_error from a_offset. Its indices hold the strips first,
	 *          a_stripLengths indices each, then a plain list. A strip triangle that repeats an index is a stitch between
	 *          strips and is left out, as is any triangle with an index past the vertices.
	 */
	inline void DecodeChunk(std::span<const std::uint16_t> a_vertices, std::span<const std::uint16_t> a_indices, std::span<const std::uint16_t> a_stripLengths,
		const Point& a_offset, float a_error, std::vector<Point>& a_out)
	{
		const std::size_t vertexCount = a_vertices.size() / 3;
		const auto point = [&](std::uint16_t a_index) {
			const std::size_t at = static_cast<std::size_t>(a_index) * 3;
			return Point{ a_offset[0] + static_cast<float>(a_vertices[at]) * a_error, a_offset[1] + static_cast<float>(a_vertices[at + 1]) * a_error,
				a_offset[2] + static_cast<float>(a_vertices[at + 2]) * a_error };
		};
		const auto add = [&](std::uint16_t a_first, std::uint16_t a_second, std::uint16_t a_third) {
			if (a_first >= vertexCount || a_second >= vertexCount || a_third >= vertexCount || a_first == a_second || a_second == a_third || a_first == a_third)
				return;
			a_out.push_back(point(a_first));
			a_out.push_back(point(a_second));
			a_out.push_back(point(a_third));
		};
		std::size_t at = 0;
		for (const std::uint16_t length : a_stripLengths) {
			if (at + length > a_indices.size())
				return;
			for (std::size_t triangle = 0; triangle + 2 < length; ++triangle) {
				const std::uint16_t first = a_indices[at + triangle], second = a_indices[at + triangle + 1], third = a_indices[at + triangle + 2];
				// Every other triangle of a strip is wound the other way.
				if (triangle % 2 == 0)
					add(first, second, third);
				else
					add(second, first, third);
			}
			at += length;
		}
		for (; at + 2 < a_indices.size(); at += 3)
			add(a_indices[at], a_indices[at + 1], a_indices[at + 2]);
	}
}
