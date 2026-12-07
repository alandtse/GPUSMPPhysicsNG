// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "Utils/CompressedMesh.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

/** @brief Triangles of the simple havok shapes, in the shape's own frame, kept free of the engine so they can be tested. */
namespace Util::ShapeTriangles
{
	using Point = CompressedMesh::Point;

	/** @brief Whether a list shape's child is simulated: its bit in the enabled mask, or always when nothing is disabled or the child is past the mask. */
	[[nodiscard]] inline bool IsListChildEnabled(std::span<const std::uint32_t> a_enabledWords, std::uint32_t a_disabledCount, std::size_t a_index) noexcept
	{
		constexpr std::size_t kWordBits = 32;
		const std::size_t word = a_index / kWordBits;
		if (a_disabledCount == 0 || word >= a_enabledWords.size())
			return true;
		return ((a_enabledWords[word] >> (a_index % kWordBits)) & 1u) != 0;
	}

	namespace Detail
	{
		inline constexpr float kNormalLengthEpsilon = 1e-8f;
		inline constexpr float kDuplicateCosineTolerance = 1e-4f;
		inline constexpr float kDuplicateOffsetTolerance = 1e-3f;

		[[nodiscard]] inline SmpPhysics::Vec3 ToVec(const Point& a_point) noexcept
		{
			return { a_point[0], a_point[1], a_point[2] };
		}

		[[nodiscard]] inline Point FromVec(const SmpPhysics::Vec3& a_vector) noexcept
		{
			return { a_vector.x, a_vector.y, a_vector.z };
		}
	}

	/**
	 * @brief Appends a box as 12 triangles, counter-clockwise seen from outside.
	 * @param a_halfExtents The box's half extents, already including the convex radius.
	 */
	inline void AppendBox(const Point& a_halfExtents, std::vector<Point>& a_out)
	{
		std::array<Point, 8> corner;
		for (std::size_t index = 0; index < corner.size(); ++index)
			corner[index] = { (index & 1) ? a_halfExtents[0] : -a_halfExtents[0],
				(index & 2) ? a_halfExtents[1] : -a_halfExtents[1],
				(index & 4) ? a_halfExtents[2] : -a_halfExtents[2] };
		constexpr std::array<std::size_t, 36> kFaces{ 1, 3, 7, 1, 7, 5, 0, 4, 6, 0, 6, 2,
			2, 6, 7, 2, 7, 3, 0, 1, 5, 0, 5, 4, 4, 5, 7, 4, 7, 6, 0, 2, 3, 0, 3, 1 };
		for (std::size_t index = 0; index < kFaces.size(); index += 3)
			a_out.insert(a_out.end(), { corner[kFaces[index]], corner[kFaces[index + 1]], corner[kFaces[index + 2]] });
	}

	/**
	 * @brief Appends a convex hull as triangles, counter-clockwise seen from outside.
	 * @details A plane is xyz its outward unit normal and w its offset, so a point on it satisfies dot(normal, point) + w = 0.
	 *          The vertices are the core hull; each face is moved out by a_radius after it is fanned, and duplicate planes
	 *          are fanned once. A face needs at least three vertices within a_tolerance of its plane.
	 * @return false, appending nothing, when there are no planes or fewer than four usable faces.
	 */
	[[nodiscard]] inline bool AppendHull(std::span<const Point> a_vertices, std::span<const std::array<float, 4>> a_planes, float a_radius,
		float a_tolerance, std::vector<Point>& a_out)
	{
		if (a_planes.empty() || !(a_tolerance >= 0.0f))
			return false;

		std::vector<SmpPhysics::Vec3> normals;
		std::vector<float> offsets;
		for (const std::array<float, 4>& plane : a_planes) {
			const SmpPhysics::Vec3 normal = Detail::ToVec({ plane[0], plane[1], plane[2] });
			const float length = SmpPhysics::Length(normal);
			if (!std::isfinite(plane[3]) || !std::isfinite(normal.x) || !std::isfinite(normal.y) || !std::isfinite(normal.z) ||
				!(length > Detail::kNormalLengthEpsilon))
				continue;
			const SmpPhysics::Vec3 unit = SmpPhysics::Normalized(normal);
			const float offset = plane[3] / length;
			bool duplicate = false;
			for (std::size_t kept = 0; kept < normals.size(); ++kept) {
				if (SmpPhysics::Dot(unit, normals[kept]) > 1.0f - Detail::kDuplicateCosineTolerance &&
					std::fabs(offset - offsets[kept]) <= Detail::kDuplicateOffsetTolerance) {
					duplicate = true;
					break;
				}
			}
			if (duplicate)
				continue;
			normals.push_back(unit);
			offsets.push_back(offset);
		}

		std::vector<Point> appended;
		std::size_t faces = 0;
		for (std::size_t plane = 0; plane < normals.size(); ++plane) {
			const SmpPhysics::Vec3 normal = normals[plane];
			std::vector<std::pair<float, Point>> face;
			for (const Point& vertex : a_vertices) {
				if (!SmpPhysics::IsFiniteVector(Detail::ToVec(vertex)))
					continue;
				const float distance = SmpPhysics::Dot(normal, Detail::ToVec(vertex)) + offsets[plane];
				if (std::fabs(distance) <= a_tolerance)
					face.emplace_back(0.0f, vertex);
			}
			if (face.size() < 3)
				continue;

			Point centroid{ 0.0f, 0.0f, 0.0f };
			for (const auto& entry : face)
				centroid = { centroid[0] + entry.second[0], centroid[1] + entry.second[1], centroid[2] + entry.second[2] };
			const float count = static_cast<float>(face.size());
			centroid = { centroid[0] / count, centroid[1] / count, centroid[2] / count };

			const SmpPhysics::Vec3 across = SmpPhysics::AnyPerpendicular(normal);
			const SmpPhysics::Vec3 up = SmpPhysics::Cross(normal, across);
			for (auto& [angle, vertex] : face) {
				const SmpPhysics::Vec3 offset = Detail::ToVec(vertex) - Detail::ToVec(centroid);
				angle = std::atan2(SmpPhysics::Dot(offset, up), SmpPhysics::Dot(offset, across));
			}
			std::sort(face.begin(), face.end(), [](const auto& a_left, const auto& a_right) { return a_left.first < a_right.first; });

			const SmpPhysics::Vec3 translate = normal * a_radius;
			for (std::size_t index = 1; index + 1 < face.size(); ++index) {
				for (const std::size_t corner : { std::size_t{ 0 }, index, index + 1 })
					appended.push_back(Detail::FromVec(Detail::ToVec(face[corner].second) + translate));
			}
			++faces;
		}
		constexpr std::size_t kMinimumHullFaces = 4;
		if (faces < kMinimumHullFaces)
			return false;
		a_out.insert(a_out.end(), appended.begin(), appended.end());
		return true;
	}
}
