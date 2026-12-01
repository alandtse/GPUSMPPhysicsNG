// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#include "WorldPool.h"

#include "Utils/ShapeSurvey.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>

namespace SmpPhysics
{
	namespace
	{
		struct Triangle
		{
			const Vec3& a;
			const Vec3& b;
			const Vec3& c;
		};

		[[nodiscard]] Triangle Corners(std::span<const Vec3> a_soup, std::size_t a_triangle) noexcept
		{
			return { a_soup[a_triangle * 3], a_soup[a_triangle * 3 + 1], a_soup[a_triangle * 3 + 2] };
		}

		[[nodiscard]] bool IsUsable(const Triangle& a_triangle) noexcept
		{
			if (!IsFiniteVector(a_triangle.a) || !IsFiniteVector(a_triangle.b) || !IsFiniteVector(a_triangle.c))
				return false;
			return Length(Cross(a_triangle.b - a_triangle.a, a_triangle.c - a_triangle.a)) > GpuRig::kMinimumSurfaceTriangleArea;
		}

		[[nodiscard]] std::array<float, 3> ToArray(const Vec3& a_value) noexcept
		{
			return { a_value.x, a_value.y, a_value.z };
		}

		/** @brief Whether a point in a triangle's plane lies within its edges. */
		[[nodiscard]] bool IsOverFace(const Vec3& a_point, const Triangle& a_triangle, const Vec3& a_normal) noexcept
		{
			return Dot(Cross(a_triangle.b - a_triangle.a, a_point - a_triangle.a), a_normal) >= 0.0f &&
			       Dot(Cross(a_triangle.c - a_triangle.b, a_point - a_triangle.b), a_normal) >= 0.0f &&
			       Dot(Cross(a_triangle.a - a_triangle.c, a_point - a_triangle.c), a_normal) >= 0.0f;
		}
	}

	std::vector<Vec3> SelectWorldTriangles(std::span<const Vec3> a_soup, std::span<const Vec3> a_centres, float a_radius, std::size_t a_cap,
		bool& a_truncated)
	{
		a_truncated = false;
		std::vector<Vec3> selected;
		const std::size_t triangleCount = a_soup.size() / 3;
		if (triangleCount == 0 || a_centres.empty() || !(a_radius >= 0.0f))
			return selected;

		struct Candidate
		{
			float distance;
			std::size_t triangle;
		};
		std::vector<Candidate> candidates;
		for (std::size_t index = 0; index < triangleCount; ++index) {
			const Triangle triangle = Corners(a_soup, index);
			if (!IsUsable(triangle))
				continue;
			const std::array<float, 3> low{ std::min(triangle.a.x, std::min(triangle.b.x, triangle.c.x)),
				std::min(triangle.a.y, std::min(triangle.b.y, triangle.c.y)), std::min(triangle.a.z, std::min(triangle.b.z, triangle.c.z)) };
			const std::array<float, 3> high{ std::max(triangle.a.x, std::max(triangle.b.x, triangle.c.x)),
				std::max(triangle.a.y, std::max(triangle.b.y, triangle.c.y)), std::max(triangle.a.z, std::max(triangle.b.z, triangle.c.z)) };
			float nearest = std::numeric_limits<float>::max();
			for (const Vec3& centre : a_centres) {
				if (IsFiniteVector(centre))
					nearest = std::min(nearest, Util::ShapeSurvey::SquaredDistanceToBox(low, high, ToArray(centre)));
			}
			if (nearest <= a_radius * a_radius)
				candidates.push_back({ nearest, index });
		}

		std::sort(candidates.begin(), candidates.end(), [](const Candidate& a_left, const Candidate& a_right) {
			return a_left.distance != a_right.distance ? a_left.distance < a_right.distance : a_left.triangle < a_right.triangle;
		});
		if (candidates.size() > a_cap) {
			candidates.resize(a_cap);
			a_truncated = true;
		}
		selected.reserve(candidates.size() * 3);
		for (const Candidate& candidate : candidates) {
			const Triangle triangle = Corners(a_soup, candidate.triangle);
			selected.push_back(triangle.a);
			selected.push_back(triangle.b);
			selected.push_back(triangle.c);
		}
		return selected;
	}

	FacingCount CountFacing(const WorldPool& a_pool, const Vec3& a_point, const Vec3& a_direction, float a_tolerance) noexcept
	{
		FacingCount count;
		const auto corner = [](const GpuRig::Float4& a_value) { return Vec3{ a_value.x, a_value.y, a_value.z }; };
		for (const GpuRig::SurfaceTriangle& record : a_pool.triangles) {
			if (!(record.normalArea.w > 0.0f))
				continue;
			const Vec3 a = corner(record.a);
			const Vec3 b = corner(record.b);
			const Vec3 c = corner(record.c);
			const Vec3 normal = corner(record.normalArea);
			const float height = Dot(a_point - a, normal);
			if (std::fabs(height) > a_tolerance || !IsOverFace(a_point - normal * height, { a, b, c }, normal))
				continue;
			++(Dot(normal, a_direction) < 0.0f ? count.front : count.back);
		}
		return count;
	}

	WorldPool BuildWorldPool(const std::vector<Vec3>& a_soup)
	{
		WorldPool pool;
		std::vector<Vec3> vertices;
		vertices.reserve(a_soup.size());
		const std::size_t triangleCount = a_soup.size() / 3;
		for (std::size_t index = 0; index < triangleCount; ++index) {
			const Triangle triangle = Corners(a_soup, index);
			if (!IsUsable(triangle))
				continue;
			vertices.push_back(triangle.a);
			vertices.push_back(triangle.b);
			vertices.push_back(triangle.c);
		}
		if (vertices.empty())
			return pool;

		std::size_t usableCount = vertices.size() / 3;
		pool.truncated = usableCount > kMaxWorldTriangles;
		if (pool.truncated) {
			usableCount = kMaxWorldTriangles;
			vertices.resize(usableCount * 3);
		}

		std::vector<std::uint32_t> indices(usableCount * 3);
		std::iota(indices.begin(), indices.end(), 0u);
		TriangleBvh bvh;
		if (!bvh.Build(vertices, indices))
			return pool;

		const auto corners = [&](std::uint32_t a_source, Vec3& a_a, Vec3& a_b, Vec3& a_c) {
			if (static_cast<std::size_t>(a_source) * 3 + 2 >= vertices.size())
				return false;
			a_a = vertices[static_cast<std::size_t>(a_source) * 3];
			a_b = vertices[static_cast<std::size_t>(a_source) * 3 + 1];
			a_c = vertices[static_cast<std::size_t>(a_source) * 3 + 2];
			return true;
		};
		GpuRig::PackSurfaceTriangleRecords(bvh.LeafOrder(), corners, pool.triangles);
		pool.nodes = bvh.Nodes();
		return pool;
	}

	WorldPool BuildNearPool(std::span<const WorldSoup> a_bodies, std::span<const Vec3> a_centres, float a_radius)
	{
		std::vector<Vec3> soup;
		std::size_t points = 0;
		for (const WorldSoup& body : a_bodies)
			points += body ? body->size() : 0;
		soup.reserve(points);
		for (const WorldSoup& body : a_bodies) {
			if (body)
				soup.insert(soup.end(), body->begin(), body->end() - static_cast<std::ptrdiff_t>(body->size() % 3));
		}
		bool truncated = false;
		WorldPool pool = BuildWorldPool(SelectWorldTriangles(soup, a_centres, a_radius, kMaxWorldTriangles, truncated));
		pool.truncated = truncated;
		return pool;
	}
}
