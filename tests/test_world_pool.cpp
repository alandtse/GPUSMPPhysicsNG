// Unit tests for selecting and packing the world's static triangles.

#include "smp/WorldPool.h"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <cstdint>
#include <limits>
#include <vector>

using namespace SmpPhysics;

namespace
{
	Vec3 Point(float a_x, float a_y, float a_z)
	{
		return { a_x, a_y, a_z };
	}

	void AddTriangle(std::vector<Vec3>& a_soup, const Vec3& a_a, const Vec3& a_b, const Vec3& a_c)
	{
		a_soup.push_back(a_a);
		a_soup.push_back(a_b);
		a_soup.push_back(a_c);
	}

	Vec3 Corner(const GpuRig::SurfaceTriangle& a_triangle, int a_corner)
	{
		const GpuRig::Float4& value = a_corner == 0 ? a_triangle.a : (a_corner == 1 ? a_triangle.b : a_triangle.c);
		return { value.x, value.y, value.z };
	}

	bool Same(const Vec3& a_left, const Vec3& a_right)
	{
		return a_left.x == a_right.x && a_left.y == a_right.y && a_left.z == a_right.z;
	}

	/** @brief One small triangle whose centroid is a_distance from the origin along x. */
	void AddTriangleAt(std::vector<Vec3>& a_soup, float a_distance)
	{
		AddTriangle(a_soup, Point(a_distance, -0.5f, 0.0f), Point(a_distance, 0.5f, 0.0f), Point(a_distance, 0.0f, 1.0f));
	}
}

TEST_CASE("A pool holds every usable triangle once, in leaf order", "[worldpool]")
{
	std::vector<Vec3> soup;
	constexpr int kTriangles = 8;
	for (int index = 0; index < kTriangles; ++index)
		AddTriangle(soup, Point(static_cast<float>(index), 0.0f, 0.0f), Point(static_cast<float>(index) + 0.5f, 1.0f, 0.0f),
			Point(static_cast<float>(index), 0.0f, 1.0f));

	const WorldPool pool = BuildWorldPool(soup);
	REQUIRE(pool.triangles.size() == kTriangles);
	CHECK_FALSE(pool.truncated);

	std::vector<bool> seen(static_cast<std::size_t>(kTriangles), false);
	for (const GpuRig::SurfaceTriangle& triangle : pool.triangles) {
		const auto source = static_cast<std::size_t>(std::bit_cast<std::uint32_t>(triangle.a.w));
		REQUIRE(source < static_cast<std::size_t>(kTriangles));
		CHECK_FALSE(seen[source]);
		seen[source] = true;
		for (int corner = 0; corner < 3; ++corner)
			CHECK(Same(Corner(triangle, corner), soup[source * 3 + static_cast<std::size_t>(corner)]));
	}
	CHECK(std::all_of(seen.begin(), seen.end(), [](bool a_value) { return a_value; }));

	for (const BvhNode& node : pool.nodes) {
		if (node.leaf == 0)
			continue;
		const std::uint32_t first = node.leaf >> kBvhLeafSlotShift;
		const std::uint32_t count = node.leaf & kBvhLeafCountMask;
		REQUIRE(count >= 1);
		REQUIRE(count <= kBvhLeafTriangles);
		for (std::uint32_t slot = first; slot < first + count; ++slot) {
			REQUIRE(slot < pool.triangles.size());
			const GpuRig::SurfaceTriangle& triangle = pool.triangles[slot];
			for (int corner = 0; corner < 3; ++corner) {
				const Vec3 value = Corner(triangle, corner);
				CHECK(value.x >= node.low[0]);
				CHECK(value.y >= node.low[1]);
				CHECK(value.z >= node.low[2]);
				CHECK(value.x <= node.high[0]);
				CHECK(value.y <= node.high[1]);
				CHECK(value.z <= node.high[2]);
			}
		}
	}
}

TEST_CASE("Degenerate, non-finite and empty soups add nothing", "[worldpool]")
{
	const WorldPool empty = BuildWorldPool({});
	CHECK(empty.triangles.empty());
	CHECK(empty.nodes.empty());
	CHECK_FALSE(empty.truncated);

	const float nan = std::numeric_limits<float>::quiet_NaN();
	std::vector<Vec3> soup;
	AddTriangle(soup, Point(0.0f, 0.0f, 0.0f), Point(1.0f, 0.0f, 0.0f), Point(0.0f, 1.0f, 0.0f));
	AddTriangle(soup, Point(2.0f, 0.0f, 0.0f), Point(2.0f, 1.0f, 0.0f), Point(2.0f, 2.0f, 0.0f));
	AddTriangle(soup, Point(nan, 0.0f, 0.0f), Point(3.0f, 0.0f, 0.0f), Point(3.0f, 1.0f, 0.0f));
	AddTriangle(soup, Point(4.0f, 0.0f, 0.0f), Point(4.0f, 0.0f, 0.0f), Point(4.0f, 0.0f, 0.0f));
	const WorldPool pool = BuildWorldPool(soup);
	REQUIRE(pool.triangles.size() == 1);
	CHECK(Same(Corner(pool.triangles.front(), 0), soup.front()));
}

TEST_CASE("Selection keeps the nearest triangles first and drops those out of reach", "[worldpool]")
{
	std::vector<Vec3> soup;
	AddTriangleAt(soup, 30.0f);
	AddTriangleAt(soup, 10.0f);
	AddTriangleAt(soup, 20.0f);
	AddTriangleAt(soup, 200.0f);
	const std::array<Vec3, 1> centres{ Point(0.0f, 0.0f, 0.0f) };

	bool truncated = false;
	const std::vector<Vec3> selected = SelectWorldTriangles(soup, centres, 100.0f, 3, truncated);
	REQUIRE(selected.size() == 9);
	CHECK_FALSE(truncated);
	CHECK(selected[0].x == 10.0f);
	CHECK(selected[3].x == 20.0f);
	CHECK(selected[6].x == 30.0f);
}

TEST_CASE("Selection orders equal distances by the order they were given in", "[worldpool]")
{
	std::vector<Vec3> soup;
	AddTriangleAt(soup, -10.0f);
	AddTriangleAt(soup, 10.0f);
	const std::array<Vec3, 1> centres{ Point(0.0f, 0.0f, 0.0f) };
	bool truncated = false;
	const std::vector<Vec3> selected = SelectWorldTriangles(soup, centres, 100.0f, 2, truncated);
	REQUIRE(selected.size() == 6);
	CHECK(selected[0].x == -10.0f);
	CHECK(selected[3].x == 10.0f);
}

TEST_CASE("Facing counts only the triangles passing through a hit, by which way they face", "[worldpool]")
{
	std::vector<Vec3> soup;
	AddTriangle(soup, Point(0.0f, 0.0f, 0.0f), Point(10.0f, 0.0f, 0.0f), Point(0.0f, 10.0f, 0.0f));
	const WorldPool pool = BuildWorldPool(soup);
	const Vec3 down = Point(0.0f, 0.0f, -1.0f);

	const FacingCount above = CountFacing(pool, Point(2.0f, 2.0f, 1.0f), down, 2.0f);
	CHECK(above.front == 1);
	CHECK(above.back == 0);

	const FacingCount below = CountFacing(pool, Point(2.0f, 2.0f, 0.0f), Point(0.0f, 0.0f, 1.0f), 2.0f);
	CHECK(below.front == 0);
	CHECK(below.back == 1);

	CHECK(CountFacing(pool, Point(9.0f, 9.0f, 0.0f), down, 2.0f).front == 0);
	CHECK(CountFacing(pool, Point(2.0f, 2.0f, 3.0f), down, 2.0f).front == 0);
}

TEST_CASE("Selection stops at its cap and says it did", "[worldpool]")
{
	std::vector<Vec3> soup;
	for (int index = 0; index < 5; ++index)
		AddTriangleAt(soup, static_cast<float>(index) * 10.0f);
	const std::array<Vec3, 1> centres{ Point(0.0f, 0.0f, 0.0f) };

	bool truncated = true;
	const std::vector<Vec3> capped = SelectWorldTriangles(soup, centres, 100.0f, 2, truncated);
	CHECK(capped.size() == 6);
	CHECK(truncated);

	const std::vector<Vec3> all = SelectWorldTriangles(soup, centres, 100.0f, 5, truncated);
	CHECK(all.size() == 15);
	CHECK_FALSE(truncated);

	const std::vector<Vec3> none = SelectWorldTriangles(soup, centres, 100.0f, 0, truncated);
	CHECK(none.empty());
	CHECK(truncated);
}
