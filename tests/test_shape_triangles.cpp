// Unit tests for the triangles of the simple havok shapes.

#include "Utils/ShapeTriangles.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

using Util::ShapeTriangles::AppendBox;
using Util::ShapeTriangles::AppendHull;
using Util::ShapeTriangles::Point;

namespace
{
	SmpPhysics::Vec3 ToVec(const Point& a_point)
	{
		return { a_point[0], a_point[1], a_point[2] };
	}

	SmpPhysics::Vec3 Centre(const Point& a_a, const Point& a_b, const Point& a_c)
	{
		return (ToVec(a_a) + ToVec(a_b) + ToVec(a_c)) / 3.0f;
	}

	SmpPhysics::Vec3 Normal(const Point& a_a, const Point& a_b, const Point& a_c)
	{
		return SmpPhysics::Cross(ToVec(a_b) - ToVec(a_a), ToVec(a_c) - ToVec(a_a));
	}

	std::vector<std::array<float, 4>> CubePlanes()
	{
		return { { 1.0f, 0.0f, 0.0f, -1.0f }, { -1.0f, 0.0f, 0.0f, -1.0f }, { 0.0f, 1.0f, 0.0f, -1.0f },
			{ 0.0f, -1.0f, 0.0f, -1.0f }, { 0.0f, 0.0f, 1.0f, -1.0f }, { 0.0f, 0.0f, -1.0f, -1.0f } };
	}

	std::vector<Point> CubeVertices()
	{
		std::vector<Point> vertices;
		for (int index = 0; index < 8; ++index)
			vertices.push_back({ (index & 1) ? 1.0f : -1.0f, (index & 2) ? 1.0f : -1.0f, (index & 4) ? 1.0f : -1.0f });
		return vertices;
	}
}

TEST_CASE("A box's triangles face outward and reach its half extents", "[shapetriangles]")
{
	const Point half{ 2.0f, 3.0f, 5.0f };
	std::vector<Point> triangles;
	AppendBox(half, triangles);
	REQUIRE(triangles.size() == 36);

	Point low = triangles.front();
	Point high = triangles.front();
	for (std::size_t at = 0; at + 2 < triangles.size(); at += 3) {
		const Point& a = triangles[at];
		const Point& b = triangles[at + 1];
		const Point& c = triangles[at + 2];
		const SmpPhysics::Vec3 normal = Normal(a, b, c);
		CHECK(SmpPhysics::Length(normal) > 0.0f);
		CHECK(SmpPhysics::Dot(normal, Centre(a, b, c)) > 0.0f);
		for (int axis = 0; axis < 3; ++axis) {
			low[axis] = std::min(low[axis], std::min(a[axis], std::min(b[axis], c[axis])));
			high[axis] = std::max(high[axis], std::max(a[axis], std::max(b[axis], c[axis])));
		}
	}
	for (int axis = 0; axis < 3; ++axis) {
		CHECK(low[axis] == -half[axis]);
		CHECK(high[axis] == half[axis]);
	}
}

TEST_CASE("A cube's six planes give twelve outward triangles", "[shapetriangles]")
{
	const std::vector<Point> vertices = CubeVertices();
	const std::vector<std::array<float, 4>> planes = CubePlanes();
	std::vector<Point> triangles;
	REQUIRE(AppendHull(vertices, planes, 0.0f, 1e-4f, triangles));
	REQUIRE(triangles.size() == 36);
	for (std::size_t at = 0; at + 2 < triangles.size(); at += 3)
		CHECK(SmpPhysics::Dot(Normal(triangles[at], triangles[at + 1], triangles[at + 2]), Centre(triangles[at], triangles[at + 1], triangles[at + 2])) > 0.0f);
}

TEST_CASE("Duplicate planes are fanned once", "[shapetriangles]")
{
	const std::vector<Point> vertices = CubeVertices();
	std::vector<std::array<float, 4>> planes = CubePlanes();
	const std::vector<std::array<float, 4>> unique = CubePlanes();
	planes.insert(planes.end(), unique.begin(), unique.end());
	std::vector<Point> triangles;
	REQUIRE(AppendHull(vertices, planes, 0.0f, 1e-4f, triangles));
	CHECK(triangles.size() == 36);
}

TEST_CASE("The hull's faces move out by its radius", "[shapetriangles]")
{
	const std::vector<Point> vertices = CubeVertices();
	const std::vector<std::array<float, 4>> planes = CubePlanes();
	std::vector<Point> triangles;
	REQUIRE(AppendHull(vertices, planes, 0.5f, 1e-4f, triangles));
	float farthest = 0.0f;
	for (const Point& point : triangles)
		farthest = std::max(farthest, std::max(std::fabs(point[0]), std::max(std::fabs(point[1]), std::fabs(point[2]))));
	CHECK(farthest == Catch::Approx(1.5f).margin(1e-5f));
}

TEST_CASE("A hull without planes or with too few faces adds nothing", "[shapetriangles]")
{
	const std::vector<Point> vertices = CubeVertices();
	std::vector<Point> triangles;
	const std::vector<std::array<float, 4>> none;
	CHECK_FALSE(AppendHull(vertices, none, 0.0f, 1e-4f, triangles));
	CHECK(triangles.empty());

	const std::vector<std::array<float, 4>> three{ { 1.0f, 0.0f, 0.0f, -1.0f }, { -1.0f, 0.0f, 0.0f, -1.0f }, { 0.0f, 1.0f, 0.0f, -1.0f } };
	CHECK_FALSE(AppendHull(vertices, three, 0.0f, 1e-4f, triangles));
	CHECK(triangles.empty());
}

TEST_CASE("A list shape's child is enabled unless its bit is clear while some child is disabled", "[shapetriangles]")
{
	const std::array<std::uint32_t, 8> words{ 0b101u, 0, 0, 0, 0, 0, 0, 0 };
	CHECK(Util::ShapeTriangles::IsListChildEnabled(words, 0, 1));
	CHECK(Util::ShapeTriangles::IsListChildEnabled(words, 1, 0));
	CHECK_FALSE(Util::ShapeTriangles::IsListChildEnabled(words, 1, 1));
	CHECK(Util::ShapeTriangles::IsListChildEnabled(words, 1, 2));
	CHECK_FALSE(Util::ShapeTriangles::IsListChildEnabled(words, 1, 33));
	CHECK(Util::ShapeTriangles::IsListChildEnabled(words, 1, 256));
}
