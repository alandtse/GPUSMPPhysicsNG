// Unit tests for the arithmetic behind the havok shape survey.

#include "Utils/ShapeSurvey.h"

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cstdint>

using Util::ShapeSurvey::BoxTouchesSphere;
using Util::ShapeSurvey::ChunkTriangles;

TEST_CASE("A box touches a sphere whose centre is inside it", "[shapesurvey]")
{
	CHECK(BoxTouchesSphere({ 0.0f, 0.0f, 0.0f }, { 10.0f, 10.0f, 10.0f }, { 5.0f, 5.0f, 5.0f }, 0.0f));
}

TEST_CASE("A box touches a sphere that reaches its face and not one that falls short", "[shapesurvey]")
{
	CHECK(BoxTouchesSphere({ 0.0f, 0.0f, 0.0f }, { 10.0f, 10.0f, 10.0f }, { 15.0f, 5.0f, 5.0f }, 5.0f));
	CHECK_FALSE(BoxTouchesSphere({ 0.0f, 0.0f, 0.0f }, { 10.0f, 10.0f, 10.0f }, { 15.0f, 5.0f, 5.0f }, 4.9f));
}

TEST_CASE("The distance to a box corner is measured along the diagonal", "[shapesurvey]")
{
	CHECK_FALSE(BoxTouchesSphere({ 0.0f, 0.0f, 0.0f }, { 10.0f, 10.0f, 10.0f }, { 13.0f, 14.0f, 10.0f }, 4.9f));
	CHECK(BoxTouchesSphere({ 0.0f, 0.0f, 0.0f }, { 10.0f, 10.0f, 10.0f }, { 13.0f, 14.0f, 10.0f }, 5.0f));
}

TEST_CASE("A scaled mesh's scale is the unscaled code's w over the scaled one's", "[shapesurvey]")
{
	using Util::ShapeSurvey::MoppScale;
	CHECK(MoppScale(900.0f, 1000.0f) == 0.9f);
	CHECK(MoppScale(1000.0f, 500.0f) == 2.0f);
	CHECK(MoppScale(0.0f, 500.0f) == 1.0f);
	CHECK(MoppScale(500.0f, 0.0f) == 1.0f);
	CHECK(MoppScale(1.0e6f, 1.0f) == 1.0f);
	CHECK(MoppScale(100.0f, 1.0f) == 100.0f);
}

TEST_CASE("A chunk without strips is a plain triangle list", "[shapesurvey]")
{
	CHECK(ChunkTriangles(12, {}) == 4);
	CHECK(ChunkTriangles(0, {}) == 0);
}

TEST_CASE("A strip of n indices is n minus two triangles, and the rest is a list", "[shapesurvey]")
{
	const std::array<std::uint16_t, 2> strips{ 5, 4 };
	CHECK(ChunkTriangles(9, strips) == 5);
	CHECK(ChunkTriangles(15, strips) == 7);
}

TEST_CASE("Strips longer than the index count leave no list triangles", "[shapesurvey]")
{
	const std::array<std::uint16_t, 1> strips{ 6 };
	CHECK(ChunkTriangles(4, strips) == 4);
}
