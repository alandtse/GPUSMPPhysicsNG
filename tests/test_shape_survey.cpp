// Unit tests for the box and scale arithmetic the world gather uses.

#include "Utils/ShapeSurvey.h"

#include <catch2/catch_test_macros.hpp>

using Util::ShapeSurvey::BoxTouchesSphere;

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
