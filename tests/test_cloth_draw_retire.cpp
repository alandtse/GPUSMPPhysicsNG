// Unit test for the retirement delay that keeps a cloth draw substitute alive after it is unbound.

#include "smp/ClothDrawRetire.h"

#include <catch2/catch_test_macros.hpp>

#include <memory>

using namespace SmpPhysics;

TEST_CASE("Retired cloth substitutes are freed four frames after they were unbound", "[smpphysics][clothdraw]")
{
	RetiredItems<std::unique_ptr<int>> retired;
	retired.Retire(std::make_unique<int>(1), 0);
	retired.Retire(std::make_unique<int>(2), 1);
	CHECK(retired.Purge(0) == 0);
	CHECK(retired.Size() == 2);
	CHECK(retired.Purge(3) == 0);
	CHECK(retired.Size() == 2);
	CHECK(retired.Purge(4) == 1);
	CHECK(retired.Size() == 1);
	CHECK(retired.Purge(5) == 1);
	CHECK(retired.Size() == 0);
	CHECK(retired.Purge(10) == 0);
}

TEST_CASE("Clearing retired cloth substitutes drops them at once", "[smpphysics][clothdraw]")
{
	RetiredItems<std::unique_ptr<int>> retired;
	retired.Retire(std::make_unique<int>(1), 7);
	CHECK(retired.Size() == 1);
	retired.Clear();
	CHECK(retired.Size() == 0);
}
