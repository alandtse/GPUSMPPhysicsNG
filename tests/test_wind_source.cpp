// Unit tests for choosing where published wind comes from.

#include "Features/Wind/WindSource.h"

#include <catch2/catch_test_macros.hpp>

using WindSource::Kind;
using WindSource::Select;

TEST_CASE("The os.wind service is preferred whenever it is offered", "[wind]")
{
	REQUIRE(Select(true, false) == Kind::kOsWind);
	REQUIRE(Select(true, true) == Kind::kOsWind);
}

TEST_CASE("A pre-os.wind CSAP object still supplies wind while the service is missing", "[wind]")
{
	REQUIRE(Select(false, true) == Kind::kLegacy);
}

TEST_CASE("No published wind falls back to the weather", "[wind]")
{
	REQUIRE(Select(false, false) == Kind::kWeather);
}
