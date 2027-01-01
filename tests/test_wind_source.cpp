// Unit tests for choosing where published wind comes from.

#include "Features/Wind/WindSource.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <numbers>

using WindSource::Kind;
using WindSource::Select;
using WindSource::WeatherWind;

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

TEST_CASE("The weather wind points along the sky's wind angle, scaled by its speed", "[wind]")
{
	constexpr float pi = std::numbers::pi_v<float>;
	using Catch::Approx;

	const auto east = WeatherWind(0.0f, 0.5f);
	REQUIRE(east[0] == Approx(0.5f));
	REQUIRE(east[1] == Approx(0.0f).margin(1e-6));

	const auto north = WeatherWind(pi / 2.0f, 1.0f);
	REQUIRE(north[0] == Approx(0.0f).margin(1e-6));
	REQUIRE(north[1] == Approx(1.0f));

	const auto west = WeatherWind(pi, 1.0f);
	REQUIRE(west[0] == Approx(-1.0f));
	REQUIRE(west[1] == Approx(0.0f).margin(1e-6));
	REQUIRE(west[2] == 0.0f);
}

TEST_CASE("A weather wind angle is a full turn: three quarters of the way round points south", "[wind]")
{
	const auto south = WeatherWind(1.5f * std::numbers::pi_v<float>, 1.0f);
	REQUIRE(south[0] == Catch::Approx(0.0f).margin(1e-6));
	REQUIRE(south[1] == Catch::Approx(-1.0f));
}
