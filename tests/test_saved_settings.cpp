// Unit tests for carrying a Settings.json saved by an older version over to the combined settings.

#include "Features/SmpPhysics/SavedSettings.h"

#include <catch2/catch_test_macros.hpp>

using nlohmann::json;
using SmpPhysics::CarryOverSavedSettings;

TEST_CASE("The lower of the two old claim limits becomes the one limit", "[settings]")
{
	json simulatedLower = { { "MaxClaims", 128 }, { "MaxSimulatedClaims", 40 } };
	CarryOverSavedSettings(simulatedLower);
	CHECK(simulatedLower == json{ { "MaxClaims", 40 } });

	json claimsLower = { { "MaxClaims", 60 }, { "MaxSimulatedClaims", 128 } };
	CarryOverSavedSettings(claimsLower);
	CHECK(claimsLower == json{ { "MaxClaims", 60 } });

	json simulatedOnly = { { "MaxSimulatedClaims", 40 } };
	CarryOverSavedSettings(simulatedOnly);
	CHECK(simulatedOnly == json{ { "MaxClaims", 40 } });
}

TEST_CASE("A claim limit left at the old default gives way to the new default once", "[settings]")
{
	json oldDefault = { { "MaxClaims", 128 }, { "MaxSimulatedClaims", 128 } };
	CarryOverSavedSettings(oldDefault);
	CHECK(oldDefault == json::object());

	json chosenAfterwards = { { "MaxClaims", 128 } };
	CarryOverSavedSettings(chosenAfterwards);
	CHECK(chosenAfterwards == json{ { "MaxClaims", 128 } });
}

TEST_CASE("A claim limit raised above the old default is kept when the other one was left at it", "[settings]")
{
	json claimsRaised = { { "MaxClaims", 200 }, { "MaxSimulatedClaims", 128 } };
	CarryOverSavedSettings(claimsRaised);
	CHECK(claimsRaised == json{ { "MaxClaims", 200 } });

	json simulatedRaised = { { "MaxClaims", 128 }, { "MaxSimulatedClaims", 160 } };
	CarryOverSavedSettings(simulatedRaised);
	CHECK(simulatedRaised == json{ { "MaxClaims", 160 } });
}

TEST_CASE("The ground switch stays off only when both old ones were off", "[settings]")
{
	const auto carried = [](json a_document) {
		CarryOverSavedSettings(a_document);
		CHECK_FALSE(a_document.contains("ClothFloor"));
		return a_document["WorldFloor"].get<bool>();
	};
	CHECK(carried({ { "WorldFloor", true }, { "ClothFloor", false } }));
	CHECK(carried({ { "WorldFloor", false }, { "ClothFloor", true } }));
	CHECK_FALSE(carried({ { "WorldFloor", false }, { "ClothFloor", false } }));
	CHECK(carried({ { "ClothFloor", false } }));
}

TEST_CASE("Settings saved by this version are left as they are", "[settings]")
{
	const json saved = { { "MaxClaims", 128 }, { "WorldFloor", false }, { "WindStrength", 6.0 } };
	json document = saved;
	CarryOverSavedSettings(document);
	CHECK(document == saved);
}
