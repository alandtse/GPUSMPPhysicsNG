// Unit tests for the wording of the settings menu's status lines (src/ui/StatusText.h, src/ui/HealthTally.h) and its confirm button.

#include "Utils/ShaderFailure.h"
#include "ui/HealthTally.h"
#include "ui/PressTwice.h"
#include "ui/StatusText.h"

#include <catch2/catch_test_macros.hpp>

using SettingsUi::StatusLevel;

namespace
{
	SettingsUi::StatusFacts Linked()
	{
		return { .linked = true, .linkStatus = "linked to hdtSMP64 plugin interface 2.2.0" };
	}
}

TEST_CASE("Working says how many items are simulated", "[status_text]")
{
	auto facts = Linked();
	facts.itemCount = 12;
	CHECK(DescribeStatus(facts).level == StatusLevel::Good);
	CHECK(DescribeStatus(facts).text == "Working: 12 items are simulated on the GPU.");
	facts.itemCount = 1;
	CHECK(DescribeStatus(facts).text == "Working: 1 item is simulated on the GPU.");
}

TEST_CASE("A refused link keeps the plugin's reason and says what to do", "[status_text]")
{
	const auto status = SettingsUi::DescribeStatus({ .linkStatus = "hdtSMP64 plugin interface 2.1.0 is older than the required 2.2.0" });
	CHECK(status.level == StatusLevel::Problem);
	CHECK(status.text.starts_with("Not working: hdtSMP64 plugin interface 2.1.0 is older than the required 2.2.0.\n"));
	CHECK(status.text.find("restart the game") != std::string::npos);
}

TEST_CASE("No link message at all means hdtSMP64 was never seen", "[status_text]")
{
	const auto status = SettingsUi::DescribeStatus({});
	CHECK(status.level == StatusLevel::Problem);
	CHECK(status.text.find("hdtSMP64 was not found") != std::string::npos);
}

TEST_CASE("Off, getting ready and idle are told apart", "[status_text]")
{
	auto facts = Linked();
	CHECK(DescribeStatus(facts).level == StatusLevel::Waiting);
	CHECK(DescribeStatus(facts).text.starts_with("Ready:"));

	facts.shadersRunning = true;
	facts.shadersDone = 3;
	facts.shadersTotal = 17;
	CHECK(DescribeStatus(facts).text.starts_with("Getting ready: 3 of 17"));

	facts.enabled = false;
	CHECK(DescribeStatus(facts).text.starts_with("Off:"));
}

TEST_CASE("A failed link is reported even while the plugin is switched off", "[status_text]")
{
	CHECK(SettingsUi::DescribeStatus({ .linkStatus = "too old", .enabled = false }).level == StatusLevel::Problem);
}

TEST_CASE("The file check is summed up by state", "[status_text]")
{
	CHECK(SettingsUi::HealthTally({ 0, 1, 1, 2, 3, 1, 0, 9, -1 }) == "3 working, 1 repaired and used, 1 broken, 2 without physics.");
}

TEST_CASE("A confirm button acts on a second press in time only", "[status_text]")
{
	SettingsUi::PressTwice button;
	CHECK_FALSE(button.Press(10.0));
	CHECK(button.Armed(11.0));
	CHECK(button.Press(11.0));
	CHECK_FALSE(button.Armed(11.0));

	CHECK_FALSE(button.Press(20.0));
	CHECK_FALSE(button.Press(20.0 + SettingsUi::PressTwice::kSecondsToConfirm));
}

TEST_CASE("Failed shaders become a heading with one line each, and none means no alert", "[status_text]")
{
	CHECK(Util::ShaderAlertLines({}).empty());
	const auto lines = Util::ShaderAlertLines({ "A.hlsl (Main): error X1", "B.hlsl (Main): error X2" });
	REQUIRE(lines.size() == 3);
	CHECK(lines[0].starts_with("Shader compilation failed."));
	CHECK(lines[0].find("Shaders folder") != std::string::npos);
	CHECK(lines[1] == "  - A.hlsl (Main): error X1");
	CHECK(lines[2] == "  - B.hlsl (Main): error X2");
}
