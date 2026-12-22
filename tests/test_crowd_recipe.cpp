#include "Utils/TestBench/CrowdRecipe.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <numbers>

using namespace TestBench;

namespace
{
	CrowdRecipe Sample()
	{
		CrowdRecipe recipe;
		recipe.name = "two hairs";
		recipe.seed = 42;
		recipe.space = "Skyrim.esm|0x00003C";
		recipe.position = { 100.5f, -2000.25f, 12.0f };
		recipe.heading = 1.5f;
		recipe.idle = "IdleCiceroDance1";
		recipe.loop = true;
		RecipeCharacter lydia;
		lydia.base = "Skyrim.esm|0x0A2C8E";
		lydia.race = "Skyrim.esm|0x013746";
		lydia.female = true;
		lydia.right = -80.0f;
		lydia.forward = 220.0f;
		lydia.up = 3.25f;
		lydia.turn = 3.1416f;
		lydia.hair = "Some Hair.esp|0x000801";
		lydia.hairColor = "Skyrim.esm|0x0A042F";
		lydia.gear = { { "A|B.esp|0x000D62", false }, { "Skyrim.esm|0x0139A1", true } };
		RecipeCharacter man;
		man.base = "Skyrim.esm|0x013BB0";
		recipe.characters = { lydia, man };
		return recipe;
	}
}

TEST_CASE("A recipe reads back as it was written", "[testbench][crowd]")
{
	std::string error;
	const auto read = DecodeRecipe(EncodeRecipe(Sample()), error);
	REQUIRE(read);
	CHECK(*read == Sample());
	CHECK(EncodeRecipe(*read) == EncodeRecipe(Sample()));
}

TEST_CASE("Positions closer than a hundredth write the same recipe", "[testbench][crowd]")
{
	CrowdRecipe moved = Sample();
	moved.characters[0].right += 0.001f;
	moved.characters[1].right = -0.001f;
	CHECK(EncodeRecipe(moved) == EncodeRecipe(Sample()));
}

TEST_CASE("Form keys name the plugin, never the load order", "[testbench][crowd]")
{
	CHECK(FormatFormKey({ "Skyrim.esm", 0xA2C8E }) == "Skyrim.esm|0x0A2C8E");
	CHECK(ParseFormKey("A|B.esp|0x000D62") == FormKey{ "A|B.esp", 0xD62 });
	for (const char* bad : { "", "Skyrim.esm", "|0x12", "Skyrim.esm|12", "Skyrim.esm|0x", "Skyrim.esm|0x12G", "Skyrim.esm|0x0", "Skyrim.esm|0x01000012" })
		CHECK_FALSE(ParseFormKey(bad));
}

TEST_CASE("A damaged recipe says what is wrong", "[testbench][crowd]")
{
	std::string error;
	CHECK_FALSE(DecodeRecipe("{", error));
	CHECK_FALSE(error.empty());
	CHECK_FALSE(DecodeRecipe(R"({"version":2})", error));
	CHECK(error == "version 2 is not supported");
	std::string text = EncodeRecipe(Sample());
	text.replace(text.find("Skyrim.esm|0x013BB0"), 19, "0100ABCD");
	CHECK_FALSE(DecodeRecipe(text, error));
	CHECK(error == "'0100ABCD' is not plugin|0xID");
	CrowdRecipe crowded = Sample();
	crowded.characters.resize(61, crowded.characters[1]);
	CHECK_FALSE(DecodeRecipe(EncodeRecipe(crowded), error));
}

TEST_CASE("Recipe names cannot leave their folder", "[testbench][crowd]")
{
	CHECK(RecipeFileName("..\\..\\Windows/evil.json") == "Windowseviljson");
	CHECK(RecipeFileName("  my crowd 1 ") == "my crowd 1");
	CHECK(RecipeFileName("../").empty());
	CHECK(RecipeFileName(std::string(200, 'a')).size() == 64);
}

TEST_CASE("Offsets follow the heading and come back", "[testbench][crowd]")
{
	const auto east = FromHeading({ 10.0f, 20.0f }, std::numbers::pi_v<float> / 2.0f, 0.0f, 5.0f);
	CHECK(east[0] == Catch::Approx(15.0f));
	CHECK(east[1] == Catch::Approx(20.0f));
	const auto back = ToHeading({ 10.0f, 20.0f }, 0.7f, FromHeading({ 10.0f, 20.0f }, 0.7f, -80.0f, 220.0f));
	CHECK(back[0] == Catch::Approx(-80.0f).margin(0.001));
	CHECK(back[1] == Catch::Approx(220.0f).margin(0.001));
	CHECK(WrapAngle(3.0f * std::numbers::pi_v<float>) == Catch::Approx(std::numbers::pi_v<float>).margin(0.0001));
	CHECK(WrapAngle(-7.0f) == Catch::Approx(-7.0f + 2.0f * std::numbers::pi_v<float>));
}
