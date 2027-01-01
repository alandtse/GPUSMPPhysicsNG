// Unit tests for the entries of the box that chooses whom the item pickers dress (src/smp/HairTargetChoices.cpp).

#include "smp/HairTargetChoices.h"

#include <catch2/catch_test_macros.hpp>

using namespace SmpPhysics;

namespace
{
	constexpr std::uint32_t kLydia = 0xA2C94;
	constexpr std::uint32_t kJordis = 0xA2C8F;

	std::size_t IndexOf(const std::vector<TargetChoice>& a_choices, std::uint32_t a_formID)
	{
		for (std::size_t index = 0; index < a_choices.size(); ++index) {
			if (!a_choices[index].automatic && a_choices[index].formID == a_formID)
				return index;
		}
		return a_choices.size();
	}
}

TEST_CASE("With nothing picked the box shows the player", "[smpphysics][hairtargetchoices]")
{
	const HairTargetPick pick;
	const auto choices = TargetChoices(pick, {});

	REQUIRE(choices.size() == 1);
	CHECK(choices[0].automatic);
	CHECK(choices[0].label == "You");
	CHECK(CurrentTargetChoice(choices, pick) == 0);
}

TEST_CASE("Characters nearby are listed by name with their distance and can be picked", "[smpphysics][hairtargetchoices]")
{
	HairTargetPick pick;
	TargetCandidates candidates;
	candidates.nearby = { { kLydia, "Lydia", 700.0f }, { kJordis, "Jordis", 140.0f } };
	auto choices = TargetChoices(pick, candidates);

	REQUIRE(choices.size() == 3);
	CHECK(choices[1].label == "Jordis (2 m)");
	CHECK(choices[2].label == "Lydia (10 m)");

	PinActor(pick, choices[2].formID);
	CHECK(pick.formID == kLydia);
	choices = TargetChoices(pick, candidates);
	CHECK(CurrentTargetChoice(choices, pick) == IndexOf(choices, kLydia));
}

TEST_CASE("The player can be picked while the console has someone selected", "[smpphysics][hairtargetchoices]")
{
	HairTargetPick pick;
	UpdatePick(pick, kLydia);
	TargetCandidates candidates;
	candidates.console = { kLydia, "Lydia" };
	candidates.nearby = { { kLydia, "Lydia", 70.0f } };
	auto choices = TargetChoices(pick, candidates);

	CHECK(choices[0].label == "Automatic: Lydia (selected in the console)");
	CHECK(CurrentTargetChoice(choices, pick) == 0);
	REQUIRE(IndexOf(choices, 0) == 1);

	PinActor(pick, 0);
	CHECK(pick.formID == 0);
	CHECK(CurrentTargetChoice(TargetChoices(pick, candidates), pick) == 1);
}

TEST_CASE("The character selected in the console can be kept at any distance", "[smpphysics][hairtargetchoices]")
{
	HairTargetPick pick;
	UpdatePick(pick, kLydia);
	TargetCandidates candidates;
	candidates.console = { kLydia, "Lydia" };
	auto choices = TargetChoices(pick, candidates);

	REQUIRE(choices.size() == 3);
	CHECK(choices[2].label == "Lydia (keep this character)");
	PinActor(pick, choices[2].formID);
	CHECK(CurrentTargetChoice(TargetChoices(pick, candidates), pick) == 2);

	UpdatePick(pick, kJordis);
	candidates.console = { kJordis, "Jordis" };
	candidates.current = { kLydia, "Lydia" };
	choices = TargetChoices(pick, candidates);
	CHECK(pick.formID == kLydia);
	CHECK(choices[CurrentTargetChoice(choices, pick)].label == "Lydia (not nearby)");
}

TEST_CASE("The player stays picked in the box after the console selection is cleared", "[smpphysics][hairtargetchoices]")
{
	HairTargetPick pick;
	PinActor(pick, 0);
	const auto choices = TargetChoices(pick, {});

	REQUIRE(choices.size() == 1);
	CHECK(choices[CurrentTargetChoice(choices, pick)].label == "You");
}

TEST_CASE("The character last looked at is listed once", "[smpphysics][hairtargetchoices]")
{
	TargetCandidates candidates;
	candidates.crosshair = { kJordis, "Jordis" };
	candidates.nearby = { { kJordis, "Jordis", 70.0f }, { kLydia, "Lydia", 70.0f } };
	const auto choices = TargetChoices({}, candidates);

	REQUIRE(choices.size() == 3);
	CHECK(choices[1].label == "Jordis (last looked at)");
	CHECK(choices[2].formID == kLydia);
}

TEST_CASE("A picked character who walked away keeps an entry", "[smpphysics][hairtargetchoices]")
{
	HairTargetPick pick;
	PinActor(pick, kLydia);
	TargetCandidates candidates;
	candidates.current = { kLydia, "Lydia" };
	const auto choices = TargetChoices(pick, candidates);

	REQUIRE(choices.size() == 2);
	CHECK(choices[1].label == "Lydia (not nearby)");
	CHECK(CurrentTargetChoice(choices, pick) == 1);
}

TEST_CASE("Every entry of the Who box leads back to itself", "[smpphysics][hairtargetchoices]")
{
	TargetCandidates candidates;
	candidates.nearby = { { kLydia, "Lydia", 70.0f } };
	const auto choices = TargetChoices({}, candidates);
	const auto labels = WhoLabels(choices, 10);

	REQUIRE(labels == std::vector<std::string>{ "You", "Lydia (1 m)", "All test characters (10)", "Nobody (browse only)" });
	for (std::size_t index = 0; index < labels.size(); ++index) {
		const WhoPick who = WhoAt(static_cast<int>(index), choices.size());
		CHECK(WhoIndex(who.scope, who.choice.value_or(0), choices.size()) == index);
	}
	CHECK(WhoAt(1, choices.size()).choice == 1);
	CHECK(WhoAt(2, choices.size()).scope == ApplyTo::Crowd);
}

TEST_CASE("An entry the Who box does not have dresses nobody", "[smpphysics][hairtargetchoices]")
{
	CHECK(WhoAt(-1, 1).scope == ApplyTo::Nobody);
	CHECK(WhoAt(9, 1).scope == ApplyTo::Nobody);
}
