#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace TestBench
{
	/** @brief A form as the plugin that adds it and its ID there, which is the same in every load order. */
	struct FormKey
	{
		std::string plugin;
		std::uint32_t localId = 0;

		bool operator==(const FormKey&) const = default;
	};

	/** @return "plugin|0xLOCALID". */
	[[nodiscard]] std::string FormatFormKey(const FormKey& a_key);
	[[nodiscard]] std::optional<FormKey> ParseFormKey(std::string_view a_text);

	struct RecipeGear
	{
		std::string form;
		bool leftHand = false;

		bool operator==(const RecipeGear&) const = default;
	};

	/** @brief One character of a recipe; forms are FormatFormKey text, empty for none. */
	struct RecipeCharacter
	{
		std::string base;
		std::string race;
		bool female = false;
		float right = 0.0f;       ///< From the recipe's place, across its heading.
		float forward = 0.0f;     ///< Along the heading.
		std::optional<float> up;  ///< Above the recipe's place; none stands the character on the ground.
		float turn = 0.0f;        ///< Radians from the heading.
		std::string hair;         ///< The hair head part given to the base, when it is not its own.
		std::string hairColor;    ///< The hair colour given to the base, when it is not its own.
		std::vector<RecipeGear> gear;

		bool operator==(const RecipeCharacter&) const = default;
	};

	/** @brief A test crowd written down so another launch, or another player with the same mods, gets the same one. */
	struct CrowdRecipe
	{
		std::string name;
		std::uint32_t seed = 0;  ///< What it was sampled with, 0 when it was not.
		std::string space;       ///< The worldspace, or the interior cell, it stood in.
		std::array<float, 3> position{};
		float heading = 0.0f;
		std::string idle;  ///< The editor ID of the idle everyone plays, empty when they stand frozen.
		bool loop = false;
		std::vector<RecipeCharacter> characters;

		bool operator==(const CrowdRecipe&) const = default;
	};

	/** @brief The recipe as JSON, with positions to a hundredth of a unit, so equal crowds give equal text. */
	[[nodiscard]] std::string EncodeRecipe(const CrowdRecipe& a_recipe);
	/** @return The recipe, or none with a_error saying what is wrong. */
	[[nodiscard]] std::optional<CrowdRecipe> DecodeRecipe(std::string_view a_text, std::string& a_error);

	/** @brief a_name as a file name without an extension: letters, digits, '-', '_' and spaces, at most 64; empty when nothing is left. */
	[[nodiscard]] std::string RecipeFileName(std::string_view a_name);

	/** @brief A place at a_right and a_forward from a_origin when facing a_heading, as the game measures headings (clockwise from +Y). */
	[[nodiscard]] std::array<float, 2> FromHeading(std::array<float, 2> a_origin, float a_heading, float a_right, float a_forward);
	/** @brief The inverse of FromHeading: right and forward of a_point. */
	[[nodiscard]] std::array<float, 2> ToHeading(std::array<float, 2> a_origin, float a_heading, std::array<float, 2> a_point);
	/** @brief An angle brought into (-pi, pi]. */
	[[nodiscard]] float WrapAngle(float a_radians);
}
