#include "CrowdRecipe.h"

#include "TestCrowdLayout.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cmath>
#include <format>
#include <numbers>
#include <stdexcept>

namespace TestBench
{
	namespace
	{
		using json = nlohmann::json;

		constexpr int kRecipeVersion = 1;
		constexpr std::size_t kMaxFileName = 64;
		constexpr std::size_t kMaxGear = 64;
		constexpr std::uint32_t kLocalIdMask = 0x00FFFFFF;
		constexpr float kMaxCoordinate = 1.0e7f;

		double Rounded(float a_value, double a_steps)
		{
			const double rounded = std::round(static_cast<double>(a_value) * a_steps) / a_steps;
			return rounded == 0.0 ? 0.0 : rounded;
		}
		double Position(float a_value) { return Rounded(a_value, 100.0); }
		double Angle(float a_value) { return Rounded(a_value, 10000.0); }

		float Number(const json& a_value)
		{
			const float value = a_value.get<float>();
			if (!std::isfinite(value) || std::abs(value) > kMaxCoordinate)
				throw std::invalid_argument("a number is out of range");
			return value;
		}

		std::string Form(const json& a_object, const char* a_field, bool a_required)
		{
			const std::string text = a_required ? a_object.at(a_field).get<std::string>() : a_object.value(a_field, std::string{});
			if ((a_required || !text.empty()) && !ParseFormKey(text))
				throw std::invalid_argument(std::format("'{}' is not plugin|0xID", text));
			return text;
		}

		RecipeCharacter DecodeCharacter(const json& a_row)
		{
			RecipeCharacter character;
			character.base = Form(a_row, "base", true);
			character.race = Form(a_row, "race", false);
			character.female = a_row.value("sex", std::string("male")) == "female";
			const json& offset = a_row.at("offset");
			character.right = Number(offset.at(0));
			character.forward = Number(offset.at(1));
			if (offset.size() > 2)
				character.up = Number(offset.at(2));
			character.turn = Number(a_row.at("turn"));
			character.hair = Form(a_row, "hair", false);
			character.hairColor = Form(a_row, "hairColor", false);
			for (const json& entry : a_row.value("gear", json::array())) {
				if (character.gear.size() >= kMaxGear)
					throw std::invalid_argument("a character has too much gear");
				const json item = entry.is_string() ? json{ { "form", entry } } : entry;
				character.gear.push_back({ Form(item, "form", true), item.value("hand", std::string{}) == "left" });
			}
			return character;
		}
	}

	std::string FormatFormKey(const FormKey& a_key)
	{
		return std::format("{}|0x{:06X}", a_key.plugin, a_key.localId);
	}

	std::optional<FormKey> ParseFormKey(std::string_view a_text)
	{
		const std::size_t bar = a_text.rfind('|');
		if (bar == std::string_view::npos || bar == 0)
			return std::nullopt;
		std::string_view digits = a_text.substr(bar + 1);
		if (!digits.starts_with("0x") && !digits.starts_with("0X"))
			return std::nullopt;
		digits.remove_prefix(2);
		FormKey key{ std::string(a_text.substr(0, bar)), 0 };
		const auto [end, error] = std::from_chars(digits.data(), digits.data() + digits.size(), key.localId, 16);
		if (error != std::errc{} || end != digits.data() + digits.size() || key.localId == 0 || key.localId > kLocalIdMask)
			return std::nullopt;
		return key;
	}

	std::string EncodeRecipe(const CrowdRecipe& a_recipe)
	{
		json characters = json::array();
		for (const RecipeCharacter& character : a_recipe.characters) {
			json offset = { Position(character.right), Position(character.forward) };
			if (character.up)
				offset.push_back(Position(*character.up));
			json gear = json::array();
			for (const RecipeGear& item : character.gear)
				gear.push_back(item.leftHand ? json{ { "form", item.form }, { "hand", "left" } } : json(item.form));
			json row = { { "base", character.base }, { "race", character.race }, { "sex", character.female ? "female" : "male" }, { "offset", std::move(offset) }, { "turn", Angle(character.turn) }, { "gear", std::move(gear) } };
			if (!character.hair.empty())
				row["hair"] = character.hair;
			if (!character.hairColor.empty())
				row["hairColor"] = character.hairColor;
			characters.push_back(std::move(row));
		}
		const json recipe = { { "version", kRecipeVersion }, { "name", a_recipe.name }, { "seed", a_recipe.seed },
			{ "place", { { "space", a_recipe.space }, { "position", { Position(a_recipe.position[0]), Position(a_recipe.position[1]), Position(a_recipe.position[2]) } }, { "heading", Angle(a_recipe.heading) } } },
			{ "idle", a_recipe.idle }, { "loop", a_recipe.loop }, { "characters", std::move(characters) } };
		return recipe.dump(2, ' ', false, json::error_handler_t::replace);
	}

	std::optional<CrowdRecipe> DecodeRecipe(std::string_view a_text, std::string& a_error)
	{
		try {
			const json source = json::parse(a_text);
			if (const int version = source.at("version").get<int>(); version != kRecipeVersion)
				throw std::invalid_argument(std::format("version {} is not supported", version));
			CrowdRecipe recipe;
			recipe.name = source.value("name", std::string{});
			recipe.seed = source.value("seed", 0u);
			const json& place = source.at("place");
			recipe.space = Form(place, "space", false);
			for (std::size_t axis = 0; axis < recipe.position.size(); ++axis)
				recipe.position[axis] = Number(place.at("position").at(axis));
			recipe.heading = Number(place.at("heading"));
			recipe.idle = source.value("idle", std::string{});
			recipe.loop = source.value("loop", false);
			for (const json& row : source.at("characters")) {
				if (recipe.characters.size() >= kMaxTestCrowd)
					throw std::invalid_argument(std::format("more than {} characters", kMaxTestCrowd));
				recipe.characters.push_back(DecodeCharacter(row));
			}
			return recipe;
		} catch (const std::exception& error) {
			a_error = error.what();
			return std::nullopt;
		}
	}

	std::string RecipeFileName(std::string_view a_name)
	{
		std::string name;
		for (const char c : a_name) {
			if (name.size() < kMaxFileName && (std::isalnum(static_cast<unsigned char>(c)) || c == '-' || c == '_' || (c == ' ' && !name.empty())))
				name.push_back(c);
		}
		while (name.ends_with(' '))
			name.pop_back();
		return name;
	}

	std::array<float, 2> FromHeading(std::array<float, 2> a_origin, float a_heading, float a_right, float a_forward)
	{
		const float sine = std::sin(a_heading);
		const float cosine = std::cos(a_heading);
		return { a_origin[0] + sine * a_forward + cosine * a_right, a_origin[1] + cosine * a_forward - sine * a_right };
	}

	std::array<float, 2> ToHeading(std::array<float, 2> a_origin, float a_heading, std::array<float, 2> a_point)
	{
		const float sine = std::sin(a_heading);
		const float cosine = std::cos(a_heading);
		const float x = a_point[0] - a_origin[0];
		const float y = a_point[1] - a_origin[1];
		return { cosine * x - sine * y, sine * x + cosine * y };
	}

	float WrapAngle(float a_radians)
	{
		constexpr float kTurn = 2.0f * std::numbers::pi_v<float>;
		const float wrapped = std::remainder(a_radians, kTurn);
		return wrapped <= -std::numbers::pi_v<float> ? wrapped + kTurn : wrapped;
	}
}
