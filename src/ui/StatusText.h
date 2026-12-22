// Header-only wording of the settings page's status block, with no game or ImGui dependency.

#pragma once

#include <cstddef>
#include <format>
#include <string>
#include <string_view>

namespace SettingsUi
{
	enum class StatusLevel
	{
		Good,
		Waiting,  ///< Nothing is wrong, but nothing is simulated either.
		Problem
	};

	struct StatusLine
	{
		StatusLevel level{ StatusLevel::Good };
		std::string text;
	};

	/** @brief What the status block is worded from. */
	struct StatusFacts
	{
		bool linked{};
		std::string_view linkStatus;  ///< The plugin's own reason for its link to hdtSMP64, empty when hdtSMP64 was never seen.
		bool enabled{ true };
		std::size_t itemCount{};
		bool shadersRunning{};
		std::size_t shadersDone{};
		std::size_t shadersTotal{};
	};

	/** @brief Whether the plugin works right now and, when it does not, why and what to do. A failed link comes first, since nothing else matters until it is fixed. */
	[[nodiscard]] inline StatusLine DescribeStatus(const StatusFacts& a_facts)
	{
		if (a_facts.linkStatus.empty())
			return { StatusLevel::Problem, "Not working: hdtSMP64 was not found. Install it, then restart the game." };
		if (!a_facts.linked)
			return { StatusLevel::Problem, std::format("Not working: {}.\nInstall the hdtSMP64 version named on the mod page, then restart the game.", a_facts.linkStatus) };
		if (!a_facts.enabled)
			return { StatusLevel::Waiting, "Off: hdtSMP64 simulates everything on the CPU. Turn on Use GPU physics to change that." };
		if (a_facts.shadersRunning)
			return { StatusLevel::Waiting, std::format("Getting ready: {} of {} shaders prepared. Hair and clothing do not swing until this is done.", a_facts.shadersDone, a_facts.shadersTotal) };
		if (!a_facts.itemCount)
			return { StatusLevel::Waiting, "Ready: nobody nearby wears hair or clothing with physics that this plugin simulates." };
		return { StatusLevel::Good, std::format("Working: {} {} simulated on the GPU.", a_facts.itemCount, a_facts.itemCount == 1 ? "item is" : "items are") };
	}
}
