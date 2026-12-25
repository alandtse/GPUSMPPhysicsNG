// Header-only summary of a physics file check, with no game or ImGui dependency.

#pragma once

#include <array>
#include <cstddef>
#include <format>
#include <string>
#include <vector>

namespace SettingsUi
{
	/** @brief One line counting items by state, where a state is 0 for no physics, 1 working, 2 repaired and 3 broken, as Row::itemStatusFn gives them. */
	[[nodiscard]] inline std::string HealthTally(const std::vector<int>& a_states)
	{
		std::array<std::size_t, 4> counts{};
		for (const int state : a_states) {
			if (state >= 0 && state < static_cast<int>(counts.size()))
				++counts[static_cast<std::size_t>(state)];
		}
		return std::format("{} working, {} repaired and used, {} broken, {} without physics.", counts[1], counts[2], counts[3], counts[0]);
	}
}
