// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#include "smp/HairTargetChoices.h"

#include <algorithm>
#include <format>
#include <tuple>

namespace SmpPhysics
{
	namespace
	{
		constexpr float kUnitsPerMetre = 70.0f;
	}

	std::vector<TargetChoice> TargetChoices(const HairTargetPick& a_pick, const TargetCandidates& a_candidates)
	{
		const TargetCandidate& console = a_candidates.console;
		std::vector<TargetChoice> choices;
		choices.push_back({ console.formID ? std::format("Automatic: {} (selected in the console)", console.name) : std::string("Automatic: you"), true, 0 });
		if (console.formID || (a_pick.pinned && !a_pick.formID))
			choices.push_back({ "You", false, 0 });

		const auto add = [&choices](const TargetCandidate& a_candidate, std::string a_label) {
			const bool listed = std::ranges::any_of(choices, [&](const TargetChoice& a_choice) { return !a_choice.automatic && a_choice.formID == a_candidate.formID; });
			if (a_candidate.formID && !listed)
				choices.push_back({ std::move(a_label), false, a_candidate.formID });
		};
		add(a_candidates.crosshair, std::format("{} (last looked at)", a_candidates.crosshair.name));
		std::vector<TargetCandidate> nearby = a_candidates.nearby;
		std::ranges::sort(nearby, [](const TargetCandidate& a_left, const TargetCandidate& a_right) { return std::tie(a_left.name, a_left.formID) < std::tie(a_right.name, a_right.formID); });
		for (const TargetCandidate& candidate : nearby)
			add(candidate, std::format("{} ({:.0f} m)", candidate.name, candidate.distance / kUnitsPerMetre));
		if (a_pick.pinned && a_candidates.current.formID == a_pick.formID)
			add(a_candidates.current, std::format("{} (not nearby)", a_candidates.current.name));
		return choices;
	}

	std::size_t CurrentTargetChoice(const std::vector<TargetChoice>& a_choices, const HairTargetPick& a_pick)
	{
		if (!a_pick.pinned)
			return 0;
		const auto found = std::ranges::find_if(a_choices, [&a_pick](const TargetChoice& a_choice) { return !a_choice.automatic && a_choice.formID == a_pick.formID; });
		return found == a_choices.end() ? 0 : static_cast<std::size_t>(found - a_choices.begin());
	}
}
