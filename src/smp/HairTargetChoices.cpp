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
		choices.push_back({ console.formID ? std::format("Automatic: {} (selected in the console)", console.name) : std::string("You"), true, 0 });
		if (console.formID)
			choices.push_back({ "You", false, 0 });

		const auto add = [&choices](const TargetCandidate& a_candidate, std::string a_label) {
			const bool listed = std::ranges::any_of(choices, [&](const TargetChoice& a_choice) { return !a_choice.automatic && a_choice.formID == a_candidate.formID; });
			if (a_candidate.formID && !listed)
				choices.push_back({ std::move(a_label), false, a_candidate.formID });
		};
		add(console, std::format("{} (keep this character)", console.name));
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

	std::vector<std::string> WhoLabels(const std::vector<TargetChoice>& a_choices, std::size_t a_crowdCount)
	{
		std::vector<std::string> labels;
		for (const TargetChoice& choice : a_choices)
			labels.push_back(choice.label);
		labels.push_back(std::format("All test characters ({})", a_crowdCount));
		labels.emplace_back("Nobody (browse only)");
		return labels;
	}

	std::size_t WhoIndex(ApplyTo a_scope, std::size_t a_choice, std::size_t a_choiceCount)
	{
		if (a_scope == ApplyTo::Target)
			return a_choice;
		return a_choiceCount + (a_scope == ApplyTo::Crowd ? 0 : 1);
	}

	WhoPick WhoAt(int a_index, std::size_t a_choiceCount)
	{
		if (a_index < 0)
			return {};
		const auto index = static_cast<std::size_t>(a_index);
		if (index < a_choiceCount)
			return { ApplyTo::Target, index };
		return { index == a_choiceCount ? ApplyTo::Crowd : ApplyTo::Nobody, std::nullopt };
	}
}
