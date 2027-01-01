// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "smp/CrowdWearCall.h"
#include "smp/HairTargetPick.h"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace SmpPhysics
{
	/** @brief A character the target can be set to. */
	struct TargetCandidate
	{
		std::uint32_t formID{};
		std::string name;
		float distance{};  ///< Game units from the player.
	};

	/** @brief The characters the target box offers, by where they come from; a form ID of 0 means there is none. */
	struct TargetCandidates
	{
		TargetCandidate console;
		TargetCandidate crosshair;
		TargetCandidate current;  ///< The character that is the target now, 0 for the player.
		std::vector<TargetCandidate> nearby;
	};

	/** @brief One entry of the target box. */
	struct TargetChoice
	{
		std::string label;
		bool automatic{};        ///< Follows the console selection, and is the player without one.
		std::uint32_t formID{};  ///< The character to pin when not automatic, 0 for the player.
	};

	/**
	 * @brief The entries of the target box: automatic first, then the player, the character selected in the console, the one last looked at and everyone nearby by name.
	 * @details Automatic is the player while the console has nobody selected, so the player has an entry of its own only while it has. A pinned character that is no longer nearby keeps an entry.
	 */
	[[nodiscard]] std::vector<TargetChoice> TargetChoices(const HairTargetPick& a_pick, const TargetCandidates& a_candidates);

	/** @brief The entry of a_choices that stands for a_pick; the automatic one when none does. */
	[[nodiscard]] std::size_t CurrentTargetChoice(const std::vector<TargetChoice>& a_choices, const HairTargetPick& a_pick);

	/** @brief The entries of the Who box: every target choice, then all test characters and nobody. */
	[[nodiscard]] std::vector<std::string> WhoLabels(const std::vector<TargetChoice>& a_choices, std::size_t a_crowdCount);

	/** @brief The Who box's entry for a_scope, where a_choice of a_choiceCount target choices is the current one. */
	[[nodiscard]] std::size_t WhoIndex(ApplyTo a_scope, std::size_t a_choice, std::size_t a_choiceCount);

	/** @brief What an entry of the Who box stands for. */
	struct WhoPick
	{
		ApplyTo scope{ ApplyTo::Nobody };
		std::optional<std::size_t> choice;  ///< The target choice to take, when the scope is the target.
	};

	/** @brief What entry a_index stands for; one that is not in the box means nobody. */
	[[nodiscard]] WhoPick WhoAt(int a_index, std::size_t a_choiceCount);
}
