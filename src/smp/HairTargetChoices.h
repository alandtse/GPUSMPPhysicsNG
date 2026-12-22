// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "smp/HairTargetPick.h"

#include <cstddef>
#include <cstdint>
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
	 * @brief The entries of the target box: automatic first, then the player, the character last looked at and everyone nearby by name.
	 * @details The player has an entry of its own only while automatic means someone else, or while pinned. A pinned character that is no longer nearby keeps an entry.
	 */
	[[nodiscard]] std::vector<TargetChoice> TargetChoices(const HairTargetPick& a_pick, const TargetCandidates& a_candidates);

	/** @brief The entry of a_choices that stands for a_pick; the automatic one when none does. */
	[[nodiscard]] std::size_t CurrentTargetChoice(const std::vector<TargetChoice>& a_choices, const HairTargetPick& a_pick);
}
