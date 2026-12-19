// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include <cstddef>
#include <unordered_set>

namespace SmpPhysics
{
	/**
	 * @brief Whether every bone a skin names is a node of the scene graph that was walked.
	 * @details A skin's bone array holds raw pointers, so a shape being rebound (a face overlay while the head is skinned) can name a node
	 *          that was freed; reading its name or transform crashes. A null entry is an unbound slot, not a stale one.
	 */
	template <class Node>
	[[nodiscard]] bool AllBonesLive(Node* const* a_bones, std::size_t a_count, const std::unordered_set<const Node*>& a_live)
	{
		for (std::size_t index = 0; index < a_count; ++index) {
			if (a_bones[index] != nullptr && !a_live.contains(a_bones[index]))
				return false;
		}
		return true;
	}
}
