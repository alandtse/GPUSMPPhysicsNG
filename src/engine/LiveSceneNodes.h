// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "smp/LiveBones.h"

#include "RE/N/NiNode.h"

#include <initializer_list>
#include <unordered_set>
#include <vector>

namespace SmpPhysics
{
	using LiveSceneScope = LiveNodeScope<RE::NiAVObject>;

	/** @brief Every node at or below each root, so a skin's raw bone pointers can be checked before they are read. */
	[[nodiscard]] inline std::unordered_set<const RE::NiAVObject*> WalkedNodes(std::initializer_list<RE::NiAVObject*> a_roots)
	{
		return WalkNodes<RE::NiAVObject>(a_roots, [](RE::NiAVObject* a_object, std::vector<RE::NiAVObject*>& a_out) {
			if (RE::NiNode* node = a_object->AsNode()) {
				for (auto& child : node->GetChildren())
					a_out.push_back(child.get());
			}
		});
	}
}
