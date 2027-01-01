// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include <cstddef>
#include <initializer_list>
#include <unordered_set>
#include <utility>
#include <vector>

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

	/**
	 * @brief Every node at or below each root, found by appending a node's children through a_children(node, out).
	 * @details A node reached twice is visited once, and a null root or child is skipped.
	 */
	template <class Node, class Children>
	[[nodiscard]] std::unordered_set<const Node*> WalkNodes(std::initializer_list<Node*> a_roots, Children&& a_children)
	{
		std::unordered_set<const Node*> nodes;
		std::vector<Node*> pending(a_roots.begin(), a_roots.end());
		while (!pending.empty()) {
			Node* node = pending.back();
			pending.pop_back();
			if (node && nodes.insert(node).second)
				a_children(node, pending);
		}
		return nodes;
	}

	/**
	 * @brief The nodes of a scene graph that a build may read bones from, set for as long as the object lives on this thread.
	 * @details Raw bone pointers are checked against one walk per build rather than one per mesh. With no scope open every node is
	 *          live, so a reader outside a build behaves as it did before. A scope opened inside another hides it until it closes.
	 */
	template <class Node>
	class LiveNodeScope
	{
	public:
		explicit LiveNodeScope(std::unordered_set<const Node*> a_live) :
			live(std::move(a_live)), previous(current)
		{
			current = this;
		}
		~LiveNodeScope() { current = previous; }
		LiveNodeScope(const LiveNodeScope&) = delete;
		LiveNodeScope& operator=(const LiveNodeScope&) = delete;

		[[nodiscard]] static bool Active() { return current != nullptr; }

		/** @brief Whether a_node may be read; a null node is an unbound slot, not a stale one. */
		[[nodiscard]] static bool IsLive(const Node* a_node) { return !current || !a_node || current->live.contains(a_node); }

		[[nodiscard]] static bool AllLive(Node* const* a_bones, std::size_t a_count) { return !current || AllBonesLive(a_bones, a_count, current->live); }

	private:
		inline static thread_local LiveNodeScope* current = nullptr;

		std::unordered_set<const Node*> live;
		LiveNodeScope* previous;
	};
}
