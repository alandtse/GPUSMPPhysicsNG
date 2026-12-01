// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "WorldPool.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <unordered_map>

namespace SmpPhysics
{
	/** @brief A fixed body's bounds in game units, and its triangles once a gather has wanted them. */
	struct WorldBody
	{
		std::array<float, 3> low{};
		std::array<float, 3> high{};
		WorldSoup triangles;  ///< Null until decoded.
	};

	/** @brief Keeps what was read from each fixed body, so a walk over the world only reads the ones it has not seen. */
	class WorldBodyCache
	{
	public:
		struct Visited
		{
			WorldBody& body;
			bool added;  ///< Whether the key was unknown, leaving the body for the caller to fill.
		};

		void BeginWalk() noexcept { ++walk; }

		/** @brief The body for a key, which must change whenever the body's geometry or placement does. */
		[[nodiscard]] Visited Visit(std::uint64_t a_key)
		{
			const auto [at, added] = slots.try_emplace(a_key);
			at->second.walk = walk;
			return { at->second.body, added };
		}

		/** @brief Drops the bodies this walk did not visit. */
		void EndWalk()
		{
			std::erase_if(slots, [this](const auto& a_slot) { return a_slot.second.walk != walk; });
		}

		void Clear() noexcept { slots.clear(); }
		[[nodiscard]] std::size_t Size() const noexcept { return slots.size(); }

	private:
		struct Slot
		{
			WorldBody body;
			std::uint64_t walk{};
		};
		std::unordered_map<std::uint64_t, Slot> slots;
		std::uint64_t walk{};
	};
}
