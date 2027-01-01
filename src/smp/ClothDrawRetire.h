// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace SmpPhysics
{
	/** @brief Frames a substitute stays alive after it is unbound, so a draw that already read it finishes first. */
	inline constexpr std::uint64_t kClothDrawRetireFrames = 4;

	/** @brief Items that were unbound and are freed kClothDrawRetireFrames ticks after they were retired. */
	template <typename T>
	class RetiredItems
	{
	public:
		void Retire(T a_item, std::uint64_t a_frame) { retired.push_back({ std::move(a_item), a_frame }); }

		/** @brief Frees every item retired at least kClothDrawRetireFrames frames before a_frame; returns how many were freed. */
		std::size_t Purge(std::uint64_t a_frame)
		{
			const std::size_t before = retired.size();
			std::erase_if(retired, [a_frame](const Entry& a_entry) {
				return a_frame >= a_entry.frame && a_frame - a_entry.frame >= kClothDrawRetireFrames;
			});
			return before - retired.size();
		}

		[[nodiscard]] std::size_t Size() const noexcept { return retired.size(); }
		void Clear() noexcept { retired.clear(); }

	private:
		struct Entry
		{
			T item;
			std::uint64_t frame{};
		};

		std::vector<Entry> retired;
	};
}
