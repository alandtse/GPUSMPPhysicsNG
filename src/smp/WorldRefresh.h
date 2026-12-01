// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "Math.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <span>
#include <vector>

namespace SmpPhysics
{
	/** @brief How far around each character the world pool is gathered, in game units. */
	inline constexpr float kWorldGatherRadius = 256.0f;
	/** @brief How far a character may move from where the pool was gathered before it is gathered again, in game units. */
	inline constexpr float kWorldRegatherDistance = 96.0f;
	/** @brief Shortest time between two gathers made because characters moved. */
	inline constexpr std::chrono::milliseconds kWorldGatherInterval{ 100 };
	/** @brief How often the fixed bodies are compared with the ones the pool was gathered from. */
	inline constexpr std::chrono::milliseconds kWorldSignatureInterval{ 250 };

	/** @brief Which havok world, and which cell or worldspace in it, a pool belongs to; zeros stand for none. */
	struct WorldKey
	{
		std::uintptr_t world{};
		std::uint32_t space{};
		bool operator==(const WorldKey&) const = default;
	};

	/** @brief Decides when the world pool is stale: another world, characters outside it, or changed bodies. */
	class WorldRefresh
	{
	public:
		using Time = std::chrono::steady_clock::time_point;

		/** @brief Records the world now in use. @return Whether it differs from the last, which makes the pool's triangles wrong. */
		[[nodiscard]] bool Enter(const WorldKey& a_key)
		{
			if (a_key == key)
				return false;
			*this = {};
			key = a_key;
			return true;
		}

		/** @brief Whether a gather is wanted: none yet in this world, or a centre has moved beyond what the last one covers. */
		[[nodiscard]] bool GatherDue(std::span<const Vec3> a_centres, Time a_now) const
		{
			if (a_centres.empty())
				return false;
			if (!gathered)
				return true;
			if (a_now - gatheredTime < kWorldGatherInterval)
				return false;
			return !std::ranges::all_of(a_centres, [this](const Vec3& a_centre) {
				return std::ranges::any_of(centres, [&a_centre](const Vec3& a_from) { return Length(a_centre - a_from) <= kWorldRegatherDistance; });
			});
		}

		/** @brief Whether the bodies are due another comparison. */
		[[nodiscard]] bool SignatureDue(Time a_now) const { return gathered && a_now - checkedTime >= kWorldSignatureInterval; }

		/** @brief Records a comparison. @return Whether the bodies differ from the ones last gathered. */
		[[nodiscard]] bool NoteSignature(std::uint64_t a_signature, Time a_now)
		{
			checkedTime = a_now;
			return a_signature != signature;
		}

		void NoteGather(std::span<const Vec3> a_centres, std::uint64_t a_signature, Time a_now)
		{
			centres.assign(a_centres.begin(), a_centres.end());
			signature = a_signature;
			gatheredTime = a_now;
			checkedTime = a_now;
			gathered = true;
		}

	private:
		WorldKey key;
		std::vector<Vec3> centres;
		std::uint64_t signature{};
		Time gatheredTime{};
		Time checkedTime{};
		bool gathered{};
	};
}
