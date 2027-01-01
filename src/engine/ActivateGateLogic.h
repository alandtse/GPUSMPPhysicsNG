#pragma once

#include "engine/ActivateGate.h"

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <utility>

namespace SmpPhysics::ActivateGate
{
	/** @brief How long the key is held on a person before it takes their hair or clothes, in seconds; longer than a slow press to talk. */
	inline constexpr float kPersonHoldSeconds = 0.5f;
	/** @brief How long after its last event a key still counts as down, in milliseconds. A key let go while a menu is open sends no release. */
	inline constexpr std::uint64_t kKeyStaleMilliseconds = 250;

	/** @brief Follows the Activate key through its presses. The key's events come on one thread; IsDown, IsClosed and LetGo may be called from any. */
	class HoldLatch
	{
	public:
		/** @brief What to do with an event of the key. */
		enum class Answer
		{
			Pass,     ///< Give it to the game.
			Swallow,  ///< Keep it from the game.
			Finish    ///< Give the game this release as the end of a press that has already done something, so it does not activate.
		};

		Answer Press(std::uint64_t a_now) noexcept
		{
			taken = false;
			dropping = closed.exchange(false, std::memory_order_relaxed);
			lastSeen.store(dropping ? 0 : a_now, std::memory_order_relaxed);
			return dropping ? Answer::Swallow : Answer::Pass;
		}

		/**
		 * @param a_seconds How long the key has been down.
		 * @param a_gameSeconds How long the game waits before it takes an object.
		 */
		Answer Hold(std::uint64_t a_now, float a_seconds, float a_gameSeconds, Aim a_aim) noexcept
		{
			if (dropping || taken)
				return Answer::Swallow;
			lastSeen.store(a_now, std::memory_order_relaxed);
			if (a_aim == Aim::None || a_seconds < (a_aim == Aim::Person ? std::max(kPersonHoldSeconds, a_gameSeconds) : a_gameSeconds))
				return Answer::Pass;
			taken = true;
			closed.store(true, std::memory_order_relaxed);
			return Answer::Swallow;
		}

		Answer Release() noexcept
		{
			lastSeen.store(0, std::memory_order_relaxed);
			if (std::exchange(dropping, false))
				return Answer::Swallow;
			return std::exchange(taken, false) ? Answer::Finish : Answer::Pass;
		}

		[[nodiscard]] bool IsDown(std::uint64_t a_now) const noexcept
		{
			const std::uint64_t seen = lastSeen.load(std::memory_order_relaxed);
			return seen != 0 && a_now - std::min(seen, a_now) < kKeyStaleMilliseconds;
		}

		[[nodiscard]] bool IsClosed() const noexcept { return closed.load(std::memory_order_relaxed); }
		void LetGo() noexcept { closed.store(false, std::memory_order_relaxed); }

	private:
		std::atomic<std::uint64_t> lastSeen{};  ///< When the key was last seen down, or 0.
		std::atomic<bool> closed{};
		bool taken{};     ///< This press has taken hold of something.
		bool dropping{};  ///< This press ended a hold, so the game sees none of it.
	};
}
