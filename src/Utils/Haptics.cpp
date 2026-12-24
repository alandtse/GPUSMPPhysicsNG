#include "Haptics.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <system_error>
#include <thread>

#include <timeapi.h>

namespace Util::Haptics
{
	namespace
	{
		using Clock = std::chrono::steady_clock;

		/** @brief How long SteamVR plays one pulse, so pulses this far apart run on without a gap. */
		constexpr std::chrono::milliseconds kPulseInterval{ 5 };
		/** @brief How finely Windows is asked to time sleeps while a vibration plays, in milliseconds; a sleep of 5 ms otherwise takes 15. */
		constexpr UINT kTimerPeriod = 1;

		std::atomic<std::uint32_t> pulsesSent{ 0 };

		struct Player
		{
			std::mutex mutex;
			std::condition_variable wake;
			std::array<SmpPhysics::HapticMix, 2> hands;
			Clock::time_point created = Clock::now();

			[[nodiscard]] double Now() const { return std::chrono::duration<double>(Clock::now() - created).count(); }
			[[nodiscard]] std::array<float, 2> Strengths() const
			{
				const double now = Now();
				return { hands[0].StrengthAt(now), hands[1].StrengthAt(now) };
			}
		};

		/** @brief Sends each hand the strength it has now; false once both are still. */
		bool SendPulses(Player& a_player)
		{
			std::array<float, 2> strengths{};
			{
				const std::scoped_lock lock(a_player.mutex);
				strengths = a_player.Strengths();
			}
			auto* openvr = RE::BSOpenVR::GetSingleton();
			for (std::size_t hand = 0; openvr && hand < strengths.size(); ++hand) {
				if (strengths[hand] <= 0.0f)
					continue;
				openvr->TriggerHapticPulse(hand != 0, strengths[hand]);
				pulsesSent.fetch_add(1, std::memory_order_relaxed);
			}
			return std::ranges::max(strengths) > 0.0f;
		}

		void Run(Player& a_player)
		{
			for (;;) {
				{
					std::unique_lock lock(a_player.mutex);
					a_player.wake.wait(lock, [&] { return std::ranges::max(a_player.Strengths()) > 0.0f; });
				}
				timeBeginPeriod(kTimerPeriod);
				while (SendPulses(a_player))
					std::this_thread::sleep_for(kPulseInterval);
				timeEndPeriod(kTimerPeriod);
			}
		}

		/** @brief The one player, or null when its thread could not start. Never freed, because the process may end the thread while it still uses it. */
		Player* GetPlayer()
		{
			static Player* const player = []() -> Player* {
				auto created = std::make_unique<Player>();
				try {
					std::thread(Run, std::ref(*created)).detach();
				} catch (const std::system_error& error) {
					logger::warn("[Haptics] No controller vibration: {}", error.what());
					return nullptr;
				}
				return created.release();
			}();
			return player;
		}
	}

	void Play(std::size_t a_hand, const SmpPhysics::HapticEvent& a_event)
	{
		Player* player = GetPlayer();
		if (!player || a_hand >= player->hands.size())
			return;
		{
			const std::scoped_lock lock(player->mutex);
			player->hands[a_hand].Add(a_event, player->Now());
		}
		player->wake.notify_one();
	}

	std::uint32_t PulsesSent()
	{
		return pulsesSent.load(std::memory_order_relaxed);
	}
}
