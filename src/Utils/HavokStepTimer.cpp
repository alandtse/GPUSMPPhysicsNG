// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#include "Utils/HavokStepTimer.h"

#include <atomic>
#include <chrono>
#include <mutex>

namespace HavokStepTimer
{
	namespace
	{
		constexpr std::size_t kStepSimulationSlot = 50;

		std::atomic<bool> enabled{ false };
		std::atomic<bool> hooked{ false };
		std::once_flag hookOnce;
		std::mutex mutex;
		StepTimeStats::Recorder recorder;                      ///< Guarded by mutex.
		std::uint64_t warmStartCalls = 0;                      ///< Guarded by mutex.
		std::map<std::uint32_t, std::uint64_t> callsByThread;  ///< Guarded by mutex.
		std::uint32_t frameThread = 0;                         ///< Guarded by mutex.

		template <class Hook>
		std::uintptr_t TimedStep(RE::bhkWorld* a_world, std::uint32_t a_flag)
		{
			if (!enabled.load(std::memory_order_relaxed))
				return Hook::func(a_world, a_flag);
			if (a_flag != 0) {
				{
					const std::scoped_lock lock(mutex);
					++warmStartCalls;
				}
				return Hook::func(a_world, a_flag);
			}
			const auto begin = std::chrono::steady_clock::now();
			const std::uintptr_t result = Hook::func(a_world, a_flag);
			const double milliseconds = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
			const std::scoped_lock lock(mutex);
			recorder.Add(milliseconds);
			++callsByThread[GetCurrentThreadId()];
			return result;
		}

		// bhkWorld and bhkWorldM hold the same function in the slot, but each keeps its own original in case another plugin hooked one.
		struct WorldStepHook
		{
			static std::uintptr_t thunk(RE::bhkWorld* a_world, std::uint32_t a_flag) { return TimedStep<WorldStepHook>(a_world, a_flag); }
			static inline REL::Relocation<decltype(thunk)> func;
		};

		struct WorldMStepHook
		{
			static std::uintptr_t thunk(RE::bhkWorld* a_world, std::uint32_t a_flag) { return TimedStep<WorldMStepHook>(a_world, a_flag); }
			static inline REL::Relocation<decltype(thunk)> func;
		};
	}

	void SetEnabled(bool a_enabled)
	{
		if (a_enabled) {
			std::call_once(hookOnce, [] {
				stl::write_vfunc<kStepSimulationSlot, WorldStepHook>(RE::VTABLE_bhkWorld[0]);
				stl::write_vfunc<kStepSimulationSlot, WorldMStepHook>(RE::VTABLE_bhkWorldM[0]);
				hooked.store(true);
				logger::info("HavokStepTimer: hooked bhkWorld and bhkWorldM vfunc {}", kStepSimulationSlot);
			});
		}
		enabled.store(a_enabled, std::memory_order_relaxed);
	}

	void Reset()
	{
		const std::scoped_lock lock(mutex);
		recorder.Reset();
		warmStartCalls = 0;
		callsByThread.clear();
	}

	void NextFrame()
	{
		if (!enabled.load(std::memory_order_relaxed))
			return;
		const std::scoped_lock lock(mutex);
		frameThread = GetCurrentThreadId();
		recorder.NextFrame();
	}

	Stats GetStats()
	{
		const std::scoped_lock lock(mutex);
		Stats stats;
		stats.enabled = enabled.load(std::memory_order_relaxed);
		stats.hooked = hooked.load(std::memory_order_relaxed);
		stats.steps = recorder.Summarize();
		stats.warmStartCalls = warmStartCalls;
		stats.callsByThread = callsByThread;
		stats.frameThread = frameThread;
		return stats;
	}
}
