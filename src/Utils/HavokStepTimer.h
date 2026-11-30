// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "Utils/StepTimeStats.h"

#include <cstdint>
#include <map>

/**
 * @brief Measures the CPU time of the engine's Havok world step (bhkWorld vfunc 50), for judging whether it is worth optimising.
 * @details Nothing is hooked until SetEnabled(true) is first called. The step runs on a job thread as often as on the main
 *          thread, and its time includes the wait for the world write lock and the step listeners.
 */
namespace HavokStepTimer
{
	struct Stats
	{
		bool enabled{ false };
		bool hooked{ false };
		StepTimeStats::Summary steps;
		std::uint64_t warmStartCalls{ 0 };                     ///< Steps with the load-time flag set; not timed.
		std::map<std::uint32_t, std::uint64_t> callsByThread;  ///< Timed steps per Windows thread ID.
		std::uint32_t frameThread{ 0 };                        ///< The thread that calls NextFrame().
	};

	void SetEnabled(bool a_enabled);
	void Reset();
	/** @brief Call once per presented frame. */
	void NextFrame();
	[[nodiscard]] Stats GetStats();
}
