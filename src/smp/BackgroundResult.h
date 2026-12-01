// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include <chrono>
#include <future>
#include <optional>
#include <thread>
#include <type_traits>
#include <utility>

namespace SmpPhysics
{
	/** @brief Computes one value at a time on its own thread, for a caller that polls for it. */
	template <typename T>
	class BackgroundResult
	{
	public:
		/** @brief Whether a started value has been neither taken nor discarded. */
		[[nodiscard]] bool Busy() const noexcept { return pending.valid(); }

		/** @brief Starts a_work, which must own everything it reads; an unfinished earlier value is discarded. */
		template <typename F>
		void Start(F&& a_work)
		{
			std::packaged_task<T()> task(std::forward<F>(a_work));
			std::future<T> started = task.get_future();
			// Detached rather than std::async, whose future would block a static destructor on a thread the process may have ended.
			std::thread(std::move(task)).detach();
			// Assigned only once the thread exists: a future with no thread behind it would stay busy forever.
			pending = std::move(started);
		}

		/** @brief The value if it is ready, once, rethrowing what its work threw; never blocks. */
		[[nodiscard]] std::optional<T> Take()
		{
			if (!pending.valid() || pending.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
				return std::nullopt;
			return pending.get();
		}

		void Discard() noexcept { pending = {}; }

	private:
		std::future<T> pending;
	};
}
