// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

/** @brief Totals of a timed call that runs zero or more times a frame, with percentiles of the time it takes per frame. */
namespace StepTimeStats
{
	struct Summary
	{
		std::uint64_t calls{ 0 };
		std::uint64_t frames{ 0 };         ///< Frames seen, with or without a call.
		std::uint64_t steppedFrames{ 0 };  ///< Frames that held at least one call.
		double millisecondsPerCall{ 0.0 };
		double maxCallMilliseconds{ 0.0 };
		double millisecondsPerSteppedFrame{ 0.0 };
		double callsPerSteppedFrame{ 0.0 };
		double p50FrameMilliseconds{ 0.0 };
		double p95FrameMilliseconds{ 0.0 };
		double p99FrameMilliseconds{ 0.0 };
		double maxFrameMilliseconds{ 0.0 };
	};

	class Recorder
	{
	public:
		/** @brief Frames whose total is kept for the percentiles; later frames still count in the means and the maximum. */
		static constexpr std::size_t kMaxFrameSamples = 1u << 16;

		void Add(double a_milliseconds)
		{
			++calls;
			totalMilliseconds += a_milliseconds;
			maxCallMilliseconds = std::max(maxCallMilliseconds, a_milliseconds);
			++frameCalls;
			frameMilliseconds += a_milliseconds;
		}

		void NextFrame()
		{
			++frames;
			if (frameCalls == 0)
				return;
			++steppedFrames;
			maxFrameMilliseconds = std::max(maxFrameMilliseconds, frameMilliseconds);
			if (frameSamples.size() < kMaxFrameSamples)
				frameSamples.push_back(static_cast<float>(frameMilliseconds));
			frameCalls = 0;
			frameMilliseconds = 0.0;
		}

		void Reset() { *this = Recorder{}; }

		[[nodiscard]] Summary Summarize() const
		{
			Summary summary;
			summary.calls = calls;
			summary.frames = frames;
			summary.steppedFrames = steppedFrames;
			summary.maxCallMilliseconds = maxCallMilliseconds;
			summary.maxFrameMilliseconds = maxFrameMilliseconds;
			if (calls != 0)
				summary.millisecondsPerCall = totalMilliseconds / static_cast<double>(calls);
			if (steppedFrames != 0) {
				// The frame still open is left out of both, so the two means describe the same frames.
				summary.millisecondsPerSteppedFrame = (totalMilliseconds - frameMilliseconds) / static_cast<double>(steppedFrames);
				summary.callsPerSteppedFrame = static_cast<double>(calls - frameCalls) / static_cast<double>(steppedFrames);
			}
			if (!frameSamples.empty()) {
				std::vector<float> sorted = frameSamples;
				std::sort(sorted.begin(), sorted.end());
				summary.p50FrameMilliseconds = Percentile(sorted, 0.50);
				summary.p95FrameMilliseconds = Percentile(sorted, 0.95);
				summary.p99FrameMilliseconds = Percentile(sorted, 0.99);
			}
			return summary;
		}

	private:
		/** @brief Nearest-rank percentile of an ascending list that is not empty. */
		[[nodiscard]] static double Percentile(const std::vector<float>& a_sorted, double a_fraction)
		{
			const auto rank = static_cast<std::size_t>(std::ceil(a_fraction * static_cast<double>(a_sorted.size())));
			return a_sorted[std::clamp<std::size_t>(rank, 1, a_sorted.size()) - 1];
		}

		std::uint64_t calls{ 0 };
		std::uint64_t frames{ 0 };
		std::uint64_t steppedFrames{ 0 };
		std::uint64_t frameCalls{ 0 };
		double totalMilliseconds{ 0.0 };
		double frameMilliseconds{ 0.0 };
		double maxCallMilliseconds{ 0.0 };
		double maxFrameMilliseconds{ 0.0 };
		std::vector<float> frameSamples;
	};
}
