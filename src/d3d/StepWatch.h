#pragma once

#include <algorithm>
#include <cstdint>
#include <optional>
#include <string_view>
#include <utility>

namespace SmpPhysics
{
	/** @brief What kept a frame from stepping its claims on the GPU while the solver stayed available. */
	enum class StepSkip : std::uint8_t
	{
		None,           ///< The step was recorded, or none was due.
		RendererBusy,   ///< Another thread held the renderer lock.
		NothingPacked,  ///< No claim's inputs matched the rig the solver holds for it.
		UploadRefused,  ///< Direct3D did not map a buffer for the frame's inputs.
	};

	[[nodiscard]] constexpr std::string_view StepSkipReason(StepSkip a_skip) noexcept
	{
		switch (a_skip) {
		case StepSkip::RendererBusy:
			return "the game or another mod was using the renderer";
		case StepSkip::NothingPacked:
			return "the characters' bones did not match the ones the solver holds";
		case StepSkip::UploadRefused:
			return "the GPU did not accept the frame's data";
		default:
			return "no reason was recorded";
		}
	}

	/** @brief Notices when most GPU steps of the last few seconds were skipped, which stiffens every claim without failing the solver. */
	class StepWatch
	{
	public:
		static constexpr float kWindowSeconds = 5.0f;
		static constexpr float kQuietSeconds = 60.0f;  ///< Shortest time between two reports.

		struct Stall
		{
			std::uint32_t skipped{};
			std::uint32_t frames{};
			StepSkip cause{ StepSkip::None };  ///< Why the last skipped frame of the window was skipped.
		};

		/**
		 * @brief Counts one frame that had claims to step; a frame that covers no time is left out, because nothing moves in it.
		 * @return The window that just ended when more than half of its frames were skipped and no report was made in the last kQuietSeconds.
		 */
		[[nodiscard]] std::optional<Stall> Note(StepSkip a_skip, float a_seconds) noexcept
		{
			if (!(a_seconds > 0.0f))
				return std::nullopt;
			windowSeconds += a_seconds;
			quietSeconds = std::max(0.0f, quietSeconds - a_seconds);
			++window.frames;
			if (a_skip != StepSkip::None) {
				++window.skipped;
				window.cause = a_skip;
			}
			if (windowSeconds < kWindowSeconds)
				return std::nullopt;
			windowSeconds = 0.0f;
			const Stall ended = std::exchange(window, {});
			if (quietSeconds > 0.0f || ended.skipped <= ended.frames - ended.skipped)
				return std::nullopt;
			quietSeconds = kQuietSeconds;
			return ended;
		}

	private:
		Stall window;
		float windowSeconds{};
		float quietSeconds{};
	};
}
