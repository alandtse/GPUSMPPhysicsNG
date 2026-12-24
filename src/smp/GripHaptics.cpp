#include "GripHaptics.h"

#include "StrandGrab.h"
#include "Utils/MathUtils.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <utility>

namespace SmpPhysics
{
	namespace
	{
		/** @brief The longest a time read from HIGGS is taken for, in seconds, so a mistyped setting cannot leave a controller buzzing. */
		constexpr double kMaxHiggsSeconds = 0.5;

		/** @brief One centimetre in game units. */
		constexpr float kCentimetre = 0.01f * kUnitsPerMetre;

		constexpr std::array<HapticFeel, 3> kFeels{ {
			{ .grab = 1.0f, .pull = 1.0f, .touch = 0.0f, .slowBrush = 0.5f, .fastBrush = 0.7f, .tickSpacing = 0.5f * kCentimetre, .tickSeconds = 0.015f, .tickInterval = 0.06f, .sheetSpan = 8.0f, .touchReach = 2.0f, .leaveReach = 3.0f },
			{ .grab = 1.25f, .pull = 1.15f, .touch = 1.0f, .slowBrush = 0.7f, .fastBrush = 0.85f, .tickSpacing = kCentimetre, .tickSeconds = 0.0f, .tickInterval = 0.0f, .sheetSpan = 40.0f, .touchReach = 3.0f, .leaveReach = 5.0f },
			{ .grab = 1.5f, .pull = 1.3f, .touch = 1.0f, .slowBrush = 0.9f, .fastBrush = 1.0f, .tickSpacing = kCentimetre, .tickSeconds = 0.02f, .tickInterval = 0.1f, .sheetSpan = kWidestSheet, .touchReach = 3.0f, .leaveReach = 5.0f },
		} };

		/** @brief What is held may be this far from the hand before that is a pull, in game units: light hair that settles in a still hand gets 2.4 from it. */
		constexpr float kSlackTension = 3.0f;
		/** @brief How long what is held trails behind a moving hand, in seconds: the lag of hdtSMP64's hold spring, and about that of a pose read back from the GPU. */
		constexpr float kHoldLag = 1.0f / 30.0f;
		/** @brief How much harder a hand pulls from one tick to the next, in game units. */
		constexpr float kPullTickSpacing = kCentimetre;
		constexpr float kPullTickSeconds = 0.02f;

		/** @brief A stroke starts once the hand has gone this far, in game units... */
		constexpr float kFirstTravel = kCentimetre;
		/** @brief ...at this speed or faster, in game units per second. */
		constexpr float kStartSpeed = 3.5f * kCentimetre;
		/** @brief It goes on down to this one: people stroke hair at 3 to 10 cm/s, while a hand held still drifts at up to 1.5. */
		constexpr float kKeepSpeed = 2.5f * kCentimetre;
		/** @brief The speed a stroke is at full strength from. */
		constexpr float kFastStroke = 50.0f * kCentimetre;
		/** @brief How quickly the hand's measured speed follows it, in seconds. */
		constexpr float kSpeedSmoothing = 0.02f;
		/** @brief Nothing else is felt for this long after a first touch, in seconds, so it stands apart. */
		constexpr float kTouchPause = 0.15f;
		/** @brief A hum is sent again every frame and lasts two frames and a pulse, at least this many seconds, so a late frame leaves no gap. */
		constexpr float kShortestHum = 0.025f;
		constexpr float kPulseSeconds = 0.005f;
		/** @brief A hand that has been off the surface for this many seconds touches it anew. */
		constexpr float kLiftSeconds = 0.25f;
		/** @brief A hand that moves farther than this in a frame was teleported or tracked anew, in game units. */
		constexpr float kHandJump = 30.0f;
	}

	float HapticStrengthAt(const HapticEvent& a_event, float a_elapsed) noexcept
	{
		if (!(a_elapsed >= 0.0f && a_elapsed < a_event.seconds))
			return 0.0f;
		return std::clamp(std::lerp(a_event.start, a_event.end, a_elapsed / a_event.seconds), 0.0f, 1.0f);
	}

	void HapticMix::Add(const HapticEvent& a_event, double a_now) noexcept
	{
		const auto strength = [a_now](const Playing& a_playing) { return HapticStrengthAt(a_playing.event, static_cast<float>(a_now - a_playing.start)); };
		*std::ranges::min_element(playing, {}, strength) = { a_event, a_now };
	}

	float HapticMix::StrengthAt(double a_now) const noexcept
	{
		float strongest = 0.0f;
		for (const Playing& one : playing)
			strongest = std::max(strongest, HapticStrengthAt(one.event, static_cast<float>(a_now - one.start)));
		return strongest;
	}

	HiggsHaptics ReadHiggsHaptics(const std::function<std::optional<double>(const char*)>& a_setting)
	{
		HiggsHaptics result;
		const auto read = [&a_setting](const char* a_name, double a_most, float& a_value) {
			if (const auto value = a_setting(a_name))
				a_value = static_cast<float>(Util::ClampFinite<double>(*value, 0.0, a_most, a_value));
		};
		read("GrabBaseHapticStrength", 1.0, result.grab);
		read("GrabHapticFadeTime", kMaxHiggsSeconds, result.grabSeconds);
		read("SelectionLockedBaseHapticStrength", 1.0, result.pull);
		read("SelectionLockedProportionalHapticStrength", 1.0, result.pullRange);
		read("PullHapticFadeTime", kMaxHiggsSeconds, result.pullSeconds);
		read("CollisionBaseHapticStrength", 1.0, result.touch);
		read("CollisionHapticDuration", kMaxHiggsSeconds, result.touchSeconds);
		return result;
	}

	const HapticFeel& FeelOf(HapticMaterial a_material) noexcept
	{
		return kFeels[static_cast<std::size_t>(a_material)];
	}

	HandPull MeasurePull(float a_tension, float a_overreach, float a_handSpeed) noexcept
	{
		const float tension = std::max(a_tension - kSlackTension - a_handSpeed * kHoldLag, 0.0f);
		const float overreach = std::max(a_overreach, 0.0f);
		const float share = std::max(tension / (kGrabDropDistance - kSlackTension), overreach / kGrabOverreachSlack);
		return { std::max(tension, overreach), std::min(share, 1.0f) };
	}

	HapticEvent GrabEvent(const HapticFeel& a_feel, const HiggsHaptics& a_higgs) noexcept
	{
		const float strength = a_higgs.grab * a_feel.grab;
		return { strength, strength, a_higgs.grabSeconds };
	}

	HapticEvent ReleaseEvent(const HapticFeel& a_feel, const HiggsHaptics& a_higgs) noexcept
	{
		return { a_higgs.grab * a_feel.grab, 0.0f, a_higgs.grabSeconds };
	}

	HapticEvent PullEvent(const HapticFeel& a_feel, const HiggsHaptics& a_higgs, float a_share) noexcept
	{
		const float strength = (a_higgs.pull + a_higgs.pullRange * a_share) * a_feel.pull;
		return { strength, strength, kPullTickSeconds };
	}

	HapticEvent SlipEvent(const HapticFeel& a_feel, const HiggsHaptics& a_higgs, float a_share) noexcept
	{
		return { std::max(GrabEvent(a_feel, a_higgs).start, PullEvent(a_feel, a_higgs, a_share).start), 0.0f, a_higgs.pullSeconds };
	}

	bool PullTicks::Step(float a_distance) noexcept
	{
		mark = std::min(mark, a_distance);
		if (!(a_distance >= mark + kPullTickSpacing))
			return false;
		mark = a_distance;
		return true;
	}

	float BrushStroke::Smallest(const Moves& a_moves) noexcept
	{
		return Length(std::ranges::min(a_moves, {}, Length));
	}

	void BrushStroke::Stop() noexcept
	{
		travelled = {};
		since = 0.0f;
		stroking = false;
	}

	void BrushStroke::Rest() noexcept
	{
		*this = {};
		lifted = 0.0f;
		touched = true;
	}

	void BrushStroke::Lift(float a_seconds) noexcept
	{
		lifted += a_seconds;
		wait -= a_seconds;
	}

	StrokeFeel BrushStroke::Step(const StrokeMove& a_move, const HapticFeel& a_feel, float a_seconds) noexcept
	{
		if (lifted >= kLiftSeconds)
			*this = {};
		lifted = 0.0f;
		if (!IsFiniteVector(a_move.hand) || !IsFiniteVector(a_move.surface) || !IsFiniteVector(a_move.root) || Length(a_move.hand) > kHandJump || !(a_seconds > 0.0f)) {
			Stop();
			return {};
		}
		std::ranges::shift_right(hands, 1);
		hands.front() = a_move.hand;
		Moves moves{ a_move.hand };
		for (std::size_t late = 0; late < kLateFrames; ++late) {
			moves[1 + 2 * late] = hands[late] - a_move.surface;
			moves[2 + 2 * late] = hands[late] - a_move.root;
		}
		const float follow = 1.0f - std::exp(-a_seconds / kSpeedSmoothing);
		for (std::size_t index = 0; index < moves.size(); ++index) {
			travelled[index] = travelled[index] + moves[index];
			velocity[index] = velocity[index] + (moves[index] / a_seconds - velocity[index]) * follow;
		}
		since += a_seconds;
		wait -= a_seconds;

		StrokeFeel felt;
		felt.speed = Smallest(velocity);
		const float travel = Smallest(travelled);
		const float needed = stroking ? a_feel.tickSpacing : kFirstTravel;
		const float slowest = stroking ? kKeepSpeed : kStartSpeed;
		if (travel >= needed && wait <= 0.0f) {
			const float speed = travel / since;
			if (speed < slowest) {
				Stop();
			} else {
				// What it went beyond a whole number of spacings counts toward the next tick, or the frame rate would set how many there are.
				const float left = std::fmod(travel, a_feel.tickSpacing) / travel;
				for (Vec3& sum : travelled)
					sum = sum * left;
				since *= left;
				stroking = true;
				felt.touch = !std::exchange(touched, true) && a_feel.touch > 0.0f;
				felt.tick = !felt.touch;
				felt.speed = speed;
				wait = felt.touch ? kTouchPause : a_feel.tickInterval;
			}
		} else if (travel < slowest * since && since >= needed / slowest) {
			Stop();
		}
		felt.moving = stroking && wait <= 0.0f && Smallest(velocity) >= kKeepSpeed;
		return felt;
	}

	HapticEvent BrushEvent(const HapticFeel& a_feel, const HiggsHaptics& a_higgs, const StrokeFeel& a_stroke, float a_frameSeconds) noexcept
	{
		if (a_stroke.touch) {
			const float strength = a_higgs.touch * a_feel.touch;
			return { strength, strength, a_higgs.touchSeconds };
		}
		const bool hums = a_feel.tickSeconds <= 0.0f;
		if (hums ? !a_stroke.moving : !a_stroke.tick)
			return {};
		const float strength = a_higgs.touch * std::lerp(a_feel.slowBrush, a_feel.fastBrush, std::clamp(a_stroke.speed / kFastStroke, 0.0f, 1.0f));
		return { strength, strength, hums ? std::max(2.0f * a_frameSeconds + kPulseSeconds, kShortestHum) : a_feel.tickSeconds };
	}
}
