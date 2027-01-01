// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "Math.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>

namespace SmpPhysics
{
	/** @brief One vibration of a controller, whose strength, 0 to 1, changes evenly from its start to its end. */
	struct HapticEvent
	{
		float start = 0.0f;
		float end = 0.0f;
		float seconds = 0.0f;  ///< 0 for nothing.
	};

	/** @brief The strength an event has a_elapsed seconds after it began, 0 once it is over. */
	[[nodiscard]] float HapticStrengthAt(const HapticEvent& a_event, float a_elapsed) noexcept;

	/** @brief The vibration of one controller: the last two events, of which the stronger is felt while they overlap. */
	class HapticMix
	{
	public:
		/** @brief Adds an event that starts at a_now, in seconds, in place of whichever is weaker by then. */
		void Add(const HapticEvent& a_event, double a_now) noexcept;
		/** @brief The strength at a_now, 0 when nothing plays. */
		[[nodiscard]] float StrengthAt(double a_now) const noexcept;

	private:
		struct Playing
		{
			HapticEvent event;
			double start = 0.0;
		};
		std::array<Playing, 2> playing{};
	};

	/** @brief The strengths, 0 to 1, and times in seconds HIGGS vibrates a controller with; its own defaults until they are read. */
	struct HiggsHaptics
	{
		float grab = 0.2f;
		float grabSeconds = 0.06f;
		float pull = 0.05f;         ///< When a pull starts.
		float pullRange = 0.3f;     ///< Added to that as the pull gets harder.
		float pullSeconds = 0.15f;  ///< How long the end of a pull fades.
		float touch = 0.1f;         ///< When a hand touches something.
		float touchSeconds = 0.05f;
	};

	/** @brief HIGGS's own values, read by setting name; one a_setting does not give, or that is not usable, keeps its default. */
	[[nodiscard]] HiggsHaptics ReadHiggsHaptics(const std::function<std::optional<double>(const char*)>& a_setting);

	/** @brief What a hand feels when it holds or strokes a strand, softest first. */
	enum class HapticMaterial : std::uint8_t
	{
		Hair,
		Cloth,  ///< Capes, skirts and other clothing.
		Banner  ///< Cloth another plugin has hdtSMP64 simulate.
	};

	/** @brief The farthest apart two strands with material between them are, in game units: the bones of the largest banners. */
	inline constexpr float kWidestSheet = 90.0f;

	/** @brief How a material feels: multiples of HIGGS's strengths, and what a stroke over it gives. */
	struct HapticFeel
	{
		float grab;          ///< Of HIGGS's grab strength, on taking hold and letting go.
		float pull;          ///< Of its pull strength.
		float touch;         ///< Of its collision strength, for the first touch; 0 for none.
		float slowBrush;     ///< Of its collision strength, for the slowest stroke that is felt.
		float fastBrush;     ///< The same for a fast one.
		float tickSpacing;   ///< How far a stroke goes from one tick to the next, in game units.
		float tickSeconds;   ///< How long a tick lasts; 0 for an even hum for as long as the hand moves.
		float tickInterval;  ///< The least time between the starts of two ticks: a Touch controller lengthens each to 21 ms or more, so closer ones run together.
		float sheetSpan;     ///< Strands no farther apart than this have the material between them, in game units.
		float touchReach;    ///< How near the skin of a hand is to the bones when it touches the material, in game units: what is drawn hangs up to this far off them.
		float leaveReach;    ///< How far it is from them when it leaves the material again.
	};

	[[nodiscard]] const HapticFeel& FeelOf(HapticMaterial a_material) noexcept;

	/** @brief How far a hand has pulled what it holds. */
	struct HandPull
	{
		float distance = 0.0f;  ///< In game units; 0 while it follows the hand.
		float share = 0.0f;     ///< From 0 to 1, of how far it can be pulled before it slips.
	};

	/**
	 * @brief How hard a hand pulls, from what decides when a strand slips.
	 * @param a_tension How far the held point is from the hand, in game units.
	 * @param a_overreach How far the hand is past the length of the strand; 0 or less while it reaches, or when the length is not known.
	 * @param a_handSpeed In game units per second; what is held trails a moving hand, which is not a pull.
	 */
	[[nodiscard]] HandPull MeasurePull(float a_tension, float a_overreach, float a_handSpeed) noexcept;

	/** @brief The vibration of a hand that takes hold. */
	[[nodiscard]] HapticEvent GrabEvent(const HapticFeel& a_feel, const HiggsHaptics& a_higgs) noexcept;
	/** @brief The vibration of a hand that lets go. */
	[[nodiscard]] HapticEvent ReleaseEvent(const HapticFeel& a_feel, const HiggsHaptics& a_higgs) noexcept;
	/** @brief The vibration of one tick of a pull, a_share being HandPull::share. */
	[[nodiscard]] HapticEvent PullEvent(const HapticFeel& a_feel, const HiggsHaptics& a_higgs, float a_share) noexcept;
	/** @brief The vibration of a strand that slips out of a hand that pulled it a_share as hard as it could. */
	[[nodiscard]] HapticEvent SlipEvent(const HapticFeel& a_feel, const HiggsHaptics& a_higgs, float a_share) noexcept;

	/** @brief Ticks once for every so far a hand pulls harder, and not while it eases back or holds still. */
	class PullTicks
	{
	public:
		[[nodiscard]] bool Step(float a_distance) noexcept;

	private:
		float mark = 0.0f;  ///< The distance the next tick is counted from.
	};

	/** @brief How far a hand, and the strand it touches, moved since the last frame, in world space. */
	struct StrokeMove
	{
		Vec3 hand{};
		Vec3 surface{};  ///< Of the strand where the hand touches it.
		Vec3 root{};     ///< Of the point the strand hangs from.
	};

	/** @brief What an open hand on hair or cloth feels in one frame. */
	struct StrokeFeel
	{
		bool touch = false;   ///< It came to the surface.
		bool tick = false;    ///< It went another tick spacing over it.
		bool moving = false;  ///< It is stroking.
		float speed = 0.0f;   ///< In game units per second.
	};

	/**
	 * @brief Follows an open hand over hair or cloth.
	 * @details Only a hand that moves, and moves over both the surface and the point it hangs from, strokes. So a hand at rest feels nothing when
	 *          the wind moves the cloth or when it rides along with the wearer, and neither does one that carries the cloth with it.
	 *          Where the cloth is was worked out for a hand of up to two frames ago, so it is compared with those hands as well.
	 */
	class BrushStroke
	{
	public:
		/** @brief The hand touches a surface for one more frame. */
		[[nodiscard]] StrokeFeel Step(const StrokeMove& a_move, const HapticFeel& a_feel, float a_seconds) noexcept;
		/** @brief The hand is closed or full, so it feels nothing. It may lie on a surface, and opening it there is not a first touch. */
		void Rest() noexcept;
		/** @brief The hand touches nothing this frame. */
		void Lift(float a_seconds) noexcept;

	private:
		static constexpr std::size_t kLateFrames = 3;
		/** @brief The movement of the hand in the world, and over the surface and the root for each of the frames they may date from; a stroke is as long and as fast as the smallest. */
		using Moves = std::array<Vec3, 1 + 2 * kLateFrames>;
		[[nodiscard]] static float Smallest(const Moves& a_moves) noexcept;
		void Stop() noexcept;

		std::array<Vec3, kLateFrames> hands{};  ///< The movement of the hand in the last frames, this one first.
		Moves travelled{};                      ///< Since the last tick.
		Moves velocity{};                       ///< Smoothed over the last few frames.
		float since = 0.0f;                     ///< Seconds since the last tick, or since the count was started anew.
		float wait = 0.0f;                      ///< Seconds until another tick may start.
		float lifted = 1.0f;                    ///< Seconds since the hand last touched a surface.
		bool touched = false;
		bool stroking = false;
	};

	/** @brief The vibration of one frame of a stroke. */
	[[nodiscard]] HapticEvent BrushEvent(const HapticFeel& a_feel, const HiggsHaptics& a_higgs, const StrokeFeel& a_stroke, float a_frameSeconds) noexcept;
}
