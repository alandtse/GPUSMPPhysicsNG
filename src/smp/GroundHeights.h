// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "smp/Math.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>

namespace SmpPhysics
{
	/** @brief Heights along one side of the ground under a claim. Mirrored in HairContactQuery.hlsli. */
	inline constexpr int kGroundSide = 17;
	inline constexpr float kGroundSpacing = 8.0f;  ///< Distance between two heights. Mirrored in HairContactQuery.hlsli.

	/** @brief The ground around a claim as heights at the corners of a world-aligned grid. */
	struct GroundHeights
	{
		float originX{};  ///< World x of the first height.
		float originY{};
		float highest{};                                         ///< No height is above this one.
		std::array<float, kGroundSide * kGroundSide> heights{};  ///< Row by row along x.
	};

	/**
	 * @brief How far a point is above the ground, measured along its slope; negative below it.
	 * @details The ground runs straight between heights and level past the edge of the grid.
	 * @param a_outward Receives the ground's unit normal there.
	 */
	[[nodiscard]] float GroundDistance(const GroundHeights& a_ground, const Vec3& a_point, Vec3& a_outward) noexcept;

	/** @brief How far above their feet the shoulders of someone who sits are at least, and of someone who lies are not. */
	inline constexpr float kLowestSeated = 40.0f;

	/** @brief Whether someone the game calls seated sits up. It says the same of some who lie on the ground, where a slope would pass for a seat's back. */
	[[nodiscard]] constexpr bool SitsUp(float a_highest, float a_feet) noexcept { return a_highest > a_feet + kLowestSeated; }

	/**
	 * @brief The height the ground's rays start at.
	 * @param a_highest The highest point of the cape's attachment.
	 * @param a_atSeat Whether the wearer is on a seat or on the way to or from one. What rises above their shoulders, such as a
	 *        tall back, is not ground then: it would lift the cape over their head.
	 * @param a_feet The height the wearer stands, sits or lies at. Rays from the shoulders of someone who lies on the ground would
	 *        start inside it.
	 */
	[[nodiscard]] float GroundRayStart(float a_highest, bool a_atSeat, float a_feet) noexcept;

	/**
	 * @brief Keeps the heights around a moving claim, casting a few rays a frame.
	 * @details Every second height is measured with one ray as soon as the claim comes near it, and the ones between are the mean
	 *          of their neighbours. Around a step in the ground, such as a chair, every height is measured again with several rays
	 *          once the claim stays in place, so a thin chair back is not missed.
	 */
	class GroundGrid
	{
	public:
		/** @brief The height of the first surface below a point, or nothing when there is none within reach. */
		using SurfaceBelow = std::function<std::optional<float>(const Vec3& a_from)>;

		/**
		 * @param a_centre The middle of what should have ground under it; the rays start at its height.
		 * @param a_lowest The lowest point of the cloth. Ground that is new to a cloth which starts below it comes up from there.
		 * @param a_delta Seconds since the last call.
		 * @return How many rays were cast.
		 */
		int Update(const Vec3& a_centre, float a_lowest, float a_delta, const SurfaceBelow& a_surfaceBelow);

		/** @brief Lets the ground come up from below the cloth again, for a cloth that is about to be put or pushed over other ground. */
		void Restart() noexcept
		{
			started = false;
			restarted = true;
		}

		/** @brief A seat that someone sits on their cape in. */
		struct Seat
		{
			float height{};
			Vec3 front{};   ///< A point on the seat in front of which the ground is as measured, down to the floor.
			Vec3 behind{};  ///< The level unit direction out of the sitter's back.
		};

		/** @brief Keeps the ground from coming up higher than a seat and closes the gaps around the seat behind its front, or stops with nothing. */
		void SitOn(const std::optional<Seat>& a_seat) noexcept
		{
			changed = changed || a_seat.has_value() != seat.has_value() || (seat && (a_seat->height != seat->height || Length(a_seat->front - seat->front) > 1.0f || Length(a_seat->behind - seat->behind) > 0.02f));
			if (changed)
				seat = a_seat;
		}

		/** @brief The ground, or null while no ray has met any. */
		[[nodiscard]] const GroundHeights* Ground() const noexcept { return found ? &shown : nullptr; }

	private:
		struct Cell
		{
			float height{};
			float from{};  ///< The height its rays started at.
			int rays{};    ///< How many rays measured it; none for a height that is not known.
			bool met{};    ///< Whether a ray met a surface.
			bool shown{};  ///< The cloth has already felt a height here, so a higher one comes up slowly.
		};

		void MoveTo(int a_cellX, int a_cellY);
		int Measure(std::size_t a_index, int a_rays, float a_from, const SurfaceBelow& a_surfaceBelow);
		int MeasureNew(float a_from, const SurfaceBelow& a_surfaceBelow);
		int MeasureSteps(float a_from, const SurfaceBelow& a_surfaceBelow);
		int Refresh(float a_from, const SurfaceBelow& a_surfaceBelow);
		[[nodiscard]] bool Uneven(int a_x, int a_y) const noexcept;
		void Show(float a_lowest, float a_delta);

		std::array<Cell, kGroundSide * kGroundSide> cells{};
		GroundHeights shown{};
		int cellX{};  ///< The first height's place in the world's grid; even, so a height keeps its turn when the grid moves.
		int cellY{};
		bool placed{};
		bool found{};
		bool changed{};    ///< A height is not shown as measured yet.
		bool started{};    ///< The cloth has felt the ground since it started.
		bool restarted{};  ///< The ground is still on its way up from a restart, under a cloth that lies across it.
		bool stepsMeasured{};
		Vec3 restedAt{};
		float restedFor{};
		std::optional<Seat> seat;
		float refreshWait{};
		std::size_t refreshNext{};
	};
}
