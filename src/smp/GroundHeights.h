// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "smp/Math.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>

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
		 * @param a_seatedTop Where the cape of someone seated is attached, to look for a seat back that rises above a_centre as well; empty for anyone else.
		 * @return How many rays were cast.
		 */
		int Update(const Vec3& a_centre, float a_lowest, float a_delta, std::span<const Vec3> a_seatedTop, const SurfaceBelow& a_surfaceBelow);

		/** @brief Lets the ground come up from below the cloth again, for a cloth put back at its starting pose. */
		void Restart() noexcept { started = false; }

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
		/** @brief Whether ground higher than a_wall reaches any of these places. */
		[[nodiscard]] bool WallOver(std::span<const Vec3> a_places, float a_wall) const noexcept;
		/** @param a_walls Whether ground higher than a_wall counts, or is left out as if it were below the cloth. */
		void Show(float a_lowest, float a_wall, bool a_walls, float a_delta);

		std::array<Cell, kGroundSide * kGroundSide> cells{};
		GroundHeights shown{};
		int cellX{};  ///< The first height's place in the world's grid; even, so a height keeps its turn when the grid moves.
		int cellY{};
		bool placed{};
		bool found{};
		bool changed{};  ///< A height is not shown as measured yet.
		bool started{};  ///< The cloth has felt the ground since it started.
		bool stepsMeasured{};
		bool crowded{};   ///< Something taller than the claim is where its cape is attached, so it is no seat back the cape fits in front of.
		bool castHigh{};  ///< The rays start high enough to meet a tall seat back.
		Vec3 restedAt{};
		float restedFor{};
		float refreshWait{};
		std::size_t refreshNext{};
	};
}
