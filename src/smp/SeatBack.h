// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "smp/ExternalSlots.h"
#include "smp/GroundHeights.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <optional>
#include <vector>

namespace SmpPhysics
{
	/**
	 * @brief The walls around someone in a seat with a tall back, such as a throne, that keep their cape in the seat, so they sit on it.
	 * @details The ground's heights can only push cloth up, which throws a cape that swings into a tall back over its wearer.
	 *          This wall pushes it forward instead. It comes up from behind the cape, so one that is already past the back is
	 *          brought to the front rather than thrown. The walls at the sides then close in from outside the cape in the same way.
	 */
	class SeatBack
	{
	public:
		static constexpr float kReach = 70.0f;  ///< How far behind the shoulders a wall is looked for.

		/** @brief How far along a horizontal ray, given its start and unit direction, the first fixed surface is, or nothing within kReach. */
		using WallAlong = std::function<std::optional<float>(const Vec3& a_from, const Vec3& a_direction)>;

		/** @brief The height of the first fixed surface below a point, or nothing when there is none within reach. */
		using SurfaceBelow = std::function<std::optional<float>(const Vec3& a_from)>;

		static constexpr std::size_t kMostWalls = 3;

		/** @brief A level direction turned a quarter to its left. */
		[[nodiscard]] static Vec3 SideOf(const Vec3& a_direction) noexcept { return { -a_direction.y, a_direction.x, 0.0f }; }

		/**
		 * @brief Follows the wall behind a seated wearer.
		 * @param a_shoulders Where the cape is attached, at the height of its top.
		 * @param a_behind The level unit direction out of the wearer's back.
		 * @param a_length How far the cape reaches from its top.
		 * @param a_delta Seconds since the last call.
		 * @return Whether a wall has just appeared. It may pull the cape from behind the seat into the seat and its arms.
		 */
		[[nodiscard]] bool Update(const Vec3& a_shoulders, const Vec3& a_behind, float a_length, float a_delta, const WallAlong& a_wallAlong, const SurfaceBelow& a_surfaceBelow)
		{
			const bool before = shown.has_value();
			wait -= a_delta;
			if (wait <= 0.0f) {
				wait = kRefreshSeconds;
				const Vec3 side = SideOf(a_behind);
				float nearest = std::numeric_limits<float>::max();
				for (const float aside : { -kRayAside, 0.0f, kRayAside }) {
					if (const std::optional<float> distance = a_wallAlong(a_shoulders + side * aside, a_behind))
						nearest = std::min(nearest, *distance);
				}
				if (nearest > kReach)
					shown.reset();
				else if (!shown)
					shown = std::max(a_length, nearest);
				wall = nearest;
			}
			if (shown)
				shown = std::max(*shown - kSpeed * a_delta, std::max(wall, kLeastRoom));
			shoulders = a_shoulders;
			behind = a_behind;
			const bool appeared = shown && !before;
			if (appeared)
				MeasureSeat(a_wallAlong, a_surfaceBelow);
			else
				aside = std::max(aside - kSideSpeed * a_delta, 0.0f);
			return appeared;
		}

		void Clear() noexcept { *this = {}; }

		/**
		 * @brief The wall behind and, when the seat reaches up to it, those at both sides, each as a capsule so wide that its side is flat where the cape is.
		 * @param a_wearer A point on the wearer's upper body now. Once it has left the seat there is no wall, even before the next Update.
		 */
		[[nodiscard]] std::vector<ExternalProxy> Proxies(const Vec3& a_wearer) const
		{
			if (!shown || Length(a_wearer - shoulders) > kLeftSeat)
				return {};
			std::vector<ExternalProxy> walls{ WallAt(behind, *shown) };
			if (seat) {
				const Vec3 side = SideOf(behind);
				walls.push_back(WallAt(side, room[0] + aside));
				walls.push_back(WallAt(side * -1.0f, room[1] + aside));
			}
			return walls;
		}

		/** @brief The ground for a cape held between the walls: slightly below the seat, which leaves the cape room under its wearer. */
		[[nodiscard]] std::optional<GroundGrid::Seat> Ground() const noexcept { return shown && seat ? std::optional{ GroundGrid::Seat{ *seat - kUnderSitter, shoulders - behind * kRayAside, behind } } : std::nullopt; }

	private:
		static constexpr float kRefreshSeconds = 0.25f;
		static constexpr float kRayAside = 12.0f;
		static constexpr float kSpeed = 400.0f;    ///< How fast the wall comes up from behind, in units per second.
		static constexpr float kLeastRoom = 4.0f;  ///< The nearest the wall gets to the shoulders, so the cape fits.
		static constexpr float kRadius = 2000.0f;  ///< Bends 2.5 units over the 100 a cape hangs down.
		static constexpr float kHalfWidth = 200.0f;
		static constexpr float kLeftSeat = 60.0f;
		static constexpr float kUnderSitter = 4.0f;
		static constexpr float kBeforeWall = 6.0f;
		static constexpr float kSameSeat = 8.0f;
		static constexpr float kArmAbove = 6.0f;    ///< How far above the seat its arms are looked for. Those of a throne in the game rise 10 above it.
		static constexpr float kArmReach = 40.0f;   ///< The farthest from the middle of the wearer that a seat has an arm.
		static constexpr float kNarrowest = 16.0f;  ///< The least and the most room left at each side of the wearer.
		static constexpr float kWidest = 26.0f;
		static constexpr float kSideStart = 80.0f;
		static constexpr float kSideSpeed = 160.0f;

		[[nodiscard]] ExternalProxy WallAt(const Vec3& a_direction, float a_distance) const noexcept
		{
			const Vec3 middle = shoulders + a_direction * (a_distance + kRadius);
			const Vec3 along = SideOf(a_direction) * kHalfWidth;
			return { 0, middle - along, middle + along, kRadius };
		}

		void MeasureSeat(const WallAlong& a_wallAlong, const SurfaceBelow& a_surfaceBelow)
		{
			// The shoulders can be over the back of a shallow seat, so the seat is looked for in front of them.
			seat = a_surfaceBelow(shoulders - behind * kRayAside);
			// A chair in front of a house wall has its own low back or the floor between the seat and the wall.
			const std::optional<float> atWall = a_surfaceBelow(shoulders + behind * std::max(wall - kBeforeWall, 0.0f));
			if (!seat || !atWall || std::fabs(*atWall - *seat) > kSameSeat) {
				seat.reset();
				return;
			}
			aside = kSideStart;
			const Vec3 side = SideOf(behind);
			const Vec3 from{ shoulders.x, shoulders.y, *seat + kArmAbove };
			for (std::size_t index = 0; index < room.size(); ++index) {
				const Vec3 outward = side * (index == 0 ? 1.0f : -1.0f);
				const float arm = a_wallAlong(from, outward).value_or(kReach);
				// Beside a stool there is nothing for the cape to lie on.
				const std::optional<float> beside = arm < kArmReach ? seat : a_surfaceBelow(shoulders - behind * kRayAside + outward * kNarrowest);
				if (!beside || std::fabs(*beside - *seat) > kSameSeat) {
					seat.reset();
					return;
				}
				room[index] = std::clamp(arm, kNarrowest, kWidest);
			}
		}

		std::optional<float> shown;  ///< How far behind the shoulders the wall is now.
		float wall{};
		float wait{};
		std::optional<float> seat;    ///< The height of a seat that reaches up to the wall.
		std::array<float, 2> room{};  ///< How far to the left and right of the shoulders the walls at the sides come to rest.
		float aside{};                ///< How much farther out they still are.
		Vec3 shoulders{};
		Vec3 behind{};
	};
}
