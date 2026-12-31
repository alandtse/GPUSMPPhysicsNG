// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "smp/ExternalSlots.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <optional>

namespace SmpPhysics
{
	/**
	 * @brief The wall behind someone seated, such as a throne's back, that their cape stays in front of.
	 * @details The ground's heights can only push cloth up, which throws a cape that swings into a tall back over its wearer.
	 *          This wall pushes it forward instead. It comes up from behind the cape, so one that is already past the back is
	 *          brought to the front rather than thrown.
	 */
	class SeatBack
	{
	public:
		static constexpr float kReach = 70.0f;  ///< How far behind the shoulders a wall is looked for.

		/** @brief How far along a horizontal ray, given its start and unit direction, the first fixed surface is, or nothing within kReach. */
		using WallAlong = std::function<std::optional<float>(const Vec3& a_from, const Vec3& a_direction)>;

		/**
		 * @brief Follows the wall behind a seated wearer.
		 * @param a_shoulders Where the cape is attached, at the height of its top.
		 * @param a_behind The level unit direction out of the wearer's back.
		 * @param a_length How far the cape reaches from its top.
		 * @param a_delta Seconds since the last call.
		 * @return Whether a wall has just appeared. It may pull the cape from behind the seat into the seat and its arms.
		 */
		[[nodiscard]] bool Update(const Vec3& a_shoulders, const Vec3& a_behind, float a_length, float a_delta, const WallAlong& a_wallAlong)
		{
			const bool before = shown.has_value();
			wait -= a_delta;
			if (wait <= 0.0f) {
				wait = kRefreshSeconds;
				const Vec3 side{ -a_behind.y, a_behind.x, 0.0f };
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
			return shown && !before;
		}

		void Clear() noexcept { *this = {}; }

		/**
		 * @brief The wall as a capsule so wide that its side is flat where the cape is.
		 * @param a_wearer A point on the wearer's upper body now. Once it has left the seat there is no wall, even before the next Update.
		 */
		[[nodiscard]] std::optional<ExternalProxy> Proxy(const Vec3& a_wearer) const noexcept
		{
			if (!shown || Length(a_wearer - shoulders) > kLeftSeat)
				return std::nullopt;
			const Vec3 middle = shoulders + behind * (*shown + kRadius);
			const Vec3 side = Vec3{ -behind.y, behind.x, 0.0f } * kHalfWidth;
			return ExternalProxy{ 0, middle - side, middle + side, kRadius };
		}

	private:
		static constexpr float kRefreshSeconds = 0.25f;
		static constexpr float kRayAside = 12.0f;
		static constexpr float kSpeed = 400.0f;    ///< How fast the wall comes up from behind, in units per second.
		static constexpr float kLeastRoom = 4.0f;  ///< The nearest the wall gets to the shoulders, so the cape fits.
		static constexpr float kRadius = 2000.0f;  ///< Bends 2.5 units over the 100 a cape hangs down.
		static constexpr float kHalfWidth = 200.0f;
		static constexpr float kLeftSeat = 60.0f;

		std::optional<float> shown;  ///< How far behind the shoulders the wall is now.
		float wall{};
		float wait{};
		Vec3 shoulders{};
		Vec3 behind{};
	};
}
