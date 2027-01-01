#pragma once

#include "StrandGrab.h"

#include <optional>
#include <span>
#include <vector>

namespace SmpPhysics
{
	/** @brief How far off the view takes hold of hair and cloth, in game units: the game's own reach for an object (its fActivatePickLength default). */
	inline constexpr float kViewReach = 180.0f;

	/** @brief The hair or cloth the view is on. */
	struct ViewAim
	{
		float along{};                   ///< How far off it is, along the view.
		std::vector<GrabPick> strands;   ///< The strands to hold; empty when that is cloth between strands.
		std::optional<ClothPick> cloth;  ///< The cloth to hold, if no strand is under the view where it meets it.
	};

	/**
	 * @brief The first hair or cloth along the view.
	 * @param a_direction A unit vector.
	 * @return Nothing when neither is within kGrabReach of the line of view.
	 */
	[[nodiscard]] std::optional<ViewAim> AimAlongView(std::span<const GrabCandidate> a_candidates, const Vec3& a_eye, const Vec3& a_direction, float a_reach = kViewReach);
}
