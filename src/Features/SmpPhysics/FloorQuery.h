// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "smp/Math.h"

#include <optional>

namespace RE
{
	class Actor;
}

namespace SmpPhysics
{
	/**
	 * @brief The world's floor under a point near an actor, from a few downward havok rays against fixed geometry. Game thread.
	 * @return The driver transform of the floor plane (see FitFloor), or nothing when no floor is within reach below.
	 */
	[[nodiscard]] std::optional<Transform> SampleWorldFloor(RE::Actor& a_actor, const Vec3& a_point);

	/** @brief The height of the first fixed surface below a point near an actor, or nothing when none is within reach. One havok ray; game thread. */
	[[nodiscard]] std::optional<float> SurfaceBelow(RE::Actor& a_actor, const Vec3& a_from);

	/** @brief How far from a_from the first fixed surface along a unit direction is, or nothing within a_reach. One havok ray; game thread. */
	[[nodiscard]] std::optional<float> WallAlong(RE::Actor& a_actor, const Vec3& a_from, const Vec3& a_direction, float a_reach);
}
