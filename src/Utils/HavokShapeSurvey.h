// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

namespace Util::HavokShapeSurvey
{
	/**
	 * @brief Counts the havok rigid bodies whose bounds come within a_radius of an actor, by motion and by shape.
	 * @details A measurement for deciding whether real collision geometry could be handed to the solver; nothing uses the
	 *          result. Bodies are found through the references of the loaded cells, so a body no reference owns (terrain)
	 *          is not counted. Mesh triangles are the totals of the shapes in reach, not only the triangles in reach.
	 * @param a_decode Also decode the compressed meshes to world-space triangles, count those in reach, and count the
	 *                 decoded points that fall outside their shape's bounds, which should be none.
	 * @param a_ownBodies Count the actor's own rigid bodies (its ragdoll) instead of the world around it.
	 */
	[[nodiscard]] json Near(RE::Actor* a_actor, float a_radius, bool a_decode, bool a_ownBodies);
}
