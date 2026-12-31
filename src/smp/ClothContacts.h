// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "ClothXpbd.h"
#include "Collision.h"
#include "SkinnedSurface.h"

#include <cstddef>
#include <vector>

namespace SmpPhysics
{
	/** @brief Marks, on each particle of a freshly built cloth, the colliders it starts inside, so they never push it out the far side. The ground always pushes it up. */
	void ApplyClothRestExemptions(ClothSolverMesh& a_mesh, const std::vector<Collider>& a_colliders, const std::vector<Transform>& a_driverWorld,
		float a_particleRadius);

	/** @brief How many of a_points are inside worn armor, by TriangleGrid::RadialDepthInside; a rig's own body surfaces do not count. */
	[[nodiscard]] std::size_t CountUnderArmor(const std::vector<Vec3>& a_points, const std::vector<SkinnedSurface>& a_surfaces,
		const std::vector<Transform>& a_driverWorld, const Vec3& a_axisPoint);
}
