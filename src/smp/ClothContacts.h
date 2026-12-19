// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "ClothXpbd.h"
#include "Collision.h"
#include "GpuRigPacking.h"

#include <vector>

namespace SmpPhysics
{
	/**
	 * @brief A claim's colliders for its vertex cloth: a_static with its reserved external-proxy slots, the last kExternalColliderSlots entries,
	 *        replaced by this frame's a_external when that holds exactly that many and a_static has room for them.
	 * @details a_out's storage is reused, so a per-frame call allocates only when the colliders grow.
	 */
	void BuildClothColliders(const std::vector<GpuRig::ColliderPacked>& a_static, const std::vector<GpuRig::ColliderPacked>* a_external,
		std::vector<GpuRig::ColliderPacked>& a_out);

	/** @brief Marks, on each particle of a freshly built cloth, the colliders it starts inside, so they never push it out the far side. */
	void ApplyClothRestExemptions(ClothSolverMesh& a_mesh, const std::vector<Collider>& a_colliders, const std::vector<Transform>& a_driverWorld,
		float a_particleRadius);

	/** @brief The claim's drivers' world transforms as the compute shaders read them, one per driver. */
	void BuildClothDrivers(const std::vector<Transform>& a_worlds, std::vector<GpuRig::DriverWorld>& a_out);
}
