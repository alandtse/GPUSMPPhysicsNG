// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#include "ClothContacts.h"

#include <algorithm>

namespace SmpPhysics
{
	void ApplyClothRestExemptions(ClothSolverMesh& a_mesh, const std::vector<Collider>& a_colliders, const std::vector<Transform>& a_driverWorld,
		float a_particleRadius)
	{
		std::uint32_t ground = 0u;
		for (std::size_t index = 0; index < std::min(a_colliders.size(), kMaximumExemptColliders); ++index)
			ground |= a_colliders[index].type == Collider::Type::Plane ? 1u << index : 0u;
		for (ClothParticle& particle : a_mesh.particles)
			particle.exemptMask = RestExemptMask(particle.position, a_particleRadius, a_colliders, a_driverWorld) & ~ground;
	}
}
