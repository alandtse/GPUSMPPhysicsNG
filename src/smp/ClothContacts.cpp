// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#include "ClothContacts.h"

namespace SmpPhysics
{
	void ApplyClothRestExemptions(ClothSolverMesh& a_mesh, const std::vector<Collider>& a_colliders, const std::vector<Transform>& a_driverWorld,
		float a_particleRadius)
	{
		for (ClothParticle& particle : a_mesh.particles)
			particle.exemptMask = RestExemptMask(particle.position, a_particleRadius, a_colliders, a_driverWorld);
	}
}
