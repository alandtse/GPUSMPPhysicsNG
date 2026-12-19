// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#include "ClothContacts.h"

#include <algorithm>

namespace SmpPhysics
{
	void BuildClothColliders(const std::vector<GpuRig::ColliderPacked>& a_static, const std::vector<GpuRig::ColliderPacked>* a_external,
		std::vector<GpuRig::ColliderPacked>& a_out)
	{
		a_out.assign(a_static.begin(), a_static.end());
		if (!a_external || a_external->size() != kExternalColliderSlots || a_out.size() < kExternalColliderSlots)
			return;
		std::ranges::copy(*a_external, a_out.end() - static_cast<std::ptrdiff_t>(kExternalColliderSlots));
	}

	void ApplyClothRestExemptions(ClothSolverMesh& a_mesh, const std::vector<Collider>& a_colliders, const std::vector<Transform>& a_driverWorld,
		float a_particleRadius)
	{
		for (ClothParticle& particle : a_mesh.particles)
			particle.exemptMask = RestExemptMask(particle.position, a_particleRadius, a_colliders, a_driverWorld);
	}

	void BuildClothDrivers(const std::vector<Transform>& a_worlds, std::vector<GpuRig::DriverWorld>& a_out)
	{
		a_out.resize(a_worlds.size());
		std::ranges::transform(a_worlds, a_out.begin(), [](const Transform& a_world) { return GpuRig::PackDriverWorld(a_world); });
	}
}
