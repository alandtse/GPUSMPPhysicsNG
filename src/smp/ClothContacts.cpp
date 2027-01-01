// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#include "ClothContacts.h"

#include "RestRetarget.h"

#include <algorithm>
#include <cmath>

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

	std::size_t CountUnderArmor(const std::vector<Vec3>& a_points, const std::vector<SkinnedSurface>& a_surfaces,
		const std::vector<Transform>& a_driverWorld, const Vec3& a_axisPoint)
	{
		std::vector<char> under(a_points.size(), 0);
		for (const SkinnedSurface& surface : a_surfaces) {
			if (surface.deepPush || surface.clothOnly || surface.skin || !(surface.contactPenetration > 0.0f) || surface.indices.empty())
				continue;
			TriangleGrid shell;
			shell.Build(PoseSurface(surface, a_driverWorld), surface.indices, kSurfaceCellSize);
			for (std::size_t index = 0; index < a_points.size(); ++index) {
				if (std::isfinite(shell.RadialDepthInside(a_points[index], kRetargetReach, surface.contactPenetration, a_axisPoint)))
					under[index] = 1;
			}
		}
		return static_cast<std::size_t>(std::ranges::count(under, 1));
	}
}
