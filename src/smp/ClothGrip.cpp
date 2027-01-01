// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#include "ClothGrip.h"

namespace SmpPhysics
{
	ClothGrip GripCloth(const ClothHand& a_hand, std::vector<GrabCandidate> a_particles, std::span<const ClothGrip> a_others)
	{
		for (const ClothGrip& other : a_others) {
			for (const ClothGrip::Particle& taken : other.particles)
				std::erase_if(a_particles, [&taken](const GrabCandidate& a_particle) { return a_particle.bone == static_cast<int>(taken.index); });
		}
		GrabHandShape shape;
		shape.segments[0] = { a_hand.point, a_hand.point };
		shape.segmentCount = 1;
		ClothGrip grip;
		grip.hand = a_hand.id;
		for (const GrabPick& pick : PickGrabCandidates(a_particles, shape, kClothGripReach, kMaxGrabPinsPerHand))
			grip.particles.push_back({ static_cast<std::uint32_t>(a_particles[pick.index].bone), a_hand.hand.Inverse().TransformPoint(pick.point), pick.point });
		return grip;
	}

	void CarryCloth(ClothGrip& a_grip, const Transform& a_hand, std::vector<ClothSwing>& a_swings)
	{
		for (ClothGrip::Particle& particle : a_grip.particles) {
			const Vec3 target = a_hand.TransformPoint(particle.anchor);
			a_swings.push_back({ particle.index, target, kClothGripSlack, particle.target });
			particle.target = target;
		}
	}
}
