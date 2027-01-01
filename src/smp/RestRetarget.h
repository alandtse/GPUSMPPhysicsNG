#pragma once

#include "Collision.h"
#include "SkinnedSurface.h"
#include "SmpRig.h"

#include <vector>

namespace SmpPhysics
{
	/** @brief How far out from the body axis, in Skyrim units, the drape looks for the face a sphere would exit through. */
	inline constexpr float kRetargetReach = 10.0f;
	/** @brief How far, in radians, a swing axis may be turned past its authored limit: the limits shape the hair on the bare body, not on what is worn over it. */
	inline constexpr float kRetargetMaxSwing = 0.6f;

	/** @brief The share of its springs' stiffness a cape keeps while the drape lets gravity settle it, so the body, not the authored rest, decides how it hangs. */
	inline constexpr float kDrapeSpringScale = 0.05f;

	/** @brief The gravity and spring scale the solver will run the rig with, so the drape can predict where it settles. */
	struct RetargetLoad
	{
		float gravity{};  ///< Skyrim units per second squared, already scaled by the gravity setting
		float stiffnessScale{ 1.0f };
	};

	/** @brief What DrapeRestOntoSupports produced: the rest pose to simulate from, and the joint angles it spent to get there. */
	struct RestRetarget
	{
		std::vector<Transform> restPose;  ///< one per rig bone, kinematic bones as given
		std::vector<Transform> sagPose;   ///< where restPose is predicted to settle under gravity, for comparing with the solver
		std::vector<Vec3> angleOffsets;   ///< one per rig bone: the draped rest's joint angles in the authored joint frame, zero for an untouched or kinematic bone
		int retargetedJoints{};
		float maxAngle{};     ///< largest angle any joint turned, in radians
		float maxBoneMove{};  ///< farthest any bone's rest moved from where the rig authored it, in Skyrim units
		float sagMaxMove{};   ///< farthest gravity is predicted to carry any bone from its rest, in Skyrim units
	};

	/**
	 * @brief Where the solver's springs settle a rest pose under gravity, joint by joint, within the joint limits and
	 *        resting on the body.
	 * @details Mirrors the solver's static balance: each joint's spring holds its equilibrium against the gravity torque on
	 *          its own bone, so the angle it settles at is the equilibrium plus that torque over the spring's stiffness,
	 *          clamped to the joint's limits. A joint without a spring falls to the limit gravity pulls it toward. A bone
	 *          whose spheres would sink into a surface that reaches deep behind its faces, or into the skin, deeper than
	 *          they rest already, measured out from the body axis through a_axisPoint, sags only as far as that surface
	 *          lets it, as the runtime contact would hold it.
	 * @param a_restPose The pose the joint frames are resolved from, one transform per rig bone.
	 * @param a_spheres The hair's collision spheres per rig bone, in each bone's own frame.
	 * @param a_driverWorld The driver transforms the surfaces are posed with.
	 */
	[[nodiscard]] std::vector<Transform> PredictGravitySag(const SmpRig& a_rig, const std::vector<Transform>& a_restPose, const std::vector<std::vector<BoneSphere>>& a_spheres,
		const std::vector<SkinnedSurface>& a_surfaces, const std::vector<Transform>& a_driverWorld, const Vec3& a_axisPoint, const RetargetLoad& a_load);

	/**
	 * @brief Turns the joints of a cape or cloak, authored to hang over armor, in toward the body it hangs in front of.
	 * @details Gravity pulls the cape down with its springs nearly slack (kDrapeSpringScale), so it comes to rest against the body
	 *          and worn skin, within the joint limits; the rest is then moved so that, with the springs at full stiffness,
	 *          gravity settles it at that pose. The one-sided armor shells are not used.
	 */
	[[nodiscard]] RestRetarget DrapeRestOntoSupports(const SmpRig& a_rig, const std::vector<Transform>& a_restPose,
		const std::vector<std::vector<BoneSphere>>& a_spheres, const std::vector<SkinnedSurface>& a_surfaces,
		const std::vector<Transform>& a_driverWorld, const Vec3& a_axisPoint, const RetargetLoad& a_load);
}
