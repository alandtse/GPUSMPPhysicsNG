#include "RestRetarget.h"

#include "TriangleGrid.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace SmpPhysics
{
	namespace
	{
		constexpr float kMinimumTurn = 1.0e-4f;
		constexpr int kSagIterations = 6;      ///< the gravity torque depends on the settled orientation, so the balance is found by iteration
		constexpr int kSupportBisections = 8;  ///< halvings of a bone's sag to find where it comes to rest on a support
		constexpr float kSupportSlack = 1.0e-3f;

		struct RigTopology
		{
			std::vector<int> jointOfBone;
			std::vector<int> order;  ///< dynamic bones, parents first
			std::vector<JointFrames> frames;
		};

		RigTopology ResolveTopology(const SmpRig& a_rig, const std::vector<Transform>& a_restPose)
		{
			RigTopology topology;
			const std::size_t boneCount = a_rig.bones.size();
			topology.jointOfBone.assign(boneCount, -1);
			for (std::size_t index = 0; index < a_rig.joints.size(); ++index) {
				const int child = a_rig.joints[index].child;
				if (child >= 0 && static_cast<std::size_t>(child) < boneCount)
					topology.jointOfBone[static_cast<std::size_t>(child)] = static_cast<int>(index);
			}
			topology.order = BuildParentFirstOrder(a_rig, topology.jointOfBone);
			topology.frames.resize(boneCount);
			for (const int bone : topology.order) {
				const RigJoint& joint = a_rig.joints[static_cast<std::size_t>(topology.jointOfBone[static_cast<std::size_t>(bone)])];
				topology.frames[static_cast<std::size_t>(bone)] = ResolveJointFrames(joint, a_restPose[static_cast<std::size_t>(bone)], a_restPose[static_cast<std::size_t>(joint.parent)]);
			}
			return topology;
		}

		Quat JointRotation(const Transform& a_parentPose, const JointFrames& a_frames) noexcept
		{
			return a_parentPose.rotation * a_frames.frameB.rotation;
		}

		Vec3 Pivot(const Transform& a_parentPose, const JointFrames& a_frames) noexcept
		{
			return a_parentPose.translation + a_parentPose.rotation.Rotate(a_frames.frameB.translation);
		}

		/** @brief The bone pose a joint at a_angles produces, as the solver's PoseFor composes it. */
		Transform PoseFromAngles(const Quat& a_jointRotation, const JointFrames& a_frames, const Vec3& a_pivot, const Vec3& a_angles) noexcept
		{
			Transform pose;
			pose.rotation = (a_jointRotation * FromEulerXYZ(a_angles) * Conjugate(a_frames.frameA.rotation)).Normalized();
			pose.translation = a_pivot - pose.rotation.Rotate(a_frames.frameA.translation);
			return pose;
		}

		Vec3 JointAngles(const Transform& a_parentPose, const Transform& a_pose, const JointFrames& a_frames) noexcept
		{
			return ToEulerXYZ(Conjugate(JointRotation(a_parentPose, a_frames)) * a_pose.rotation * a_frames.frameA.rotation);
		}

		/** @brief The angles a bone settles at under gravity when its parent is at a_parentPose: the solver's static balance per axis. */
		Vec3 SettleUnderGravity(const RigBone& a_bone, const RigJoint& a_joint, const JointFrames& a_frames, const Transform& a_parentPose, const RetargetLoad& a_load) noexcept
		{
			const Quat jointRotation = JointRotation(a_parentPose, a_frames);
			const Vec3 pivot = Pivot(a_parentPose, a_frames);
			const float lower[3] = { a_joint.angularLower.x, a_joint.angularLower.y, a_joint.angularLower.z };
			const float upper[3] = { a_joint.angularUpper.x, a_joint.angularUpper.y, a_joint.angularUpper.z };
			const float equilibrium[3] = { a_joint.angularEquilibrium.x, a_joint.angularEquilibrium.y, a_joint.angularEquilibrium.z };
			const float stiffness[3] = { a_joint.angularStiffness.x, a_joint.angularStiffness.y, a_joint.angularStiffness.z };
			const Vec3 weight{ 0.0f, 0.0f, -a_load.gravity * a_bone.mass * a_bone.gravityFactor };
			Vec3 settled = a_joint.angularEquilibrium;
			for (int iteration = 0; iteration < kSagIterations; ++iteration) {
				const Transform pose = PoseFromAngles(jointRotation, a_frames, pivot, settled);
				const Vec3 torque = Conjugate(jointRotation).Rotate(Cross(pose.translation - pivot, weight));
				const float torqueAxis[3] = { torque.x, torque.y, torque.z };
				const float current[3] = { settled.x, settled.y, settled.z };
				// The torque falls as the bone swings toward the vertical, so the step toward the balance is damped by
				// that slope, the lever times the weight, or the iteration overshoots and converges slowly.
				const float slope = Length(pose.translation - pivot) * std::fabs(weight.z);
				float angle[3];
				for (int axis = 0; axis < 3; ++axis) {
					const bool limited = lower[axis] <= upper[axis];
					const float spring = a_joint.angularSpringsEnabled ? stiffness[axis] * a_load.stiffnessScale : 0.0f;
					if (spring > 0.0f)
						angle[axis] = current[axis] + (equilibrium[axis] + torqueAxis[axis] / spring - current[axis]) * spring / (spring + slope);
					else if (limited && torqueAxis[axis] != 0.0f)
						angle[axis] = torqueAxis[axis] > 0.0f ? upper[axis] : lower[axis];
					else
						angle[axis] = equilibrium[axis];
					if (limited)
						angle[axis] = std::clamp(angle[axis], lower[axis], upper[axis]);
				}
				settled = { angle[0], angle[1], angle[2] };
			}
			return settled;
		}

		/** @brief The surfaces the hair rests on while it sags: the body under the hair, and any worn mesh that stands in for it. */
		std::vector<TriangleGrid> BuildSupports(const std::vector<SkinnedSurface>& a_surfaces, const std::vector<Transform>& a_driverWorld)
		{
			std::vector<TriangleGrid> supports;
			for (const SkinnedSurface& surface : a_surfaces) {
				if ((surface.deepPush || surface.skin) && !surface.indices.empty())
					supports.emplace_back().Build(PoseSurface(surface, a_driverWorld), surface.indices, kSurfaceCellSize);
			}
			return supports;
		}

		/** @brief How deep inside a support the deepest of a bone's spheres sits, out from the body axis; zero when all are outside. */
		float Immersion(const Transform& a_pose, const std::vector<BoneSphere>& a_spheres, const std::vector<TriangleGrid>& a_supports, const Vec3& a_axisPoint) noexcept
		{
			float deepest = 0.0f;
			for (const BoneSphere& sphere : a_spheres) {
				const Vec3 centre = a_pose.TransformPoint(sphere.centerLocal);
				for (const TriangleGrid& support : a_supports) {
					const float depth = support.RadialDepthInside(centre, kRetargetReach, 0.0f, a_axisPoint);
					if (std::isfinite(depth))
						deepest = std::max(deepest, -depth);
				}
			}
			return deepest;
		}

		struct Sag
		{
			std::vector<Transform> pose;
			float maxMove{};
		};

		/** @brief Sags each joint in turn, holding a bone's sag back where its spheres would sink into a support deeper than they rest already. */
		Sag SagUnderGravity(const SmpRig& a_rig, const std::vector<Transform>& a_restPose, const RigTopology& a_topology, const RetargetLoad& a_load,
			const std::vector<std::vector<BoneSphere>>& a_spheres, const std::vector<TriangleGrid>& a_supports, const Vec3& a_axisPoint)
		{
			Sag sag;
			sag.pose = a_restPose;
			for (const int bone : a_topology.order) {
				const std::size_t index = static_cast<std::size_t>(bone);
				const RigJoint& joint = a_rig.joints[static_cast<std::size_t>(a_topology.jointOfBone[index])];
				const Transform& parentPose = sag.pose[static_cast<std::size_t>(joint.parent)];
				const JointFrames& frames = a_topology.frames[index];
				const Quat jointRotation = JointRotation(parentPose, frames);
				const Vec3 pivot = Pivot(parentPose, frames);
				const Vec3 settled = SettleUnderGravity(a_rig.bones[index], joint, frames, parentPose, a_load);
				const auto poseAt = [&](float a_fraction) { return PoseFromAngles(jointRotation, frames, pivot, settled * a_fraction); };
				float fraction = 1.0f;
				if (!a_supports.empty() && index < a_spheres.size() && !a_spheres[index].empty()) {
					const float resting = Immersion(poseAt(0.0f), a_spheres[index], a_supports, a_axisPoint) + kSupportSlack;
					if (Immersion(poseAt(1.0f), a_spheres[index], a_supports, a_axisPoint) > resting) {
						float clear = 0.0f;
						float sunk = 1.0f;
						for (int step = 0; step < kSupportBisections; ++step) {
							const float middle = 0.5f * (clear + sunk);
							(Immersion(poseAt(middle), a_spheres[index], a_supports, a_axisPoint) > resting ? sunk : clear) = middle;
						}
						fraction = clear;
					}
				}
				sag.pose[index] = poseAt(fraction);
				sag.maxMove = std::max(sag.maxMove, Length(sag.pose[index].translation - a_restPose[index].translation));
			}
			return sag;
		}

		/** @brief Poses the dynamic bones from their kinematic roots with a_angles at every joint, in the authored joint frames. */
		void PoseFromOffsets(const SmpRig& a_rig, const RigTopology& a_topology, const std::vector<Vec3>& a_angles, std::vector<Transform>& a_pose)
		{
			for (const int bone : a_topology.order) {
				const std::size_t index = static_cast<std::size_t>(bone);
				const RigJoint& joint = a_rig.joints[static_cast<std::size_t>(a_topology.jointOfBone[index])];
				const Transform& parentPose = a_pose[static_cast<std::size_t>(joint.parent)];
				const JointFrames& frames = a_topology.frames[index];
				a_pose[index] = PoseFromAngles(JointRotation(parentPose, frames), frames, Pivot(parentPose, frames), a_angles[index]);
			}
		}

		Vec3 AnglesAt(const SmpRig& a_rig, const RigTopology& a_topology, const std::vector<Transform>& a_pose, int a_bone)
		{
			const std::size_t index = static_cast<std::size_t>(a_bone);
			const RigJoint& joint = a_rig.joints[static_cast<std::size_t>(a_topology.jointOfBone[index])];
			return JointAngles(a_pose[static_cast<std::size_t>(joint.parent)], a_pose[index], a_topology.frames[index]);
		}

		/**
		 * @brief Moves the rest so that, once gravity sags it again, the turned axes land at a_target; an axis not turned keeps its authored rest.
		 * @param a_offsets The rest's joint angles in the authored joint frame, refined in place.
		 * @return The pose the rest is predicted to settle at.
		 */
		std::vector<Transform> ChaseAngleTargets(const SmpRig& a_rig, const RigTopology& a_topology, const std::vector<Vec3>& a_target,
			const std::vector<std::array<bool, 3>>& a_turnedAxis, const std::vector<std::vector<BoneSphere>>& a_spheres,
			const std::vector<TriangleGrid>& a_supports, const Vec3& a_axisPoint, const RetargetLoad& a_load,
			std::vector<Vec3>& a_offsets, std::vector<Transform>& a_restPose)
		{
			std::vector<Transform> resettled = a_restPose;
			for (int iteration = 0; iteration <= kSagIterations; ++iteration) {
				PoseFromOffsets(a_rig, a_topology, a_offsets, a_restPose);
				resettled = SagUnderGravity(a_rig, a_restPose, ResolveTopology(a_rig, a_restPose), a_load, a_spheres, a_supports, a_axisPoint).pose;
				if (iteration == kSagIterations)
					break;
				for (const int bone : a_topology.order) {
					const std::size_t index = static_cast<std::size_t>(bone);
					const RigJoint& joint = a_rig.joints[static_cast<std::size_t>(a_topology.jointOfBone[index])];
					const Vec3 landed = AnglesAt(a_rig, a_topology, resettled, bone);
					const float miss[3] = { a_target[index].x - landed.x, a_target[index].y - landed.y, a_target[index].z - landed.z };
					const float lower[3] = { joint.angularLower.x, joint.angularLower.y, joint.angularLower.z };
					const float upper[3] = { joint.angularUpper.x, joint.angularUpper.y, joint.angularUpper.z };
					float* offset[3] = { &a_offsets[index].x, &a_offsets[index].y, &a_offsets[index].z };
					for (int axis = 0; axis < 3; ++axis) {
						if (!a_turnedAxis[index][static_cast<std::size_t>(axis)])
							continue;
						// A landing the limits or a support will not allow is not chased past the swing the sweeps were given.
						const float low = (lower[axis] <= upper[axis] ? lower[axis] : 0.0f) - kRetargetMaxSwing;
						const float high = (lower[axis] <= upper[axis] ? upper[axis] : 0.0f) + kRetargetMaxSwing;
						*offset[axis] = std::clamp(*offset[axis] + miss[axis], low, high);
					}
				}
			}
			return resettled;
		}
	}

	std::vector<Transform> PredictGravitySag(const SmpRig& a_rig, const std::vector<Transform>& a_restPose, const std::vector<std::vector<BoneSphere>>& a_spheres,
		const std::vector<SkinnedSurface>& a_surfaces, const std::vector<Transform>& a_driverWorld, const Vec3& a_axisPoint, const RetargetLoad& a_load)
	{
		if (a_rig.bones.size() != a_restPose.size())
			return a_restPose;
		return SagUnderGravity(a_rig, a_restPose, ResolveTopology(a_rig, a_restPose), a_load, a_spheres, BuildSupports(a_surfaces, a_driverWorld), a_axisPoint).pose;
	}

	RestRetarget DrapeRestOntoSupports(const SmpRig& a_rig, const std::vector<Transform>& a_restPose, const std::vector<std::vector<BoneSphere>>& a_spheres,
		const std::vector<SkinnedSurface>& a_surfaces, const std::vector<Transform>& a_driverWorld, const Vec3& a_axisPoint, const RetargetLoad& a_load)
	{
		RestRetarget result;
		result.restPose = a_restPose;
		result.angleOffsets.assign(a_restPose.size(), Vec3{});
		const std::size_t boneCount = a_rig.bones.size();
		if (boneCount != a_restPose.size() || a_driverWorld.empty())
			return result;

		const RigTopology topology = ResolveTopology(a_rig, a_restPose);
		const std::vector<TriangleGrid> supports = BuildSupports(a_surfaces, a_driverWorld);
		if (supports.empty())
			return result;
		const Sag sag = SagUnderGravity(a_rig, a_restPose, topology, a_load, a_spheres, supports, a_axisPoint);
		result.sagMaxMove = sag.maxMove;
		result.sagPose = sag.pose;

		std::vector<Vec3> sagAngles(boneCount);
		for (const int bone : topology.order)
			sagAngles[static_cast<std::size_t>(bone)] = AnglesAt(a_rig, topology, sag.pose, bone);
		const RetargetLoad limp{ a_load.gravity, a_load.stiffnessScale * kDrapeSpringScale };
		const std::vector<Transform> settled = SagUnderGravity(a_rig, a_restPose, topology, limp, a_spheres, supports, a_axisPoint).pose;

		std::vector<Vec3> target(boneCount);
		std::vector<std::array<bool, 3>> turnedAxis(boneCount, std::array<bool, 3>{});
		for (const int bone : topology.order) {
			const std::size_t index = static_cast<std::size_t>(bone);
			target[index] = AnglesAt(a_rig, topology, settled, bone);
			const float moved[3] = { target[index].x - sagAngles[index].x, target[index].y - sagAngles[index].y, target[index].z - sagAngles[index].z };
			for (int axis = 0; axis < 3; ++axis)
				turnedAxis[index][static_cast<std::size_t>(axis)] = std::fabs(moved[axis]) > kMinimumTurn;
			result.angleOffsets[index] = { turnedAxis[index][0] ? moved[0] : 0.0f, turnedAxis[index][1] ? moved[1] : 0.0f, turnedAxis[index][2] ? moved[2] : 0.0f };
		}
		std::vector<Transform> resettled = ChaseAngleTargets(a_rig, topology, target, turnedAxis, a_spheres, supports, a_axisPoint, a_load, result.angleOffsets, result.restPose);

		for (const int bone : topology.order) {
			const std::size_t index = static_cast<std::size_t>(bone);
			const Vec3& offset = result.angleOffsets[index];
			const float magnitude = std::max({ std::fabs(offset.x), std::fabs(offset.y), std::fabs(offset.z) });
			if (magnitude > kMinimumTurn)
				++result.retargetedJoints;
			result.maxAngle = std::max(result.maxAngle, magnitude);
			result.maxBoneMove = std::max(result.maxBoneMove, Length(result.restPose[index].translation - a_restPose[index].translation));
		}
		if (result.retargetedJoints == 0)
			result.restPose = a_restPose;
		else
			result.sagPose = std::move(resettled);
		return result;
	}
}
