// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#include "ClothClaimPlan.h"

#include "ClothSkin.h"
#include "SolverCommon.h"
#include "Utils/StringUtils.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <string_view>
#include <utility>

namespace SmpPhysics
{
	namespace
	{
		bool NameEquals(const std::string& a_left, std::string_view a_right) noexcept
		{
			return Util::IEquals(Util::TrimAscii(a_left), Util::TrimAscii(a_right));
		}

		bool IsDynamicRigBone(const SmpRig& a_rig, std::string_view a_name) noexcept
		{
			const std::string_view name = Util::TrimAscii(a_name);
			return std::ranges::any_of(a_rig.bones, [name](const RigBone& a_bone) {
				return !a_bone.kinematic && Util::IEquals(Util::TrimAscii(a_bone.name), name);
			});
		}

		std::vector<std::string> DerivedPins(const SmpRig& a_rig, const std::vector<std::string>& a_skinBones)
		{
			std::vector<std::string> pins;
			for (const std::string& bone : a_skinBones) {
				if (IsDynamicRigBone(a_rig, bone))
					continue;
				std::string trimmed{ Util::TrimAscii(bone) };
				const bool seen = std::ranges::any_of(pins, [&trimmed](const std::string& a_pin) { return Util::IEquals(a_pin, trimmed); });
				if (!seen)
					pins.push_back(std::move(trimmed));
			}
			return pins;
		}

		bool SkinsToSimulatedAndFixedBones(const SmpRig& a_rig, const std::vector<std::string>& a_skinBones)
		{
			const bool simulated = std::ranges::any_of(a_skinBones, [&a_rig](const std::string& a_bone) { return IsDynamicRigBone(a_rig, a_bone); });
			return simulated && !DerivedPins(a_rig, a_skinBones).empty();
		}
	}

	bool CloakRunsVertexCloth(ClothMode a_mode, const SmpRig& a_rig) noexcept
	{
		return a_mode == ClothMode::AllCloaks || (a_mode == ClothMode::OptIn && !a_rig.clothMeshes.empty());
	}

	std::vector<ClothPlan> PlanClothMeshes(ClothMode a_mode, const SmpRig& a_rig, const std::vector<std::string>& a_geometryNames,
		const std::vector<std::vector<std::string>>& a_skinBoneNames, const std::vector<std::string>& a_overrides, bool a_cloakClaim)
	{
		std::vector<ClothPlan> plans;
		if (a_mode == ClothMode::Off)
			return plans;
		for (std::size_t geometry = 0; geometry < a_geometryNames.size(); ++geometry) {
			const std::string& geometryName = a_geometryNames[geometry];
			if (Util::TrimAscii(geometryName).empty())
				continue;
			RigClothMesh mesh;
			bool matched = false;
			const auto xml = std::ranges::find_if(a_rig.clothMeshes, [&geometryName](const RigClothMesh& a_mesh) { return NameEquals(geometryName, a_mesh.shape); });
			if (xml != a_rig.clothMeshes.end()) {
				mesh = *xml;
				std::erase_if(mesh.pinBones, [&a_rig](const std::string& a_pin) { return IsDynamicRigBone(a_rig, a_pin); });
				matched = true;
			} else if (std::ranges::any_of(a_overrides, [&geometryName](const std::string& a_override) { return NameEquals(geometryName, a_override); })) {
				mesh = RigClothMesh{};
				matched = true;
			} else if (a_mode == ClothMode::AllCloaks && a_cloakClaim && geometry < a_skinBoneNames.size() && SkinsToSimulatedAndFixedBones(a_rig, a_skinBoneNames[geometry])) {
				mesh = RigClothMesh{};
				mesh.shape = geometryName;
				matched = true;
			}
			if (!matched)
				continue;
			if (mesh.pinBones.empty() && geometry < a_skinBoneNames.size())
				mesh.pinBones = DerivedPins(a_rig, a_skinBoneNames[geometry]);
			plans.push_back({ geometry, std::move(mesh) });
		}
		return plans;
	}

	namespace
	{
		float AxisLimit(float a_lower, float a_upper)
		{
			constexpr float kFreeAxisLimit = std::numbers::pi_v<float>;
			if (a_lower > a_upper)
				return kFreeAxisLimit;
			return std::max(std::abs(a_lower), std::abs(a_upper));
		}

		/** @brief The joint limits summed down a strand: each selected bone's joint contributes its widest axis, shared by the strands (selected bones whose parent is not selected). */
		float SwingFromJoints(const SmpRig& a_rig, const std::vector<std::size_t>& a_selected)
		{
			const auto isSelected = [&a_selected](int a_bone) {
				return a_bone >= 0 && std::ranges::find(a_selected, static_cast<std::size_t>(a_bone)) != a_selected.end();
			};
			float total = 0.0f;
			std::size_t strands = 0;
			std::size_t jointed = 0;
			for (const RigJoint& joint : a_rig.joints) {
				if (!isSelected(joint.child))
					continue;
				++jointed;
				if (!isSelected(joint.parent))
					++strands;
				const Vec3& lower = joint.angularLower;
				const Vec3& upper = joint.angularUpper;
				total += std::max({ AxisLimit(lower.x, upper.x), AxisLimit(lower.y, upper.y), AxisLimit(lower.z, upper.z) });
			}
			if (jointed == 0 || strands == 0 || !std::isfinite(total))
				return kClothDefaultSwing;
			return std::max(total / static_cast<float>(strands), kClothMinSwing);
		}
	}

	ClothBodyParams MakeClothBodyParams(const SmpRig& a_rig, const std::vector<std::string>& a_skinBoneNames, float a_meshArea, std::uint32_t a_particleCount)
	{
		std::vector<std::size_t> selected;
		for (std::size_t index = 0; index < a_rig.bones.size(); ++index) {
			const RigBone& bone = a_rig.bones[index];
			if (bone.kinematic)
				continue;
			if (std::ranges::any_of(a_skinBoneNames, [&bone](const std::string& a_name) { return NameEquals(bone.name, a_name); }))
				selected.push_back(index);
		}
		if (selected.empty()) {
			for (std::size_t index = 0; index < a_rig.bones.size(); ++index) {
				if (!a_rig.bones[index].kinematic)
					selected.push_back(index);
			}
		}
		float totalMass = 0.0f;
		for (const std::size_t index : selected)
			totalMass += a_rig.bones[index].mass;
		const bool usable = !selected.empty() && std::isfinite(totalMass) && totalMass > 0.0f;
		ClothBodyParams params;
		if (usable) {
			float dampingSum = 0.0f;
			float gravitySum = 0.0f;
			float windSum = 0.0f;
			for (const std::size_t index : selected) {
				dampingSum += a_rig.bones[index].linearDamping;
				gravitySum += a_rig.bones[index].gravityFactor;
				windSum += a_rig.bones[index].windFactor;
			}
			const float count = static_cast<float>(selected.size());
			params.linearDamping = dampingSum / count;
			params.gravityFactor = gravitySum / count;
			params.windFactor = windSum / count;
			params.swing = SwingFromJoints(a_rig, selected);
		}
		if (a_particleCount > 0) {
			const float particles = static_cast<float>(a_particleCount);
			params.mass = (usable ? totalMass : kClothDefaultMass) / particles;
			if (std::isfinite(a_meshArea) && a_meshArea > 0.0f)
				params.area = a_meshArea / particles;
		}
		return params;
	}

	std::uint32_t ClothSubsteps(float a_deltaTime)
	{
		constexpr float kRounding = 0.05f;
		const float needed = std::ceil(a_deltaTime * kClothSubstepsPerSecond - kRounding);
		return static_cast<std::uint32_t>(std::clamp(needed, static_cast<float>(kClothSubsteps), static_cast<float>(kClothMaxSubsteps)));
	}

	ClothSettings MakeClothFrameSettings(const SolverParams& a_params, const ClothBodyParams& a_body)
	{
		const SolverParams params = SanitizeParams(a_params);
		ClothSettings settings;
		settings.gravity = { 0.0f, 0.0f, -params.gravity * params.gravityScale * a_body.gravityFactor };
		settings.wind = params.wind;
		settings.windTime = params.windTime;
		settings.windFactor = params.windFactor * a_body.windFactor;
		const float damping = a_body.linearDamping * params.dampingScale;
		settings.damping = std::isfinite(damping) ? std::clamp(damping, 0.0f, kClothMaxLinearDamping) : 0.0f;
		settings.area = a_body.area;
		settings.mass = a_body.mass;
		settings.airDrag = kClothAirDrag;
		settings.frameInheritance = kClothFrameInheritance;
		settings.substeps = kClothSubsteps;
		settings.iterations = kClothIterations;
		return settings;
	}
}
