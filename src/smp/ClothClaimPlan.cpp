// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#include "ClothClaimPlan.h"

#include "ClothSkin.h"
#include "SolverCommon.h"
#include "Utils/StringUtils.h"

#include <algorithm>
#include <cmath>
#include <string_view>
#include <utility>

namespace SmpPhysics
{
	namespace
	{
		bool NameEquals(const std::string& a_left, std::string_view a_right) noexcept
		{
			return Util::IEquals(TrimAscii(a_left), TrimAscii(a_right));
		}

		bool IsDynamicRigBone(const SmpRig& a_rig, std::string_view a_name) noexcept
		{
			const std::string_view name = TrimAscii(a_name);
			return std::ranges::any_of(a_rig.bones, [name](const RigBone& a_bone) {
				return !a_bone.kinematic && Util::IEquals(TrimAscii(a_bone.name), name);
			});
		}

		std::vector<std::string> DerivedPins(const SmpRig& a_rig, const std::vector<std::string>& a_skinBones)
		{
			std::vector<std::string> pins;
			for (const std::string& bone : a_skinBones) {
				if (IsDynamicRigBone(a_rig, bone))
					continue;
				std::string trimmed{ TrimAscii(bone) };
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

	std::vector<ClothPlan> PlanClothMeshes(ClothMode a_mode, const SmpRig& a_rig, const std::vector<std::string>& a_geometryNames,
		const std::vector<std::vector<std::string>>& a_skinBoneNames, const std::vector<std::string>& a_overrides, bool a_cloakClaim)
	{
		std::vector<ClothPlan> plans;
		if (a_mode == ClothMode::Off)
			return plans;
		for (std::size_t geometry = 0; geometry < a_geometryNames.size(); ++geometry) {
			const std::string& geometryName = a_geometryNames[geometry];
			if (TrimAscii(geometryName).empty())
				continue;
			RigClothMesh mesh;
			bool matched = false;
			const auto xml = std::ranges::find_if(a_rig.clothMeshes, [&geometryName](const RigClothMesh& a_mesh) { return NameEquals(geometryName, a_mesh.shape); });
			if (xml != a_rig.clothMeshes.end()) {
				mesh = *xml;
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
		}
		if (a_particleCount > 0) {
			const float particles = static_cast<float>(a_particleCount);
			params.mass = (usable ? totalMass : kClothDefaultMass) / particles;
			if (std::isfinite(a_meshArea) && a_meshArea > 0.0f)
				params.area = a_meshArea / particles;
		}
		return params;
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
		settings.substeps = kClothSubsteps;
		settings.iterations = kClothIterations;
		return settings;
	}
}
