// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#include "ClothClaimPlan.h"

#include "ClothSkin.h"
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

	ClothSettings MakeClothFrameSettings(const Vec3& a_windVelocity, const RigClothMesh& a_mesh)
	{
		ClothSettings settings;
		settings.gravity = { 0.0f, 0.0f, -kClothGravity };
		settings.damping = kClothDamping;
		settings.substeps = kClothSubsteps;
		settings.iterations = kClothIterations;
		if (IsFiniteVector(a_windVelocity) && std::isfinite(a_mesh.wind)) {
			const Vec3 wind = a_windVelocity * (kClothWindGain * a_mesh.wind);
			if (IsFiniteVector(wind)) {
				const float length = Length(wind);
				if (std::isfinite(length))
					settings.wind = length > kClothWindMaxAcceleration ? wind * (kClothWindMaxAcceleration / length) : wind;
			}
		}
		return settings;
	}
}
