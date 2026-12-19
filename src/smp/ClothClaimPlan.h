// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "ClothXpbd.h"
#include "Math.h"
#include "SmpRig.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace SmpPhysics
{
	enum class ClothMode : int
	{
		Off = 0,
		OptIn = 1
	};

	/** @brief The mode a saved setting names; any value but 0 is opt-in, matching the setting's clamp. */
	[[nodiscard]] constexpr ClothMode ClothModeFromSetting(int a_setting) noexcept
	{
		return a_setting == 0 ? ClothMode::Off : ClothMode::OptIn;
	}

	inline constexpr float kClothGravity = 686.5f;
	inline constexpr float kClothWindGain = 1.0f;
	inline constexpr float kClothWindMaxAcceleration = 400.0f;
	inline constexpr float kClothDamping = 0.5f;
	inline constexpr std::uint32_t kClothSubsteps = 4;
	inline constexpr std::uint32_t kClothIterations = 6;

	struct ClothPlan
	{
		std::size_t geometry{};
		RigClothMesh mesh;
	};

	[[nodiscard]] std::vector<ClothPlan> PlanClothMeshes(ClothMode a_mode, const SmpRig& a_rig, const std::vector<std::string>& a_geometryNames,
		const std::vector<std::vector<std::string>>& a_skinBoneNames, const std::vector<std::string>& a_overrides);

	[[nodiscard]] ClothSettings MakeClothFrameSettings(const Vec3& a_windVelocity, const RigClothMesh& a_mesh);
}
