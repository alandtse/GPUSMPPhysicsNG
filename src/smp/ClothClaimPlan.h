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
		OptIn = 1,
		AllCloaks = 2
	};

	/** @brief The mode a saved setting names; a value that names no mode is opt-in. */
	[[nodiscard]] constexpr ClothMode ClothModeFromSetting(int a_setting) noexcept
	{
		if (a_setting == 0)
			return ClothMode::Off;
		return a_setting == 2 ? ClothMode::AllCloaks : ClothMode::OptIn;
	}

	inline constexpr float kClothDamping = 0.5f;
	inline constexpr float kClothDefaultMass = 1.0f;
	inline constexpr float kClothMinSwing = 0.05f;     // a fully rigid rig still lets a particle move this far per unit of tether length
	inline constexpr float kClothDefaultSwing = 0.6f;  // radians a hem may swing along its length when the rig gives no joint limits
	inline constexpr std::uint32_t kClothSubsteps = 4;
	inline constexpr std::uint32_t kClothMaxSubsteps = 12;
	inline constexpr float kClothSubstepsPerSecond = 240.0f;
	inline constexpr std::uint32_t kClothIterations = 4;

	/** @brief How many substeps a frame of a_deltaTime seconds is solved in. A longer substep carries cloth past the thin band in which worn armor pushes it back. */
	[[nodiscard]] std::uint32_t ClothSubsteps(float a_deltaTime);

	struct ClothPlan
	{
		std::size_t geometry{};
		RigClothMesh mesh;
	};

	/** @brief The per-particle body values of a cloth mesh, from the rig bones its skin is weighted to and its mesh. */
	struct ClothBodyParams
	{
		float linearDamping{ kClothDamping };
		float gravityFactor{ 1.0f };
		float windFactor{ 1.0f };
		float mass{};                       ///< The simulated skin bones' combined mass divided by the particle count.
		float area{};                       ///< The mesh surface area divided by the particle count.
		float swing{ kClothDefaultSwing };  ///< Radians a particle may swing from its animated position per unit of tether length: the sum of the joint limits down one strand.
	};

	struct SolverParams;

	/**
	 * @brief Derives the cloth's body values from the simulated rig bones its skin uses, falling back to every simulated bone and then to kClothDamping and kClothDefaultMass.
	 * @param a_meshArea The mesh's surface area; both area and mass are split across a_particleCount particles.
	 */
	[[nodiscard]] ClothBodyParams MakeClothBodyParams(const SmpRig& a_rig, const std::vector<std::string>& a_skinBoneNames, float a_meshArea,
		std::uint32_t a_particleCount);

	/** @brief Whether a cloak's claim runs vertex cloth in this mode: every cloak does, or its file names a cloth mesh. */
	[[nodiscard]] bool CloakRunsVertexCloth(ClothMode a_mode, const SmpRig& a_rig) noexcept;

	/**
	 * @brief The meshes of one claim to simulate as vertex cloth.
	 * @param a_cloakClaim Whether the claim is worn in a cloak slot; AllCloaks also plans each of its meshes skinned to both a simulated and a fixed bone.
	 */
	[[nodiscard]] std::vector<ClothPlan> PlanClothMeshes(ClothMode a_mode, const SmpRig& a_rig, const std::vector<std::string>& a_geometryNames,
		const std::vector<std::vector<std::string>>& a_skinBoneNames, const std::vector<std::string>& a_overrides, bool a_cloakClaim = false);

	[[nodiscard]] ClothSettings MakeClothFrameSettings(const SolverParams& a_params, const ClothBodyParams& a_body);
}
