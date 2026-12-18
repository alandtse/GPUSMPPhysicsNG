// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "Math.h"

#include <cstdint>
#include <vector>

namespace SmpPhysics
{
	struct ClothParticle
	{
		Vec3 position{};
		Vec3 previous{};
		Vec3 velocity{};
		float inverseMass{};
		float windFactor{};
	};

	struct ClothEdge
	{
		std::uint32_t a{};
		std::uint32_t b{};
		float restLength{};
		float compliance{};
	};

	struct ClothTether
	{
		std::uint32_t particle{};
		std::uint32_t anchor{};
		float maxLength{};
	};

	struct ClothSettings
	{
		Vec3 gravity{};
		Vec3 wind{};
		float damping{};
		std::uint32_t substeps{};
		std::uint32_t iterations{};
	};

	enum class ClothSolveMode
	{
		GaussSeidel,
		Jacobi
	};

	struct ClothSolverMesh
	{
		std::vector<ClothParticle> particles;
		std::vector<ClothEdge> edges;
		std::vector<ClothTether> tethers;
	};

	[[nodiscard]] ClothSolverMesh BuildHangingSheet(std::uint32_t a_columns, std::uint32_t a_rows, float a_spacing, float a_inverseMass, float a_tetherSlack);

	void StepCloth(ClothSolverMesh& a_mesh, const ClothSettings& a_settings, float a_dt, ClothSolveMode a_mode);

	[[nodiscard]] float MaxEdgeStrain(const ClothSolverMesh& a_mesh);
}
