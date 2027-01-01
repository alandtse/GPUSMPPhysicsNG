// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "ClothXpbd.h"

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace SmpPhysics
{
	inline constexpr std::uint32_t kMaxClothParticles = 65536;
	inline constexpr float kMaxBendCompliance = 1.0e-3f;  // compliance of a bend edge at bend = 0
	inline constexpr float kClothPinBand = 12.0f;         // the collar a cloth keeps hard-pinned, in Skyrim units from the pinned region's far edge

	inline constexpr float kFixedPieceFreeShare = 0.1f;  // a loose piece with a smaller share of free particles, such as a hood lying on the back, keeps every pin

	struct ClothSourceMesh
	{
		std::vector<Vec3> positions;                          // one per render vertex, the rest pose
		std::vector<std::array<std::uint32_t, 3>> triangles;  // render vertex indices
		std::vector<float> pinWeight;                         // per render vertex, 0..1; empty means nothing is pinned by weight
		std::vector<float> windFactor;                        // per render vertex; empty means 1
	};

	struct ClothBuildSettings
	{
		float inverseMass{ 1.0f };   // of a free particle
		float pinThreshold{ 0.5f };  // a particle whose largest pinWeight is at least this is pinned (inverseMass 0)
		float weldDistance{ 1.0e-4f };
		float bend{ 0.95f };          // 0..1, 1 is stiffest: bend compliance = (1 - bend) * kMaxBendCompliance
		float stretchLimit{ 1.02f };  // >= 1: a tether's maxLength is its anchor's rest distance times this
		float wind{ 1.0f };           // multiplies windFactor
		float pinBand{ 0.0f };        // > 0: only the pinned particles within this rest distance of a pinned region's far edge from the free cloth stay pinned
	};

	struct ClothBuild
	{
		bool ok{};
		std::string reason;  // set when !ok
		ClothSolverMesh mesh;
		std::vector<std::uint32_t> vertexToParticle;  // per render vertex
		std::uint32_t skippedTriangles{};             // degenerate or non-finite, left out
	};

	[[nodiscard]] ClothBuild BuildClothSolverMesh(const ClothSourceMesh& a_source, const ClothBuildSettings& a_settings);
}
