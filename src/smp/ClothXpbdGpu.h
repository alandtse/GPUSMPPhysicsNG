// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "ClothXpbd.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace SmpPhysics::ClothGpu
{
	// Record layouts mirror shaders/SmpPhysics/ClothXpbdCS.hlsl; keep the two in step.

	inline constexpr std::uint32_t kClothGroupThreads = 256u;
	/** @brief Most particles of a cloth whose positions fit the solve's group memory; mirrors ClothXpbdCS.hlsl. */
	inline constexpr std::uint32_t kClothLocalParticles = 1408u;

	struct Particle
	{
		float position[3];
		float inverseMass;
		float previous[3];
		float windFactor;
		float velocity[3];
		std::uint32_t exemptMask;
	};

	struct Edge
	{
		std::uint32_t a;
		std::uint32_t b;
		float restLength;
		float compliance;
	};

	struct Tether
	{
		std::uint32_t particle;
		std::uint32_t anchor;
		float maxLength;
		float padding;
	};

	struct Pin
	{
		std::uint32_t index;
		float target[3];
		float radius;    ///< Zero for a hard pin; positive for a free particle held within this radius of its target.
		float start[3];  ///< Where the target of a held particle is as the frame begins; a hard pin starts from its particle.
	};

	struct Batch
	{
		std::uint32_t offset;
		std::uint32_t count;
	};

	struct Params
	{
		float gravity[3];
		float dtSub;
		float wind[3];
		float dampingFactor;
		std::uint32_t particleCount;
		std::uint32_t edgeCount;
		std::uint32_t batchOffset;
		std::uint32_t batchCount;
		std::uint32_t tetherCount;
		float particleRadius;
		std::uint32_t batchLength;
		std::uint32_t substeps;
		std::uint32_t iterations;
		std::uint32_t edgeBatchCount;
		std::uint32_t tetherBatchCount;
		std::uint32_t pinCount;
		float windTime;
		float windFactor;
		float windArea;
		float windMass;
	};

	struct alignas(16) ClothClaimRecord
	{
		std::uint32_t particleOffset{};
		std::uint32_t particleCount{};
		std::uint32_t edgeOffset{};
		std::uint32_t edgeCount{};
		std::uint32_t batchEdgesOffset{};
		std::uint32_t batchLength{};
		std::uint32_t tetherOffset{};
		std::uint32_t tetherCount{};
		std::uint32_t batchTableOffset{};
		std::uint32_t edgeBatchCount{};
		std::uint32_t tetherBatchCount{};
		std::uint32_t pinOffset{};
		std::uint32_t pinCount{};
		std::uint32_t treeSlot{};
		std::uint32_t worldNodeCount{};
		std::uint32_t substeps{};
		std::uint32_t iterations{};
		std::uint32_t swingCount{};  ///< Swing entries stored after the pins.
		std::uint32_t aeroOffset{};  ///< Start of the air-pressure block, in batchEdges relative to batchEdgesOffset.
		std::uint32_t triangleCount{};
		float gravity[4]{};  ///< xyz gravity, w dtSub
		float wind[4]{};     ///< xyz wind, w dampingFactor
		float radius[4]{};   ///< x particleRadius, y world penetration, z airDrag, w frameInheritance
		float body[4]{};     ///< x windTime, y windFactor, z area, w mass
		float lift[4]{};     ///< xyz translation of every particle this frame, w the spine's place along cross(up, rest)
		float rest[4]{};     ///< xyz ClothFacing::rest, w the spine's place along it
	};

	static_assert(sizeof(Particle) == 48);
	static_assert(sizeof(Edge) == 16);
	static_assert(sizeof(Tether) == 16);
	static_assert(sizeof(Pin) == 32);
	static_assert(sizeof(Batch) == 8);
	static_assert(sizeof(Params) == 96);
	static_assert(sizeof(ClothClaimRecord) == 176);
	static_assert(alignof(ClothClaimRecord) == 16);

	/** @brief A mesh packed for the kernels: edges and tethers stored batch by batch, so a batch slot is the record's own index (batchEdges lists those indices; tethers follow the edges), with each batch's first slot and length. */
	struct Packed
	{
		std::vector<Particle> particles;
		std::vector<Edge> edges;
		std::vector<Tether> tethers;
		std::vector<std::uint32_t> batchEdges;
		std::vector<std::uint32_t> batchOffsets;
		std::vector<std::uint32_t> batchCounts;
		std::vector<std::uint32_t> tetherBatchOffsets;
		std::vector<std::uint32_t> tetherBatchCounts;
		std::uint32_t aeroOffset{};  ///< Start of the air-pressure block in batchEdges: each triangle's corners, then per-particle offsets into the incident triangle list, then that list.
		std::uint32_t triangleCount{};
	};

	inline Packed Pack(const ClothSolverMesh& a_mesh)
	{
		Packed packed;
		packed.particles.reserve(a_mesh.particles.size());
		for (const ClothParticle& source : a_mesh.particles) {
			packed.particles.push_back({ { source.position.x, source.position.y, source.position.z }, source.inverseMass,
				{ source.previous.x, source.previous.y, source.previous.z }, source.windFactor,
				{ source.velocity.x, source.velocity.y, source.velocity.z }, source.exemptMask });
		}
		for (const std::vector<std::uint32_t>& batch : ColorClothEdges(a_mesh)) {
			packed.batchOffsets.push_back(static_cast<std::uint32_t>(packed.batchEdges.size()));
			packed.batchCounts.push_back(static_cast<std::uint32_t>(batch.size()));
			for (const std::uint32_t index : batch) {
				const ClothEdge& source = a_mesh.edges[index];
				packed.batchEdges.push_back(static_cast<std::uint32_t>(packed.edges.size()));
				packed.edges.push_back({ source.a, source.b, source.restLength, source.compliance });
			}
		}
		std::vector<Tether> tethers;
		for (const ClothTether& source : a_mesh.tethers) {
			if (source.particle >= a_mesh.particles.size() || source.anchor >= a_mesh.particles.size())
				continue;
			tethers.push_back({ source.particle, source.anchor, source.maxLength, 0.0f });
		}
		std::vector<std::pair<std::uint32_t, std::uint32_t>> tetherPairs;
		tetherPairs.reserve(tethers.size());
		for (const Tether& tether : tethers)
			tetherPairs.emplace_back(tether.particle, tether.anchor);
		for (const std::vector<std::uint32_t>& batch : ColorClothPairs(a_mesh.particles.size(), tetherPairs, ClothFixedParticles(a_mesh))) {
			packed.tetherBatchOffsets.push_back(static_cast<std::uint32_t>(packed.batchEdges.size()));
			packed.tetherBatchCounts.push_back(static_cast<std::uint32_t>(batch.size()));
			for (const std::uint32_t index : batch) {
				packed.batchEdges.push_back(static_cast<std::uint32_t>(packed.tethers.size()));
				packed.tethers.push_back(tethers[index]);
			}
		}
		packed.aeroOffset = static_cast<std::uint32_t>(packed.batchEdges.size());
		packed.triangleCount = static_cast<std::uint32_t>(a_mesh.triangles.size());
		std::vector<std::uint32_t> incidentStart(a_mesh.particles.size() + 1, 0u);
		for (const std::array<std::uint32_t, 3>& triangle : a_mesh.triangles) {
			for (const std::uint32_t corner : triangle)
				packed.batchEdges.push_back(std::min<std::uint32_t>(corner, static_cast<std::uint32_t>(a_mesh.particles.size()) - 1u));
		}
		for (const std::array<std::uint32_t, 3>& triangle : a_mesh.triangles) {
			for (const std::uint32_t corner : triangle) {
				if (corner < a_mesh.particles.size())
					++incidentStart[corner + 1];
			}
		}
		for (std::size_t particle = 0; particle < a_mesh.particles.size(); ++particle)
			incidentStart[particle + 1] += incidentStart[particle];
		packed.batchEdges.insert(packed.batchEdges.end(), incidentStart.begin(), incidentStart.end());
		std::vector<std::uint32_t> fill(incidentStart.begin(), incidentStart.end() - 1);
		const std::size_t listStart = packed.batchEdges.size();
		packed.batchEdges.resize(listStart + incidentStart.back(), 0u);
		for (std::size_t triangle = 0; triangle < a_mesh.triangles.size(); ++triangle) {
			for (const std::uint32_t corner : a_mesh.triangles[triangle]) {
				if (corner < a_mesh.particles.size())
					packed.batchEdges[listStart + fill[corner]++] = static_cast<std::uint32_t>(triangle);
			}
		}
		return packed;
	}

	inline void Unpack(const std::vector<Particle>& a_particles, ClothSolverMesh& a_mesh)
	{
		const std::size_t count = std::min(a_particles.size(), a_mesh.particles.size());
		for (std::size_t index = 0; index < count; ++index) {
			const Particle& source = a_particles[index];
			ClothParticle& target = a_mesh.particles[index];
			target.position = { source.position[0], source.position[1], source.position[2] };
			target.previous = { source.previous[0], source.previous[1], source.previous[2] };
			target.velocity = { source.velocity[0], source.velocity[1], source.velocity[2] };
			target.exemptMask = source.exemptMask;
		}
	}
}
