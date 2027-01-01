// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#include "ClothMeshBuild.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace SmpPhysics
{
	namespace
	{
		constexpr std::uint32_t kInvalidParticle = 0xFFFFFFFFu;
		constexpr std::size_t kTriangleCorners = 3;

		struct CellKey
		{
			std::int64_t x{};
			std::int64_t y{};
			std::int64_t z{};

			bool operator==(const CellKey&) const noexcept = default;
		};

		struct CellKeyHash
		{
			[[nodiscard]] static std::uint64_t Mix(std::uint64_t a_value) noexcept
			{
				a_value += 0x9e3779b97f4a7c15ull;
				a_value = (a_value ^ (a_value >> 30)) * 0xbf58476d1ce4e5b9ull;
				a_value = (a_value ^ (a_value >> 27)) * 0x94d049bb133111ebull;
				return a_value ^ (a_value >> 31);
			}

			[[nodiscard]] std::size_t operator()(const CellKey& a_key) const noexcept
			{
				return static_cast<std::size_t>(Mix(static_cast<std::uint64_t>(a_key.x)) ^ (Mix(static_cast<std::uint64_t>(a_key.y)) << 1) ^ (Mix(static_cast<std::uint64_t>(a_key.z)) << 2));
			}
		};

		[[nodiscard]] std::int64_t CellOf(float a_value, float a_cellSize) noexcept
		{
			return static_cast<std::int64_t>(std::floor(static_cast<double>(a_value) / static_cast<double>(a_cellSize)));
		}

		[[nodiscard]] CellKey CellOf(const Vec3& a_position, float a_cellSize) noexcept
		{
			return { CellOf(a_position.x, a_cellSize), CellOf(a_position.y, a_cellSize), CellOf(a_position.z, a_cellSize) };
		}

		[[nodiscard]] std::uint64_t EdgeKey(std::uint32_t a_first, std::uint32_t a_second) noexcept
		{
			if (a_first > a_second)
				std::swap(a_first, a_second);
			return (static_cast<std::uint64_t>(a_first) << 32) | static_cast<std::uint64_t>(a_second);
		}

		struct EdgeUse
		{
			std::uint32_t count{};
			std::uint32_t oppositeFirst{};
			std::uint32_t oppositeSecond{};
		};

		struct QueueEntry
		{
			double distance{};
			std::uint32_t node{};
			std::uint32_t origin{};
		};

		struct QueueLater
		{
			bool operator()(const QueueEntry& a_left, const QueueEntry& a_right) const noexcept
			{
				if (a_left.distance != a_right.distance)
					return a_left.distance > a_right.distance;
				if (a_left.node != a_right.node)
					return a_left.node > a_right.node;
				return a_left.origin > a_right.origin;
			}
		};

		[[nodiscard]] bool ValidateInput(const ClothSourceMesh& a_source, const ClothBuildSettings& a_settings, std::string& a_reason)
		{
			if (a_source.positions.empty()) {
				a_reason = "has no vertices";
				return false;
			}
			if (a_source.triangles.empty()) {
				a_reason = "has no triangles";
				return false;
			}
			if (!a_source.pinWeight.empty() && a_source.pinWeight.size() != a_source.positions.size()) {
				a_reason = "pinWeight size does not match positions";
				return false;
			}
			if (!a_source.windFactor.empty() && a_source.windFactor.size() != a_source.positions.size()) {
				a_reason = "windFactor size does not match positions";
				return false;
			}
			const std::size_t vertexCount = a_source.positions.size();
			for (const std::array<std::uint32_t, kTriangleCorners>& triangle : a_source.triangles) {
				for (const std::uint32_t corner : triangle) {
					if (corner >= vertexCount) {
						a_reason = "triangle index out of range";
						return false;
					}
				}
			}
			if (!std::isfinite(a_settings.inverseMass) || !std::isfinite(a_settings.pinThreshold) || !std::isfinite(a_settings.weldDistance) ||
				!std::isfinite(a_settings.bend) || !std::isfinite(a_settings.stretchLimit) || !std::isfinite(a_settings.wind) || !std::isfinite(a_settings.pinBand)) {
				a_reason = "has a non-finite setting";
				return false;
			}
			if (a_settings.inverseMass <= 0.0f) {
				a_reason = "inverseMass must be positive";
				return false;
			}
			if (a_settings.weldDistance <= 0.0f) {
				a_reason = "weldDistance must be positive";
				return false;
			}
			if (a_settings.stretchLimit < 1.0f) {
				a_reason = "stretchLimit must be at least 1";
				return false;
			}
			if (a_settings.bend < 0.0f || a_settings.bend > 1.0f) {
				a_reason = "bend must be in 0..1";
				return false;
			}
			return true;
		}
	}

	namespace
	{
		/** @brief Numbers the groups of joined particles that a_in accepts; every other particle keeps kInvalidParticle. */
		template <class In>
		std::vector<std::uint32_t> LabelGroups(const std::vector<std::vector<std::pair<std::uint32_t, float>>>& a_adjacency, const In& a_in)
		{
			std::vector<std::uint32_t> group(a_adjacency.size(), kInvalidParticle);
			std::vector<std::uint32_t> stack;
			std::uint32_t next = 0;
			for (std::uint32_t start = 0; start < group.size(); ++start) {
				if (!a_in(start) || group[start] != kInvalidParticle)
					continue;
				group[start] = next;
				stack.push_back(start);
				while (!stack.empty()) {
					const std::uint32_t node = stack.back();
					stack.pop_back();
					for (const std::pair<std::uint32_t, float>& neighbor : a_adjacency[node]) {
						if (a_in(neighbor.first) && group[neighbor.first] == kInvalidParticle) {
							group[neighbor.first] = next;
							stack.push_back(neighbor.first);
						}
					}
				}
				++next;
			}
			return group;
		}

		/**
		 * @brief Frees every pinned particle farther than a_band from the edge of its pinned region that the pinned region shares with the free cloth.
		 * @details A piece with hardly any free particles keeps its pins: its author fixed it to the wearer.
		 */
		void ReleasePinsBelowBand(ClothSolverMesh& a_mesh, const std::vector<std::vector<std::pair<std::uint32_t, float>>>& a_adjacency, float a_band, float a_freeInverseMass)
		{
			const std::size_t count = a_mesh.particles.size();
			std::vector<double> toFree(count, std::numeric_limits<double>::infinity());
			std::priority_queue<std::pair<double, std::uint32_t>, std::vector<std::pair<double, std::uint32_t>>, std::greater<>> queue;
			for (std::uint32_t index = 0; index < count; ++index) {
				if (a_mesh.particles[index].inverseMass > 0.0f) {
					toFree[index] = 0.0;
					queue.push({ 0.0, index });
				}
			}
			while (!queue.empty()) {
				const auto [reach, node] = queue.top();
				queue.pop();
				if (reach != toFree[node])
					continue;
				for (const std::pair<std::uint32_t, float>& neighbor : a_adjacency[node]) {
					const double candidate = reach + static_cast<double>(neighbor.second);
					if (candidate < toFree[neighbor.first]) {
						toFree[neighbor.first] = candidate;
						queue.push({ candidate, neighbor.first });
					}
				}
			}

			const std::vector<std::uint32_t> piece = LabelGroups(a_adjacency, [](std::uint32_t) { return true; });
			const std::vector<std::uint32_t> region = LabelGroups(a_adjacency, [&](std::uint32_t a_index) { return !(a_mesh.particles[a_index].inverseMass > 0.0f); });
			std::vector<std::uint32_t> size(count, 0), freed(count, 0);
			std::vector<double> deepest(count, 0.0);
			for (std::uint32_t index = 0; index < count; ++index) {
				++size[piece[index]];
				if (region[index] == kInvalidParticle)
					++freed[piece[index]];
				else if (std::isfinite(toFree[index]))
					deepest[region[index]] = std::max(deepest[region[index]], toFree[index]);
			}
			for (std::uint32_t index = 0; index < count; ++index) {
				if (static_cast<float>(freed[piece[index]]) < kFixedPieceFreeShare * static_cast<float>(size[piece[index]]))
					continue;
				if (region[index] != kInvalidParticle && std::isfinite(toFree[index]) && toFree[index] < deepest[region[index]] - static_cast<double>(a_band))
					a_mesh.particles[index].inverseMass = a_freeInverseMass;
			}
		}
	}

	ClothBuild BuildClothSolverMesh(const ClothSourceMesh& a_source, const ClothBuildSettings& a_settings)
	{
		ClothBuild result;
		result.vertexToParticle.assign(a_source.positions.size(), kInvalidParticle);
		if (!ValidateInput(a_source, a_settings, result.reason))
			return result;

		std::vector<float> windSum;
		std::vector<float> maxPin;
		std::vector<std::uint32_t> memberCount;
		std::unordered_map<CellKey, std::uint32_t, CellKeyHash> cellToParticle;
		cellToParticle.reserve(a_source.positions.size());
		for (std::size_t vertex = 0; vertex < a_source.positions.size(); ++vertex) {
			const Vec3& position = a_source.positions[vertex];
			if (!IsFiniteVector(position))
				continue;
			const CellKey key = CellOf(position, a_settings.weldDistance);
			std::uint32_t particle = kInvalidParticle;
			const auto found = cellToParticle.find(key);
			if (found == cellToParticle.end()) {
				if (result.mesh.particles.size() >= kMaxClothParticles) {
					result.reason = "more than kMaxClothParticles particles after welding";
					return result;
				}
				particle = static_cast<std::uint32_t>(result.mesh.particles.size());
				cellToParticle.emplace(key, particle);
				ClothParticle clothParticle;
				clothParticle.position = position;
				clothParticle.previous = position;
				clothParticle.inverseMass = a_settings.inverseMass;
				result.mesh.particles.push_back(clothParticle);
				windSum.push_back(0.0f);
				maxPin.push_back(0.0f);
				memberCount.push_back(0u);
			} else {
				particle = found->second;
			}
			result.vertexToParticle[vertex] = particle;
			const float factor = a_source.windFactor.empty() ? 1.0f : a_source.windFactor[vertex];
			windSum[particle] += factor;
			++memberCount[particle];
			const float weight = a_source.pinWeight.empty() ? 0.0f : a_source.pinWeight[vertex];
			if (weight > maxPin[particle])
				maxPin[particle] = weight;
		}

		std::size_t pinnedCount = 0;
		for (std::size_t particle = 0; particle < result.mesh.particles.size(); ++particle) {
			ClothParticle& clothParticle = result.mesh.particles[particle];
			clothParticle.windFactor = windSum[particle] / static_cast<float>(memberCount[particle]) * a_settings.wind;
			if (maxPin[particle] >= a_settings.pinThreshold) {
				clothParticle.inverseMass = 0.0f;
				++pinnedCount;
			} else {
				clothParticle.inverseMass = a_settings.inverseMass;
			}
		}
		if (pinnedCount == 0) {
			result.reason = "no particle is pinned";
			return result;
		}

		std::unordered_set<std::uint64_t> joined;
		std::unordered_map<std::uint64_t, EdgeUse> edgeUses;
		for (const std::array<std::uint32_t, kTriangleCorners>& triangle : a_source.triangles) {
			const std::uint32_t corners[kTriangleCorners] = { result.vertexToParticle[triangle[0]], result.vertexToParticle[triangle[1]], result.vertexToParticle[triangle[2]] };
			if (corners[0] == kInvalidParticle || corners[1] == kInvalidParticle || corners[2] == kInvalidParticle) {
				++result.skippedTriangles;
				continue;
			}
			if (corners[0] == corners[1] || corners[1] == corners[2] || corners[2] == corners[0]) {
				++result.skippedTriangles;
				continue;
			}
			const Vec3& firstPosition = result.mesh.particles[corners[0]].position;
			const Vec3& secondPosition = result.mesh.particles[corners[1]].position;
			const Vec3& thirdPosition = result.mesh.particles[corners[2]].position;
			if (!IsFiniteVector(firstPosition) || !IsFiniteVector(secondPosition) || !IsFiniteVector(thirdPosition)) {
				++result.skippedTriangles;
				continue;
			}
			const Vec3 area = Cross(secondPosition - firstPosition, thirdPosition - firstPosition);
			const float twiceArea = Length(area);
			if (!IsFiniteVector(area) || !std::isfinite(twiceArea) || !(twiceArea > kMinimumTriangleArea)) {
				++result.skippedTriangles;
				continue;
			}
			result.mesh.triangles.push_back({ corners[0], corners[1], corners[2] });
			for (std::size_t side = 0; side < kTriangleCorners; ++side) {
				const std::uint32_t first = corners[side];
				const std::uint32_t second = corners[(side + 1) % kTriangleCorners];
				const std::uint32_t opposite = corners[(side + 2) % kTriangleCorners];
				const std::uint64_t key = EdgeKey(first, second);
				if (joined.find(key) == joined.end()) {
					joined.insert(key);
					const std::uint32_t low = std::min(first, second);
					const std::uint32_t high = std::max(first, second);
					const float restLength = Length(result.mesh.particles[high].position - result.mesh.particles[low].position);
					result.mesh.edges.push_back({ low, high, restLength, 0.0f });
				}
				EdgeUse& use = edgeUses[key];
				++use.count;
				if (use.count == 1)
					use.oppositeFirst = opposite;
				else if (use.count == 2)
					use.oppositeSecond = opposite;
			}
		}

		const std::size_t structuralEdgeCount = result.mesh.edges.size();
		const float bendCompliance = (1.0f - a_settings.bend) * kMaxBendCompliance;
		std::vector<std::uint64_t> sharedEdges;
		for (const std::pair<const std::uint64_t, EdgeUse>& entry : edgeUses) {
			if (entry.second.count == 2)
				sharedEdges.push_back(entry.first);
		}
		std::sort(sharedEdges.begin(), sharedEdges.end());
		for (const std::uint64_t key : sharedEdges) {
			const EdgeUse& use = edgeUses[key];
			if (use.oppositeFirst == use.oppositeSecond)
				continue;
			const std::uint64_t bendKey = EdgeKey(use.oppositeFirst, use.oppositeSecond);
			if (joined.find(bendKey) != joined.end())
				continue;
			joined.insert(bendKey);
			const std::uint32_t low = std::min(use.oppositeFirst, use.oppositeSecond);
			const std::uint32_t high = std::max(use.oppositeFirst, use.oppositeSecond);
			const float restLength = Length(result.mesh.particles[high].position - result.mesh.particles[low].position);
			result.mesh.edges.push_back({ low, high, restLength, bendCompliance });
		}

		const std::size_t particleCount = result.mesh.particles.size();
		std::vector<std::vector<std::pair<std::uint32_t, float>>> adjacency(particleCount);
		for (std::size_t index = 0; index < structuralEdgeCount; ++index) {
			const ClothEdge& edge = result.mesh.edges[index];
			adjacency[edge.a].push_back({ edge.b, edge.restLength });
			adjacency[edge.b].push_back({ edge.a, edge.restLength });
		}
		if (a_settings.pinBand > 0.0f)
			ReleasePinsBelowBand(result.mesh, adjacency, a_settings.pinBand, a_settings.inverseMass);
		std::vector<double> distance(particleCount, std::numeric_limits<double>::infinity());
		std::vector<std::uint32_t> origin(particleCount, kInvalidParticle);
		std::priority_queue<QueueEntry, std::vector<QueueEntry>, QueueLater> queue;
		for (std::uint32_t index = 0; index < particleCount; ++index) {
			if (result.mesh.particles[index].inverseMass > 0.0f)
				continue;
			distance[index] = 0.0;
			origin[index] = index;
			queue.push({ 0.0, index, index });
		}
		while (!queue.empty()) {
			const QueueEntry entry = queue.top();
			queue.pop();
			if (entry.distance != distance[entry.node] || entry.origin != origin[entry.node])
				continue;
			for (const std::pair<std::uint32_t, float>& neighbor : adjacency[entry.node]) {
				const double candidate = entry.distance + static_cast<double>(neighbor.second);
				if (candidate < distance[neighbor.first]) {
					distance[neighbor.first] = candidate;
					origin[neighbor.first] = entry.origin;
					queue.push({ candidate, neighbor.first, entry.origin });
				}
			}
		}
		for (std::uint32_t index = 0; index < particleCount; ++index) {
			if (!(result.mesh.particles[index].inverseMass > 0.0f))
				continue;
			if (origin[index] == kInvalidParticle || !std::isfinite(distance[index]))
				continue;
			const float maxLength = static_cast<float>(distance[index] * static_cast<double>(a_settings.stretchLimit));
			result.mesh.tethers.push_back({ index, origin[index], maxLength });
		}

		result.ok = true;
		return result;
	}
}
