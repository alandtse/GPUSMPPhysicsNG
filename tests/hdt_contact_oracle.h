#pragma once

// hdtSMP64's per-vertex against per-triangle collision, leaf reduction and per-bone merge, rebuilt from a format 3
// trace step: the reference a contact comparison is checked against.

#include "rigid_trace_loader.h"
#include "smp/Math.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace SmpPhysics::HdtOracle
{
	using RigidTrace::MeshStepView;
	using RigidTrace::TraceMesh;
	using RigidTrace::TraceSkinBone;

	inline constexpr float kEpsilon{ 1.1920929e-7f };
	/** @brief hdtSMP64's SkinnedMeshAlgorithm::MaxCollisionCount: results one collision pass keeps. */
	inline constexpr std::size_t kMaxCollisionCount{ 512 };

	/** @brief Which collider list of a mesh a merge reads. */
	enum class Kind
	{
		Vertex,
		Triangle
	};

	/** @brief One collision mesh of a step: its posed vertices, and the header that says how they collide. */
	struct OracleMesh
	{
		const TraceMesh* mesh{};
		std::vector<Vec3> positions;
		std::vector<float> multipliers;
	};

	inline std::array<std::pair<std::uint32_t, float>, 4> VertexBones(const OracleMesh& a_mesh, std::uint32_t a_vertex)
	{
		std::array<std::pair<std::uint32_t, float>, 4> bones{};
		if (a_mesh.mesh->vertexBones.size() < (static_cast<std::size_t>(a_vertex) + 1) * 4)
			return bones;
		for (std::size_t slot = 0; slot < 4; ++slot)
			bones[slot] = { a_mesh.mesh->vertexBones[static_cast<std::size_t>(a_vertex) * 4 + slot], a_mesh.mesh->vertexWeights[static_cast<std::size_t>(a_vertex) * 4 + slot] };
		return bones;
	}

	inline std::size_t MeshIndex(const std::vector<TraceMesh>& a_meshes, std::string_view a_name)
	{
		for (std::size_t index = 0; index < a_meshes.size(); ++index)
			if (a_meshes[index].name == a_name)
				return index;
		return a_meshes.size();
	}

	inline OracleMesh BuildMesh(const std::vector<char>& a_bytes, const MeshStepView& a_step, const std::vector<TraceMesh>& a_meshes, std::size_t a_index)
	{
		OracleMesh mesh;
		mesh.mesh = &a_meshes[a_index];
		for (const RigidReference::Vec3& vertex : MeshVertices(a_bytes, a_step, a_meshes, a_index, &mesh.multipliers))
			mesh.positions.push_back({ vertex.x, vertex.y, vertex.z });
		return mesh;
	}

	inline std::vector<std::pair<std::uint32_t, float>> ColliderBones(const OracleMesh& a_mesh, Kind a_kind, std::uint32_t a_index)
	{
		if (a_kind == Kind::Vertex) {
			const std::array<std::pair<std::uint32_t, float>, 4> bones = VertexBones(a_mesh, a_mesh.mesh->vertices[a_index]);
			return { bones.begin(), bones.end() };
		}
		std::vector<std::pair<std::uint32_t, float>> bones;
		bones.reserve(12);
		for (std::size_t corner = 0; corner < 3; ++corner) {
			const std::array<std::pair<std::uint32_t, float>, 4> slots = VertexBones(a_mesh, a_mesh.mesh->triangles[static_cast<std::size_t>(a_index) * 3 + corner]);
			bones.insert(bones.end(), slots.begin(), slots.end());
		}
		return bones;
	}

	inline float ColliderFlexible(const OracleMesh& a_mesh, Kind a_kind, std::uint32_t a_index)
	{
		const std::vector<float>& flexible = a_mesh.mesh->vertexFlexible;
		if (a_kind == Kind::Vertex)
			return flexible[a_mesh.mesh->vertices[a_index]];
		const std::size_t base = static_cast<std::size_t>(a_index) * 3;
		return (flexible[a_mesh.mesh->triangles[base]] + flexible[a_mesh.mesh->triangles[base + 1]] + flexible[a_mesh.mesh->triangles[base + 2]]) / 3.0f;
	}

	/** @brief The deepest contact of one sphere against one triangle, in hdtSMP64's checkCollide form. */
	struct PointResult
	{
		float depth{};
		Vec3 normOnB;
		Vec3 posA;
		Vec3 posB;
	};

	inline std::optional<PointResult> VertexVsTriangle(const Vec3& a_center, float a_radius, const std::array<Vec3, 3>& a_triangle,
		const std::array<float, 3>& a_multipliers, float a_marginScale, float a_penetrationScale)
	{
		const Vec3& p0 = a_triangle[0];
		const Vec3& p1 = a_triangle[1];
		const Vec3& p2 = a_triangle[2];
		const float mean = (a_multipliers[0] + a_multipliers[1] + a_multipliers[2]) / 3.0f;
		float penetration = a_penetrationScale * mean;
		const float margin = a_marginScale * mean;
		if (-kEpsilon < penetration && penetration < kEpsilon)
			penetration = 0.0f;
		const Vec3 raw = Cross((p1 - p0), (p2 - p0));
		const float length = Length(raw);
		if (length < kEpsilon)
			return std::nullopt;
		Vec3 normal = raw * (1.0f / length);
		if (penetration < 0.0f) {
			normal = normal * -1.0f;
			penetration = -penetration;
		}
		float distance = Dot((a_center - p0), normal);
		const Vec3 projected = a_center - normal * distance;
		const float reach = a_radius + margin;
		bool inside{};
		if (penetration >= kEpsilon) {
			inside = distance < reach && distance >= -penetration;
		} else {
			if (distance < 0.0f) {
				distance = -distance;
				normal = normal * -1.0f;
			}
			inside = distance < reach;
		}
		if (!inside)
			return std::nullopt;
		const float a = Length(Cross((p1 - projected), (p2 - projected)));
		const float b = Length(Cross((p2 - projected), (p0 - projected)));
		const float c = Length(Cross((p0 - projected), (p1 - projected)));
		if (a + b > length || b + c > length || c + a > length)
			return std::nullopt;
		const float depth = distance - reach;
		if (depth >= -kEpsilon)
			return std::nullopt;
		return PointResult{ depth, normal, a_center - normal * a_radius, projected };
	}

	struct ColliderResult
	{
		float depth{};
		Vec3 normOnB;
		Vec3 posA;
		Vec3 posB;
		std::uint32_t vertexIndex{};
		std::uint32_t triangleIndex{};
	};

	struct Group
	{
		std::uint32_t first{};
		std::uint32_t count{};
		bool kinematic{};
	};

	inline Group ReadGroup(const std::vector<std::uint32_t>& a_flat, std::size_t a_index)
	{
		const std::size_t base = a_index * 3;
		return { a_flat[base], a_flat[base + 1], a_flat[base + 2] != 0u };
	}

	/** @brief One processCollision call: a_spheres' per-vertex shapes against a_triangles' per-triangle shape, deepest per leaf pair. */
	inline std::vector<ColliderResult> PassResults(const OracleMesh& a_spheres, const OracleMesh& a_triangles)
	{
		const TraceMesh& sphereMesh = *a_spheres.mesh;
		const TraceMesh& triangleMesh = *a_triangles.mesh;
		const float radiusScale = sphereMesh.perTriangle ? sphereMesh.vertexMargin : sphereMesh.margin;
		std::vector<ColliderResult> results;
		for (std::size_t vertexGroup = 0; vertexGroup < sphereMesh.vertexGroups.size() / 3; ++vertexGroup) {
			const Group sphereLeaf = ReadGroup(sphereMesh.vertexGroups, vertexGroup);
			for (std::size_t triangleGroup = 0; triangleGroup < triangleMesh.triangleGroups.size() / 3; ++triangleGroup) {
				const Group triangleLeaf = ReadGroup(triangleMesh.triangleGroups, triangleGroup);
				if (sphereLeaf.kinematic && triangleLeaf.kinematic)
					continue;
				std::optional<ColliderResult> best;
				for (std::uint32_t offset = 0; offset < sphereLeaf.count; ++offset) {
					const std::uint32_t vertexIndex = sphereLeaf.first + offset;
					if (triangleLeaf.kinematic && ColliderFlexible(a_spheres, Kind::Vertex, vertexIndex) < kEpsilon)
						continue;
					const std::uint32_t posedVertex = sphereMesh.vertices[vertexIndex];
					const Vec3 center = a_spheres.positions[posedVertex];
					const float radius = radiusScale * a_spheres.multipliers[posedVertex];
					for (std::uint32_t triangleOffset = 0; triangleOffset < triangleLeaf.count; ++triangleOffset) {
						const std::uint32_t triangleIndex = triangleLeaf.first + triangleOffset;
						if (sphereLeaf.kinematic && ColliderFlexible(a_triangles, Kind::Triangle, triangleIndex) < kEpsilon)
							continue;
						const std::size_t base = static_cast<std::size_t>(triangleIndex) * 3;
						const std::array<Vec3, 3> triangle{ a_triangles.positions[triangleMesh.triangles[base]],
							a_triangles.positions[triangleMesh.triangles[base + 1]], a_triangles.positions[triangleMesh.triangles[base + 2]] };
						const std::array<float, 3> multipliers{ a_triangles.multipliers[triangleMesh.triangles[base]],
							a_triangles.multipliers[triangleMesh.triangles[base + 1]], a_triangles.multipliers[triangleMesh.triangles[base + 2]] };
						const std::optional<PointResult> point = VertexVsTriangle(center, radius, triangle, multipliers, triangleMesh.margin, triangleMesh.penetration);
						if (point && (!best || best->depth > point->depth))
							best = ColliderResult{ point->depth, point->normOnB, point->posA, point->posB, vertexIndex, triangleIndex };
					}
				}
				if (best)
					results.push_back(*best);
			}
		}
		std::ranges::sort(results, {}, &ColliderResult::depth);
		if (results.size() > kMaxCollisionCount)
			results.resize(kMaxCollisionCount);
		return results;
	}

	struct MergeCell
	{
		float w{};
		Vec3 n;
		Vec3 p0;
		Vec3 p1;
	};

	using Cells = std::map<std::pair<std::uint32_t, std::uint32_t>, MergeCell>;

	/** @brief MergeBuffer::doMerge for a_shape0 against a_shape1; a_swap marks results that came from the triangle-first call. */
	inline void DoMerge(Cells& a_cells, const std::vector<ColliderResult>& a_results, const OracleMesh& a_shape0, Kind a_kind0,
		const OracleMesh& a_shape1, Kind a_kind1, bool a_swap)
	{
		for (const ColliderResult& result : a_results) {
			Vec3 normOnB = result.normOnB;
			Vec3 posA = result.posA;
			Vec3 posB = result.posB;
			std::uint32_t c0{};
			std::uint32_t c1{};
			if (a_swap) {
				normOnB = normOnB * -1.0f;
				std::swap(posA, posB);
				c0 = result.triangleIndex;
				c1 = result.vertexIndex;
			} else {
				c0 = result.vertexIndex;
				c1 = result.triangleIndex;
			}
			if (result.depth >= -kEpsilon)
				break;
			const float flexible = std::max(ColliderFlexible(a_shape0, a_kind0, c0), ColliderFlexible(a_shape1, a_kind1, c1));
			if (flexible < kEpsilon)
				continue;
			const float w = flexible * result.depth;
			const float w2 = w * w;
			const Vec3 scaledNormal = normOnB * (w * w2);
			for (const auto& [bone0, weight0] : ColliderBones(a_shape0, a_kind0, c0)) {
				if (!(weight0 > a_shape0.mesh->skinBones[bone0].weightThreshold))
					continue;
				for (const auto& [bone1, weight1] : ColliderBones(a_shape1, a_kind1, c1)) {
					if (!(weight1 > a_shape1.mesh->skinBones[bone1].weightThreshold))
						continue;
					if (a_shape0.mesh->skinBones[bone0].kinematic && a_shape1.mesh->skinBones[bone1].kinematic)
						continue;
					MergeCell& cell = a_cells[{ bone0, bone1 }];
					if (cell.w > kEpsilon && Dot(cell.n, scaledNormal) < 0.0f)
						continue;
					cell.w += w2;
					cell.n = cell.n + scaledNormal;
					cell.p0 = cell.p0 + posA * w2;
					cell.p1 = cell.p1 + posB * w2;
				}
			}
		}
	}

	/** @brief One merged contact between two bones, the form hdtSMP64 hands its solver. */
	struct Contact
	{
		std::string bone0;
		std::string bone1;
		Vec3 normal;
		float depth{};
		Vec3 worldA;
		Vec3 worldB;
		float weight{};  ///< the cell's summed squared hit weights, which merging cells across meshes needs
	};

	inline std::vector<Contact> Apply(const Cells& a_cells, const OracleMesh& a_body0, const OracleMesh& a_body1)
	{
		std::vector<Contact> contacts;
		for (const auto& [bones, cell] : a_cells) {
			if (cell.w < kEpsilon)
				continue;
			const TraceSkinBone& bone0 = a_body0.mesh->skinBones[bones.first];
			const TraceSkinBone& bone1 = a_body1.mesh->skinBones[bones.second];
			if ((bone0.kinematic && bone1.kinematic) || bone0.name == bone1.name)
				continue;
			const Vec3 normal = cell.n * (1.0f / cell.w);
			const float length = Length(normal);
			if (length < 1.0e-6f)
				continue;
			contacts.push_back(Contact{ bone0.name, bone1.name, normal * (-1.0f / length), -length,
				cell.p0 * (1.0f / cell.w), cell.p1 * (1.0f / cell.w), cell.w });
		}
		return contacts;
	}

	/** @brief SkinnedMeshAlgorithm::processCollision for two bodies, a_body0 first. */
	inline std::vector<Contact> BodyPair(const OracleMesh& a_body0, const OracleMesh& a_body1)
	{
		Cells cells;
		const bool triangle0 = a_body0.mesh->perTriangle;
		const bool triangle1 = a_body1.mesh->perTriangle;
		if (triangle0 && triangle1) {
			DoMerge(cells, PassResults(a_body1, a_body0), a_body0, Kind::Triangle, a_body1, Kind::Vertex, true);
			DoMerge(cells, PassResults(a_body0, a_body1), a_body0, Kind::Vertex, a_body1, Kind::Triangle, false);
		} else if (triangle0) {
			DoMerge(cells, PassResults(a_body1, a_body0), a_body0, Kind::Triangle, a_body1, Kind::Vertex, true);
		} else if (triangle1) {
			DoMerge(cells, PassResults(a_body0, a_body1), a_body0, Kind::Vertex, a_body1, Kind::Triangle, false);
		}
		return Apply(cells, a_body0, a_body1);
	}
}
