// Runs the recorded robe's collision meshes through the real GPU contact pass and compares every merged contact with
// the one hdtSMP64 built for the same trace step: angle, depth ratio and contact position.

#include "contact_gpu_harness.h"
#include "hdt_contact_oracle.h"
#include "rigid_trace_loader.h"
#include "smp/ClothRig.h"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <map>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

using namespace SmpPhysics;
using namespace SmpPhysics::ContactGpuTest;
using namespace SmpPhysics::HdtOracle;
using namespace SmpPhysics::RigidTrace;

namespace
{
	constexpr float kBlendTolerance{ 2.0e-3f };
	constexpr float kMaxAngleDegrees{ 10.0f };
	constexpr float kMinDepthRatio{ 0.8f };
	constexpr float kMaxDepthRatio{ 1.25f };
	constexpr float kMaxPositionDistance{ 2.0f };
	constexpr float kMaxFailedCellFraction{ 0.02f };  ///< hdtSMP64's own contacts shift between runs (docs/PARITY.md), so a few cells may miss a limit; a real regression misses many
	constexpr float kNoiseDepth{ 1.0e-3f };           ///< hdtSMP64 contacts shallower than this are float noise, the allowance the recorded-contact oracle test makes
	constexpr float kRadiansToDegrees{ 57.29577951308232f };
	constexpr std::uint32_t kNoSlot{ 0xFFFFFFFFu };
	constexpr std::size_t kReportedCells{ 10 };

	struct Rig
	{
		std::vector<std::string> names;
		std::map<std::string, std::size_t> index;
		std::vector<bool> dynamic;  ///< kinematic bones are kept only to carry their margin multipliers
	};

	struct MeshGeometry
	{
		const TraceMesh* mesh{};
		std::vector<SkinnedVertex> vertices;
		std::vector<float> multipliers;
	};

	MeshGeometry BuildGeometry(const std::vector<char>& a_bytes, const MeshStepView& a_step, const std::vector<TraceMesh>& a_meshes, std::size_t a_index)
	{
		const TraceMesh& mesh = a_meshes[a_index];
		MeshGeometry geometry;
		geometry.mesh = &mesh;
		std::vector<RigidReference::Vec3> positions = MeshVertices(a_bytes, a_step, a_meshes, a_index, &geometry.multipliers);
		geometry.vertices.resize(mesh.vertexCount);
		for (std::size_t vertex = 0; vertex < mesh.vertexCount; ++vertex) {
			SkinnedVertex& skinned = geometry.vertices[vertex];
			skinned.position = { positions[vertex].x, positions[vertex].y, positions[vertex].z };
			for (std::size_t slot = 0; slot < Util::kSkinInfluences; ++slot) {
				const std::size_t at = vertex * Util::kSkinInfluences + slot;
				if (at < mesh.vertexBones.size())
					skinned.bone[slot] = static_cast<int>(mesh.vertexBones[at]);
				if (at < mesh.vertexWeights.size())
					skinned.weight[slot] = mesh.vertexWeights[at];
			}
		}
		return geometry;
	}

	Rig BuildRig(const std::vector<TraceMesh>& a_meshes, const std::vector<std::size_t>& a_flaps)
	{
		Rig rig;
		for (const std::size_t flap : a_flaps) {
			for (const TraceSkinBone& bone : a_meshes[flap].skinBones) {
				if (rig.index.contains(bone.name))
					continue;
				rig.index.emplace(bone.name, rig.names.size());
				rig.names.push_back(bone.name);
				rig.dynamic.push_back(!bone.kinematic);
			}
		}
		return rig;
	}

	std::vector<int> RigBoneOfSkinBone(const TraceMesh& a_mesh, const Rig& a_rig)
	{
		std::vector<int> mapping(a_mesh.skinBones.size(), -1);
		for (std::size_t bone = 0; bone < a_mesh.skinBones.size(); ++bone) {
			const auto found = a_rig.index.find(a_mesh.skinBones[bone].name);
			if (found != a_rig.index.end())
				mapping[bone] = static_cast<int>(found->second);
		}
		return mapping;
	}

	std::vector<float> Thresholds(const TraceMesh& a_mesh, const std::vector<int>& a_rigOf, std::size_t a_rigBones)
	{
		std::vector<float> thresholds(a_rigBones, 0.0f);
		for (std::size_t bone = 0; bone < a_mesh.skinBones.size(); ++bone)
			if (a_rigOf[bone] >= 0)
				thresholds[static_cast<std::size_t>(a_rigOf[bone])] = a_mesh.skinBones[bone].weightThreshold;
		return thresholds;
	}

	/** @brief Accumulates a normal-equation solve for x, one value per unknown. */
	struct LeastSquares
	{
		explicit LeastSquares(std::size_t a_unknowns) :
			unknowns(a_unknowns), normal(a_unknowns * a_unknowns, 0.0), rhs(a_unknowns, 0.0)
		{
		}

		void AddRow(const std::vector<std::pair<std::size_t, double>>& a_terms, double a_rhs)
		{
			for (const auto& [row, rowWeight] : a_terms) {
				for (const auto& [column, columnWeight] : a_terms)
					normal[row * unknowns + column] += rowWeight * columnWeight;
				rhs[row] += rowWeight * a_rhs;
			}
		}

		[[nodiscard]] std::vector<double> Solve() const
		{
			std::vector<double> matrix = normal;
			std::vector<double> values = rhs;
			double largest = 0.0;
			for (std::size_t index = 0; index < unknowns; ++index)
				largest = std::max(largest, std::fabs(matrix[index * unknowns + index]));
			const double ridge = 1.0e-9 * (1.0 + largest);
			for (std::size_t index = 0; index < unknowns; ++index)
				matrix[index * unknowns + index] += ridge;

			for (std::size_t column = 0; column < unknowns; ++column) {
				std::size_t pivot = column;
				for (std::size_t row = column + 1; row < unknowns; ++row)
					if (std::fabs(matrix[row * unknowns + column]) > std::fabs(matrix[pivot * unknowns + column]))
						pivot = row;
				if (pivot != column) {
					for (std::size_t entry = 0; entry < unknowns; ++entry)
						std::swap(matrix[column * unknowns + entry], matrix[pivot * unknowns + entry]);
					std::swap(values[column], values[pivot]);
				}
				const double diagonal = matrix[column * unknowns + column];
				if (std::fabs(diagonal) < 1.0e-14)
					continue;
				for (std::size_t entry = 0; entry < unknowns; ++entry)
					matrix[column * unknowns + entry] /= diagonal;
				values[column] /= diagonal;
				for (std::size_t row = 0; row < unknowns; ++row) {
					if (row == column)
						continue;
					const double factor = matrix[row * unknowns + column];
					if (factor == 0.0)
						continue;
					for (std::size_t entry = 0; entry < unknowns; ++entry)
						matrix[row * unknowns + entry] -= factor * matrix[column * unknowns + entry];
					values[row] -= factor * values[column];
				}
			}
			return values;
		}

		std::size_t unknowns;
		std::vector<double> normal;
		std::vector<double> rhs;
	};

	/** @brief The per-rig-bone margin multipliers that reproduce the mesh's traced per-vertex multipliers. */
	std::vector<float> SolveRigMultipliers(const MeshGeometry& a_geometry, const std::vector<int>& a_rigOf, std::size_t a_rigBones)
	{
		LeastSquares solve(a_rigBones);
		for (std::size_t vertex = 0; vertex < a_geometry.vertices.size(); ++vertex) {
			const SkinnedVertex& skinned = a_geometry.vertices[vertex];
			double total = 0.0;
			for (std::size_t slot = 0; slot < Util::kSkinInfluences; ++slot)
				if (skinned.weight[slot] > 0.0f)
					total += skinned.weight[slot];
			if (!(total > 0.0))
				continue;
			std::vector<std::pair<std::size_t, double>> terms;
			double fixed = 0.0;
			for (std::size_t slot = 0; slot < Util::kSkinInfluences; ++slot) {
				if (!(skinned.weight[slot] > 0.0f))
					continue;
				const int bone = skinned.bone[slot];
				const int rigBone = bone >= 0 && static_cast<std::size_t>(bone) < a_rigOf.size() ? a_rigOf[static_cast<std::size_t>(bone)] : -1;
				if (rigBone >= 0)
					terms.emplace_back(static_cast<std::size_t>(rigBone), skinned.weight[slot] / total);
				else
					fixed += skinned.weight[slot] / total;
			}
			solve.AddRow(terms, a_geometry.multipliers[vertex] - fixed);
		}

		const std::vector<double> values = solve.Solve();
		std::vector<float> multipliers(a_rigBones, 1.0f);
		std::vector<bool> used(a_rigBones, false);
		for (const int rigBone : a_rigOf)
			if (rigBone >= 0)
				used[static_cast<std::size_t>(rigBone)] = true;
		for (std::size_t bone = 0; bone < a_rigBones; ++bone)
			if (used[bone])
				multipliers[bone] = static_cast<float>(values[bone]);

		float worst = 0.0f;
		for (std::size_t vertex = 0; vertex < a_geometry.vertices.size(); ++vertex) {
			const SkinnedVertex& skinned = a_geometry.vertices[vertex];
			double sum = 0.0;
			double total = 0.0;
			for (std::size_t slot = 0; slot < Util::kSkinInfluences; ++slot) {
				const float weight = skinned.weight[slot];
				if (!(weight > 0.0f))
					continue;
				const int bone = skinned.bone[slot];
				const int rigBone = bone >= 0 && static_cast<std::size_t>(bone) < a_rigOf.size() ? a_rigOf[static_cast<std::size_t>(bone)] : -1;
				sum += static_cast<double>(weight) * (rigBone >= 0 ? multipliers[static_cast<std::size_t>(rigBone)] : 1.0f);
				total += weight;
			}
			if (!(total > 0.0))
				continue;
			worst = std::max(worst, std::fabs(static_cast<float>(sum / total) - a_geometry.multipliers[vertex]));
		}
		INFO("worst margin-multiplier blend error " << worst);
		REQUIRE(worst < kBlendTolerance);
		return multipliers;
	}

	/** @brief The per-skin-bone margin multipliers that reproduce the body mesh's traced per-vertex multipliers. */
	std::vector<float> SolveSkinMultipliers(const MeshGeometry& a_geometry, std::size_t a_skinBones)
	{
		std::vector<int> identity(a_skinBones);
		for (std::size_t bone = 0; bone < a_skinBones; ++bone)
			identity[bone] = static_cast<int>(bone);
		return SolveRigMultipliers(a_geometry, identity, a_skinBones);
	}

	std::vector<std::uint16_t> ToUint16(const std::vector<std::uint32_t>& a_indices)
	{
		std::vector<std::uint16_t> indices;
		indices.reserve(a_indices.size());
		for (const std::uint32_t index : a_indices)
			indices.push_back(static_cast<std::uint16_t>(index));
		return indices;
	}

	struct SceneInputs
	{
		Scene scene;
		std::vector<std::vector<BoneSphere>> spheres;
	};

	SceneInputs BuildScene(const std::vector<MeshGeometry>& a_flaps, const std::vector<std::vector<int>>& a_rigOf, const std::vector<std::vector<float>>& a_multipliers,
		const std::vector<std::vector<float>>& a_thresholds, const Rig& a_rig, const MeshGeometry& a_body)
	{
		const std::size_t rigBones = a_rig.names.size();
		SceneInputs inputs;
		inputs.spheres.resize(rigBones);
		const std::vector<Transform> identity(rigBones);
		const std::vector<bool>& dynamic = a_rig.dynamic;

		for (std::size_t flap = 0; flap < a_flaps.size(); ++flap) {
			const TraceMesh& mesh = *a_flaps[flap].mesh;
			std::vector<std::uint16_t> triangles;
			ClothMesh clothMesh;
			clothMesh.name = mesh.name;
			clothMesh.vertices = &a_flaps[flap].vertices;
			if (mesh.perTriangle) {
				triangles = ToUint16(mesh.triangles);
				clothMesh.triangles = &triangles;
			}
			clothMesh.rigBoneOfSkinBone = &a_rigOf[flap];
			const std::vector<Transform> skinToBone(mesh.skinBones.size());
			clothMesh.skinToBone = &skinToBone;
			clothMesh.dynamicBone = &dynamic;
			clothMesh.marginMultiplier = &a_multipliers[flap];
			clothMesh.weightThreshold = &a_thresholds[flap];
			clothMesh.margin = mesh.margin;
			clothMesh.penetration = mesh.penetration;
			const bool triangleContacts = AppendClothTriangles(inputs.scene.cloth, clothMesh) > 0;

			std::vector<SkinnedVertex> sources;
			std::vector<VertexBlend> blends;
			ClothMesh sphereMesh = clothMesh;
			if (triangleContacts)
				sphereMesh.triangles = nullptr;
			GatherClothSpheres(sphereMesh, sources, blends);
			std::vector<std::vector<BoneSphere>> reduced = ReduceHairSpheres(sources, identity, dynamic, mesh.margin, a_multipliers[flap], blends);
			for (std::size_t bone = 0; bone < reduced.size(); ++bone) {
				for (BoneSphere& sphere : reduced[bone]) {
					sphere.triangleContacts = triangleContacts;
					inputs.spheres[bone].push_back(sphere);
				}
			}
		}

		const TraceMesh& bodyMesh = *a_body.mesh;
		const std::size_t bodyBones = bodyMesh.skinBones.size();
		SkinnedSurface surface;
		surface.name = bodyMesh.name;
		surface.vertices = a_body.vertices;
		surface.margin = bodyMesh.margin;
		surface.contactPenetration = bodyMesh.penetration;
		surface.skinToBone.assign(bodyBones, Transform{});
		surface.skinScale.assign(bodyBones, 1.0f);
		surface.boneDriver.resize(bodyBones);
		surface.boneThreshold.resize(bodyBones);
		for (std::size_t bone = 0; bone < bodyBones; ++bone) {
			surface.boneDriver[bone] = static_cast<int>(bone);
			surface.boneThreshold[bone] = bodyMesh.skinBones[bone].weightThreshold;
		}
		const std::vector<float> bodyMultipliers = SolveSkinMultipliers(a_body, bodyBones);
		surface.indices = KeepWeightedTriangles(surface.vertices, bodyMesh.triangles, surface.boneThreshold);
		REQUIRE(!surface.indices.empty());
		const float scale = MeanMarginMultiplier(surface.vertices, surface.indices, bodyMultipliers);
		surface.margin *= scale;
		surface.contactPenetration *= scale;
		surface.deepPush = HoldsDeepSpheres(a_flaps.size(), true, bodyMesh.penetration);
		surface.perVertex = false;
		surface.vertexCollision = PairsVertices(true, false, false);

		inputs.scene.spheres = std::move(inputs.spheres);
		inputs.scene.boneWorld.assign(rigBones, Transform{});
		inputs.scene.surfaces.push_back(std::move(surface));
		inputs.scene.contactSkin = SmpPhysics::kContactSkin;
		inputs.scene.driverCount = static_cast<std::uint32_t>(bodyBones);
		inputs.scene.bodyBones = true;
		inputs.scene.surfacePrepKeys = true;
		inputs.scene.boneTrees.assign(rigBones, 0u);
		return inputs;
	}

	/**
	 * @brief hdtSMP64's contacts of one robe bone against one body bone, one per robe mesh, folded into one as a lane folds hits:
	 *        weighted by each cell's summed squared hit weights, the normal by that times its depth. hdtSMP64 hands its solver each mesh's contact on its own.
	 */
	std::vector<HdtOracle::Contact> CombineAcrossMeshes(const std::vector<HdtOracle::Contact>& a_cells)
	{
		struct Sum
		{
			float weight{};
			Vec3 normal;
			Vec3 position;
		};
		std::map<std::pair<std::string, std::string>, Sum> sums;
		for (const HdtOracle::Contact& cell : a_cells) {
			Sum& sum = sums[{ cell.bone0, cell.bone1 }];
			sum.weight += cell.weight;
			sum.normal = sum.normal + cell.normal * (cell.weight * std::fabs(cell.depth));
			sum.position = sum.position + cell.worldA * cell.weight;
		}
		std::vector<HdtOracle::Contact> combined;
		for (const auto& [bones, sum] : sums) {
			const float length = Length(sum.normal);
			if (!(sum.weight > 0.0f) || !(length > 0.0f))
				continue;
			combined.push_back({ bones.first, bones.second, sum.normal * (1.0f / length), -length / sum.weight, sum.position * (1.0f / sum.weight), {} });
		}
		return combined;
	}

	float Median(std::vector<float> a_values)
	{
		if (a_values.empty())
			return 0.0f;
		std::sort(a_values.begin(), a_values.end());
		const std::size_t middle = a_values.size() / 2;
		return a_values.size() % 2 == 0 ? (a_values[middle - 1] + a_values[middle]) / 2.0f : a_values[middle];
	}

	struct CellMetric
	{
		std::size_t step{};
		std::string bone;
		std::string bodyBone;
		float angle{};
		float ratio{};
		float distance{};
		float severity{};  ///< the largest of the three measures as a fraction of its limit
	};

	/** @brief A bone the GPU pass holds that hdtSMP64 gives no contact at that step. */
	struct ExtraContact
	{
		std::size_t step{};
		std::string bone;
		float depth{};
	};
}

/** @brief Runs a traced cloth's meshes against one body mesh through the GPU contact pass and compares each merged contact with hdtSMP64's. */
static void CompareWithHdt(std::string_view a_fixture, std::string_view a_bodyName, const std::vector<std::string_view>& a_clothNames)
{
	const std::filesystem::path directory = TraceDirectory();
	std::ifstream stream(directory / (std::string(a_fixture) + ".json"));
	REQUIRE(stream.good());
	const nlohmann::json header = nlohmann::json::parse(stream);
	const std::vector<char> bytes = ReadFile(directory / (std::string(a_fixture) + ".bin"));
	const std::vector<TraceMesh> meshes = ReadMeshes(header);
	const std::vector<MeshStepView> steps = ReadMeshSteps(bytes, header, meshes);
	REQUIRE(!steps.empty());

	const std::size_t bodyIndex = MeshIndex(meshes, a_bodyName);
	REQUIRE(bodyIndex < meshes.size());
	std::vector<std::size_t> flapIndices;
	for (const std::string_view name : a_clothNames) {
		flapIndices.push_back(MeshIndex(meshes, name));
		REQUIRE(flapIndices.back() < meshes.size());
	}
	const Rig rig = BuildRig(meshes, flapIndices);
	REQUIRE(!rig.names.empty());

	std::vector<CellMetric> metrics;
	std::vector<ExtraContact> extras;
	std::size_t failedChecks = 0;
	std::size_t failedCells = 0;
	std::size_t totalCells = 0;
	std::size_t matchedCells = 0;

	for (std::size_t stepIndex = 0; stepIndex < steps.size(); ++stepIndex) {
		const MeshStepView& step = steps[stepIndex];
		std::vector<MeshGeometry> flaps;
		std::vector<std::vector<int>> rigOf;
		std::vector<std::vector<float>> multipliers;
		std::vector<std::vector<float>> thresholds;
		for (const std::size_t flap : flapIndices) {
			flaps.push_back(BuildGeometry(bytes, step, meshes, flap));
			rigOf.push_back(RigBoneOfSkinBone(*flaps.back().mesh, rig));
			multipliers.push_back(SolveRigMultipliers(flaps.back(), rigOf.back(), rig.names.size()));
			thresholds.push_back(Thresholds(*flaps.back().mesh, rigOf.back(), rig.names.size()));
		}
		const MeshGeometry body = BuildGeometry(bytes, step, meshes, bodyIndex);

		SceneInputs inputs = BuildScene(flaps, rigOf, multipliers, thresholds, rig, body);
		const std::vector<GpuRig::BoneContact> lanes = RunLanes(inputs.scene, {});

		std::vector<bool> laneBones(rig.names.size(), false);
		for (std::size_t bone = 0; bone < rig.names.size(); ++bone)
			for (std::uint32_t lane = 0; lane < kContactLanes; ++lane) {
				const float depth = lanes[bone * kContactLanes + lane].depth;
				if (depth > 0.0f && depth < kSentinelDepth)
					laneBones[bone] = true;
			}

		const OracleMesh bodyOracle = BuildMesh(bytes, step, meshes, bodyIndex);
		std::vector<bool> cellBones(rig.names.size(), false);
		std::size_t stepCells = 0;
		std::size_t stepMatched = 0;
		std::vector<float> stepAngles;
		std::vector<float> stepRatios;

		std::vector<HdtOracle::Contact> perMesh;
		for (const std::size_t flap : flapIndices) {
			const std::vector<HdtOracle::Contact> cells = BodyPair(BuildMesh(bytes, step, meshes, flap), bodyOracle);
			perMesh.insert(perMesh.end(), cells.begin(), cells.end());
		}
		for (const HdtOracle::Contact& cell : CombineAcrossMeshes(perMesh)) {
			++stepCells;
			const auto bone = rig.index.find(cell.bone0);
			if (bone != rig.index.end())
				cellBones[bone->second] = true;
			const float oracleDepth = std::fabs(cell.depth);
			std::uint32_t bestLane = kContactLanes;
			float bestAlignment = -2.0f;
			if (bone != rig.index.end()) {
				for (std::uint32_t lane = 0; lane < kContactLanes; ++lane) {
					const GpuRig::BoneContact& contact = lanes[bone->second * kContactLanes + lane];
					if (!(contact.depth > 0.0f && contact.depth < kSentinelDepth))
						continue;
					const Vec3 normal{ contact.normal[0], contact.normal[1], contact.normal[2] };
					const float length = Length(normal);
					if (!(length > 0.0f))
						continue;
					const float alignment = Dot(normal * (1.0f / length), cell.normal);
					if (alignment > bestAlignment) {
						bestAlignment = alignment;
						bestLane = lane;
					}
				}
			}
			INFO("step " << stepIndex << " bone " << cell.bone0 << " body bone " << cell.bone1);
			if (bestLane == kContactLanes) {
				failedCells += oracleDepth < kNoiseDepth ? 0u : 1u;
				continue;
			}
			const GpuRig::BoneContact& contact = lanes[bone->second * kContactLanes + bestLane];
			const float angle = std::acos(std::clamp(bestAlignment, -1.0f, 1.0f)) * kRadiansToDegrees;
			const float ratio = contact.depth / oracleDepth;
			const Vec3 position{ contact.position[0], contact.position[1], contact.position[2] };
			const float distance = Length(position - cell.worldA);
			INFO("step " << stepIndex << " bone " << cell.bone0 << " body bone " << cell.bone1 << " angle " << angle
			             << " ratio " << ratio << " distance " << distance);
			const bool angleOk = angle < kMaxAngleDegrees;
			const bool ratioOk = (ratio >= kMinDepthRatio && ratio <= kMaxDepthRatio) || std::fabs(contact.depth - oracleDepth) < kNoiseDepth;
			const bool distanceOk = distance < kMaxPositionDistance;
			failedCells += angleOk && ratioOk && distanceOk ? 0u : 1u;
			failedChecks += (angleOk ? 0u : 1u) + (ratioOk ? 0u : 1u) + (distanceOk ? 0u : 1u);
			++stepMatched;
			stepAngles.push_back(angle);
			stepRatios.push_back(ratio);
			const float severity = std::max({ angle / kMaxAngleDegrees,
				ratio < kMinDepthRatio ? kMinDepthRatio / ratio : ratio / kMaxDepthRatio, distance / kMaxPositionDistance });
			metrics.push_back({ stepIndex, cell.bone0, cell.bone1, angle, ratio, distance, severity });
		}

		std::size_t extra = 0;
		std::size_t missed = 0;
		for (std::size_t bone = 0; bone < rig.names.size(); ++bone) {
			if (laneBones[bone] && !cellBones[bone]) {
				++extra;
				float deepest = 0.0f;
				for (std::uint32_t lane = 0; lane < kContactLanes; ++lane) {
					const float depth = lanes[bone * kContactLanes + lane].depth;
					if (depth > 0.0f && depth < kSentinelDepth)
						deepest = std::max(deepest, depth);
				}
				extras.push_back({ stepIndex, rig.names[bone], deepest });
			}
			if (!laneBones[bone] && cellBones[bone])
				++missed;
		}
		WARN("step " << stepIndex << " cells " << stepCells << " matched " << stepMatched << " missed " << missed << " extra " << extra
		             << " median angle " << Median(stepAngles) << " median ratio " << Median(stepRatios));
		totalCells += stepCells;
		matchedCells += stepMatched;
	}

	std::sort(metrics.begin(), metrics.end(), [](const CellMetric& a_left, const CellMetric& a_right) {
		return a_left.severity > a_right.severity;
	});
	for (std::size_t index = 0; index < kReportedCells && index < metrics.size(); ++index) {
		const CellMetric& metric = metrics[index];
		WARN("worst " << index << " step " << metric.step << " bone " << metric.bone << " body bone " << metric.bodyBone
		              << " angle " << metric.angle << " ratio " << metric.ratio << " distance " << metric.distance);
	}
	std::sort(extras.begin(), extras.end(), [](const ExtraContact& a_left, const ExtraContact& a_right) {
		return a_left.depth > a_right.depth;
	});
	for (std::size_t index = 0; index < kReportedCells && index < extras.size(); ++index)
		WARN("deepest extra " << index << " step " << extras[index].step << " bone " << extras[index].bone << " depth " << extras[index].depth);
	WARN("total cells " << totalCells << " matched " << matchedCells << " failed checks " << failedChecks);
	CHECK(totalCells > 0);
	CHECK(matchedCells > 0);
	INFO("failed cells " << failedCells << " of " << totalCells);
	CHECK(static_cast<float>(failedCells) <= kMaxFailedCellFraction * static_cast<float>(totalCells));
}

TEST_CASE("The GPU contact pass reproduces hdtSMP64's robe contacts", "[smpphysics][robe_gpu]")
{
	CompareWithHdt("robe_tree_slice", "RBS Body Col", { "RBS Flap A", "RBS Flap B", "RBS Flap Col" });
}

TEST_CASE("The GPU contact pass reproduces hdtSMP64's Yue Qingshu skirt contacts standing", "[smpphysics][robe_gpu]")
{
	CompareWithHdt("yqs_stand_slice", "VirtualBody", { "Skirtpart1", "Skirtpart2" });
}

TEST_CASE("The GPU contact pass reproduces hdtSMP64's Yue Qingshu skirt contacts walking", "[smpphysics][robe_gpu]")
{
	CompareWithHdt("yqs_walk_slice", "VirtualBody", { "Skirtpart1", "Skirtpart2" });
}
