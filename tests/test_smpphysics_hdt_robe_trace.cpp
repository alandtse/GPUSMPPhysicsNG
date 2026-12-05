#include "rigid_trace_loader.h"

#include "smp/ClothTriangles.h"
#include "smp/TriangleGrid.h"

#include <catch2/catch_test_macros.hpp>

#include <limits>

using namespace SmpPhysics;
using namespace SmpPhysics::RigidTrace;

namespace
{
	struct RobeTrace
	{
		json header;
		std::vector<char> bytes;
		std::vector<TraceMesh> meshes;
		std::vector<MeshStepView> steps;

		std::size_t Mesh(const std::string& a_name) const
		{
			for (std::size_t index = 0; index < meshes.size(); ++index) {
				if (meshes[index].name == a_name)
					return index;
			}
			return meshes.size();
		}
	};

	RobeTrace LoadRobeTrace()
	{
		RobeTrace trace;
		trace.header = json::parse(std::ifstream(TraceDirectory() / "robe_walk_slice.json"));
		trace.bytes = ReadFile(TraceDirectory() / "robe_walk_slice.bin");
		trace.meshes = ReadMeshes(trace.header);
		trace.steps = ReadMeshSteps(trace.bytes, trace.header, trace.meshes);
		return trace;
	}

	Vec3 ToVec(const RigidReference::Vec3& a_value) { return { a_value.x, a_value.y, a_value.z }; }

	struct HdtContact
	{
		float depth{};
		bool found{};
	};

	/**
	 * @brief hdtSMP64's sphere-against-triangle test (hdtSkinnedMeshAlgorithm.cpp, the per-vertex against per-triangle check), the
	 *        oracle the recorded contacts are checked against: the deepest face that holds the sphere.
	 */
	HdtContact HdtSphereAgainstTriangles(const Vec3& a_center, float a_radius, const std::vector<Vec3>& a_vertices, const std::vector<float>& a_multipliers,
		const TraceMesh& a_mesh)
	{
		HdtContact best;
		for (std::size_t index = 0; index + 2 < a_mesh.triangles.size(); index += 3) {
			const std::uint32_t i0 = a_mesh.triangles[index];
			const std::uint32_t i1 = a_mesh.triangles[index + 1];
			const std::uint32_t i2 = a_mesh.triangles[index + 2];
			const float multiplier = (a_multipliers[i0] + a_multipliers[i1] + a_multipliers[i2]) / 3.0f;
			float penetration = a_mesh.penetration * multiplier;
			const float margin = a_mesh.margin * multiplier;
			const Vec3 p0 = a_vertices[i0];
			const Vec3 raw = Cross(a_vertices[i1] - p0, a_vertices[i2] - p0);
			const float twiceArea = Length(raw);
			if (twiceArea < std::numeric_limits<float>::epsilon())
				continue;
			Vec3 normal = raw * (1.0f / twiceArea);
			if (penetration < 0.0f) {
				normal = normal * -1.0f;
				penetration = -penetration;
			}
			float distance = Dot(a_center - p0, normal);
			const float reach = a_radius + margin;
			if (penetration >= std::numeric_limits<float>::epsilon()) {
				if (!(distance < reach && distance >= -penetration))
					continue;
			} else {
				if (distance < 0.0f) {
					distance = -distance;
					normal = normal * -1.0f;
				}
				if (!(distance < reach))
					continue;
			}
			const Vec3 projected = a_center - normal * distance;
			const float a = Length(Cross(a_vertices[i1] - projected, a_vertices[i2] - projected));
			const float b = Length(Cross(a_vertices[i2] - projected, p0 - projected));
			const float c = Length(Cross(p0 - projected, a_vertices[i1] - projected));
			if (a + b > twiceArea || b + c > twiceArea || c + a > twiceArea)
				continue;
			const float depth = reach - distance;
			if (depth > best.depth)
				best = { depth, true };
		}
		return best;
	}
}

TEST_CASE("A format 3 hdtSMP64 trace decodes to the end of its file with the robe's collision meshes", "[smpphysics][rigid_trace][hdt_robe]")
{
	const RobeTrace trace = LoadRobeTrace();
	REQUIRE(trace.steps.size() == trace.header["stepsRecorded"].get<std::size_t>());
	const MeshStepView& last = trace.steps.back();
	std::size_t meshBytes = 0;
	for (const TraceMesh& mesh : trace.meshes)
		meshBytes += mesh.vertexCount * kMeshTraceVertexFloats * sizeof(float);
	CHECK(last.meshOffset + meshBytes == trace.bytes.size());

	const std::size_t body = trace.Mesh("RBS Body Col");
	REQUIRE(body < trace.meshes.size());
	CHECK(trace.meshes[body].perTriangle);
	CHECK(trace.meshes[body].triangles.size() % 3 == 0);
	std::vector<float> multipliers;
	const std::vector<RigidReference::Vec3> vertices = MeshVertices(trace.bytes, last, trace.meshes, body, &multipliers);
	REQUIRE(vertices.size() == trace.meshes[body].vertexCount);
	for (std::size_t vertex = 0; vertex < vertices.size(); ++vertex) {
		CHECK(std::isfinite(vertices[vertex].x));
		CHECK(multipliers[vertex] > 0.0f);
	}
}

TEST_CASE("Our body surface holds the robe's spheres where hdtSMP64 does, as deep", "[smpphysics][trianglegrid][hdt_robe]")
{
	const RobeTrace trace = LoadRobeTrace();
	const std::size_t bodyIndex = trace.Mesh("RBS Body Col");
	REQUIRE(bodyIndex < trace.meshes.size());
	const TraceMesh& body = trace.meshes[bodyIndex];

	for (const char* sphereName : { "RBS Flap Col", "RBS Flap A", "RBS Flap B" }) {
		const std::size_t sphereIndex = trace.Mesh(sphereName);
		REQUIRE(sphereIndex < trace.meshes.size());
		const TraceMesh& spheres = trace.meshes[sphereIndex];
		const float radiusScale = spheres.perTriangle ? spheres.vertexMargin : spheres.margin;
		int both = 0, hdtOnly = 0, oursOnly = 0;
		float worstDepth = 0.0f;
		for (const MeshStepView& step : trace.steps) {
			std::vector<float> bodyMultipliers;
			std::vector<Vec3> bodyVertices;
			for (const RigidReference::Vec3& vertex : MeshVertices(trace.bytes, step, trace.meshes, bodyIndex, &bodyMultipliers))
				bodyVertices.push_back(ToVec(vertex));
			float meanMultiplier = 0.0f;
			for (float multiplier : bodyMultipliers)
				meanMultiplier += multiplier;
			meanMultiplier /= static_cast<float>(bodyMultipliers.size());
			TriangleGrid grid;
			grid.Build(bodyVertices, body.triangles, 2.0f);

			std::vector<float> sphereMultipliers;
			const std::vector<RigidReference::Vec3> sphereVertices = MeshVertices(trace.bytes, step, trace.meshes, sphereIndex, &sphereMultipliers);
			for (std::uint32_t vertex : spheres.vertices) {
				const Vec3 center = ToVec(sphereVertices[vertex]);
				const float radius = radiusScale * sphereMultipliers[vertex];
				const HdtContact hdt = HdtSphereAgainstTriangles(center, radius, bodyVertices, bodyMultipliers, body);
				const Contact ours = grid.Query(center, radius + body.margin * meanMultiplier, body.penetration * meanMultiplier, 0.0f);
				if (hdt.found && ours.depth > 0.0f) {
					++both;
					worstDepth = std::max(worstDepth, std::fabs(hdt.depth - ours.depth));
				} else if (hdt.found) {
					++hdtOnly;
				} else if (ours.depth > 0.0f) {
					++oursOnly;
				}
			}
		}
		INFO(sphereName << ": held by both " << both << ", hdtSMP64 only " << hdtOnly << ", ours only " << oursOnly << ", worst depth difference " << worstDepth);
		CHECK(both > 0);
		CHECK(hdtOnly == 0);
		CHECK(oursOnly == 0);
		CHECK(worstDepth < 0.01f);
	}
}

TEST_CASE("Our cloth triangles hold the body's vertices where hdtSMP64 does, as deep", "[smpphysics][cloth_triangles][hdt_robe]")
{
	const RobeTrace trace = LoadRobeTrace();
	const std::size_t bodyIndex = trace.Mesh("RBS Body Col");
	REQUIRE(bodyIndex < trace.meshes.size());
	const TraceMesh& body = trace.meshes[bodyIndex];

	for (const char* clothName : { "RBS Flap A", "RBS Flap B" }) {
		const std::size_t clothIndex = trace.Mesh(clothName);
		REQUIRE(clothIndex < trace.meshes.size());
		const TraceMesh& cloth = trace.meshes[clothIndex];
		REQUIRE(cloth.perTriangle);
		int both = 0, hdtOnly = 0, oursOnly = 0;
		float worstDepth = 0.0f;
		for (const MeshStepView& step : trace.steps) {
			std::vector<float> clothMultipliers;
			std::vector<Vec3> clothVertices;
			for (const RigidReference::Vec3& vertex : MeshVertices(trace.bytes, step, trace.meshes, clothIndex, &clothMultipliers))
				clothVertices.push_back(ToVec(vertex));
			std::vector<float> bodyMultipliers;
			const std::vector<RigidReference::Vec3> bodyVertices = MeshVertices(trace.bytes, step, trace.meshes, bodyIndex, &bodyMultipliers);
			for (std::uint32_t vertex : body.vertices) {
				const Vec3 center = ToVec(bodyVertices[vertex]);
				const float radius = body.vertexMargin * bodyMultipliers[vertex];
				const HdtContact hdt = HdtSphereAgainstTriangles(center, radius, clothVertices, clothMultipliers, cloth);
				float ours = 0.0f;
				for (std::size_t index = 0; index + 2 < cloth.triangles.size(); index += 3) {
					const std::uint32_t i0 = cloth.triangles[index];
					const std::uint32_t i1 = cloth.triangles[index + 1];
					const std::uint32_t i2 = cloth.triangles[index + 2];
					const float multiplier = (clothMultipliers[i0] + clothMultipliers[i1] + clothMultipliers[i2]) / 3.0f;
					const TriangleContact contact = TestVertexAgainstTriangle(center, radius, clothVertices[i0], clothVertices[i1], clothVertices[i2],
						cloth.margin * multiplier, cloth.penetration * multiplier);
					ours = std::max(ours, contact.depth);
				}
				if (hdt.found && ours > 0.0f) {
					++both;
					worstDepth = std::max(worstDepth, std::fabs(hdt.depth - ours));
				} else if (hdt.found) {
					++hdtOnly;
				} else if (ours > 0.0f) {
					++oursOnly;
				}
			}
		}
		INFO(clothName << ": held by both " << both << ", hdtSMP64 only " << hdtOnly << ", ours only " << oursOnly << ", worst depth difference " << worstDepth);
		CHECK(both > 0);
		CHECK(hdtOnly == 0);
		CHECK(oursOnly == 0);
		CHECK(worstDepth < 0.01f);
	}
}
