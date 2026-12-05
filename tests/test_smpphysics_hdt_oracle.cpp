// Rebuilds hdtSMP64's contacts between the recorded robe collision meshes and the body mesh from a format 3 trace,
// and checks every merged contact against the one hdtSMP64 recorded for that step.

#include "hdt_contact_oracle.h"
#include "rigid_trace_loader.h"

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <string>
#include <string_view>
#include <vector>

using namespace SmpPhysics;
using namespace SmpPhysics::HdtOracle;
using namespace SmpPhysics::RigidTrace;

namespace
{
	constexpr float kPositionTolerance{ 0.05f };
	constexpr float kNormalTolerance{ 1.0e-3f };
	constexpr float kDepthTolerance{ 1.0e-3f };

	/** @brief The step's contacts against a body the trace left out, which ReadContacts skips: the body's collision bones are not recorded. */
	std::vector<RigidReference::World::Contact> ExternalContacts(const std::vector<char>& a_bytes, const StepView& a_step, std::size_t a_contactBytes)
	{
		std::vector<RigidReference::World::Contact> contacts;
		const char* record = a_bytes.data() + a_step.contactOffset;
		for (std::uint32_t index = 0; index < a_step.contactCount; ++index, record += a_contactBytes) {
			std::int32_t bodies[2];
			std::memcpy(bodies, record, sizeof(bodies));
			if ((bodies[0] < 0) == (bodies[1] < 0))
				continue;
			float values[7];
			std::memcpy(values, record + sizeof(bodies), sizeof(values));
			RigidReference::World::Contact contact;
			contact.bodyA = bodies[0];
			contact.bodyB = bodies[1];
			contact.pointOnB = { values[0], values[1], values[2] };
			contact.normalOnB = { values[3], values[4], values[5] };
			contact.distance = values[6];
			contacts.push_back(contact);
		}
		return contacts;
	}

	std::string_view BoneTail(std::string_view a_name)
	{
		constexpr std::string_view marker{ " RBS " };
		const std::size_t at = a_name.rfind(marker);
		return at == std::string_view::npos ? a_name : a_name.substr(at + marker.size());
	}

	bool SameBone(std::string_view a_recorded, std::string_view a_skin)
	{
		return a_recorded == a_skin || BoneTail(a_recorded) == BoneTail(a_skin);
	}

	bool Matches(const Contact& a_cell, const RigidReference::World::Contact& a_recorded)
	{
		const float dx = a_cell.worldB.x - a_recorded.pointOnB.x;
		const float dy = a_cell.worldB.y - a_recorded.pointOnB.y;
		const float dz = a_cell.worldB.z - a_recorded.pointOnB.z;
		if (dx * dx + dy * dy + dz * dz >= kPositionTolerance * kPositionTolerance)
			return false;
		if (std::fabs(a_cell.normal.x - a_recorded.normalOnB.x) >= kNormalTolerance || std::fabs(a_cell.normal.y - a_recorded.normalOnB.y) >= kNormalTolerance || std::fabs(a_cell.normal.z - a_recorded.normalOnB.z) >= kNormalTolerance)
			return false;
		return std::fabs(a_cell.depth - a_recorded.distance) < kDepthTolerance;
	}

	std::size_t MeshIndex(const std::vector<TraceMesh>& a_meshes, std::string_view a_name)
	{
		for (std::size_t index = 0; index < a_meshes.size(); ++index)
			if (a_meshes[index].name == a_name)
				return index;
		return a_meshes.size();
	}

	OracleMesh BuildMesh(const std::vector<char>& a_bytes, const MeshStepView& a_step, const std::vector<TraceMesh>& a_meshes, std::size_t a_index)
	{
		OracleMesh mesh;
		mesh.mesh = &a_meshes[a_index];
		for (const RigidReference::Vec3& vertex : MeshVertices(a_bytes, a_step, a_meshes, a_index, &mesh.multipliers))
			mesh.positions.push_back({ vertex.x, vertex.y, vertex.z });
		return mesh;
	}
}

TEST_CASE("The oracle rebuilds hdtSMP64's contacts between the robe and the body", "[smpphysics][hdt_oracle]")
{
	const std::filesystem::path directory = TraceDirectory();
	std::ifstream stream(directory / "robe_tree_slice.json");
	const nlohmann::json header = nlohmann::json::parse(stream);
	const std::vector<char> bytes = ReadFile(directory / "robe_tree_slice.bin");
	const std::vector<TraceMesh> meshes = ReadMeshes(header);
	const std::vector<MeshStepView> steps = ReadMeshSteps(bytes, header, meshes);
	const std::size_t contactBytes = ContactStride(header);

	const std::size_t bodyIndex = MeshIndex(meshes, "RBS Body Col");
	REQUIRE(bodyIndex < meshes.size());

	std::size_t totalMatched = 0;
	for (std::size_t stepIndex = 0; stepIndex < steps.size(); ++stepIndex) {
		const MeshStepView& step = steps[stepIndex];
		const std::vector<RigidReference::World::Contact> recorded = ExternalContacts(bytes, step, contactBytes);
		const OracleMesh body = BuildMesh(bytes, step, meshes, bodyIndex);
		std::size_t stepMatched = 0;
		for (const std::string_view flapName : { std::string_view{ "RBS Flap A" }, std::string_view{ "RBS Flap B" }, std::string_view{ "RBS Flap Col" } }) {
			const std::size_t flapIndex = MeshIndex(meshes, flapName);
			REQUIRE(flapIndex < meshes.size());
			const std::vector<Contact> cells = BodyPair(BuildMesh(bytes, step, meshes, flapIndex), body);
			for (const Contact& cell : cells) {
				bool found = false;
				for (const RigidReference::World::Contact& record : recorded) {
					const int robeBody = record.bodyA >= 0 ? record.bodyA : record.bodyB;
					if (!SameBone(header["bodies"][static_cast<std::size_t>(robeBody)]["name"].get<std::string>(), cell.bone0))
						continue;
					if (Matches(cell, record)) {
						found = true;
						break;
					}
				}
				INFO("step " << stepIndex << " flap " << flapName << " bone0 " << cell.bone0 << " bone1 " << cell.bone1 << " depth " << cell.depth);
				REQUIRE(found);
				++stepMatched;
			}
		}
		INFO("step " << stepIndex << " matched " << stepMatched);
		CHECK(stepMatched > 0);
		totalMatched += stepMatched;
	}
	CHECK(totalMatched > 0);
}
