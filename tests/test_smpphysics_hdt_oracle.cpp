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

	/**
	 * @brief The step's contacts against a body the trace left out, which ReadContacts skips: the body's collision bones are not recorded.
	 *        A boundary body, recorded only because a constraint joins it to the cloth, counts as left out.
	 */
	std::vector<RigidReference::World::Contact> ExternalContacts(const std::vector<char>& a_bytes, const StepView& a_step, std::size_t a_contactBytes, const nlohmann::json& a_header)
	{
		const auto outside = [&](std::int32_t a_body) { return a_body < 0 || a_header["bodies"][static_cast<std::size_t>(a_body)].value("boundary", false); };
		std::vector<RigidReference::World::Contact> contacts;
		const char* record = a_bytes.data() + a_step.contactOffset;
		for (std::uint32_t index = 0; index < a_step.contactCount; ++index, record += a_contactBytes) {
			std::int32_t bodies[2];
			std::memcpy(bodies, record, sizeof(bodies));
			if (outside(bodies[0]) == outside(bodies[1]))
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
		constexpr std::string_view renamed{ "hdtSSEPhysics_AutoRename_" };
		const std::size_t at = a_name.find(' ');
		return a_name.starts_with(renamed) && at != std::string_view::npos ? a_name.substr(at + 1) : a_name;
	}

	bool SameBone(std::string_view a_recorded, std::string_view a_skin)
	{
		return a_recorded == a_skin || BoneTail(a_recorded) == BoneTail(a_skin);
	}

	/** @brief Whether a recorded contact is the oracle's cell; hdtSMP64 records the pair in either order. */
	bool Matches(const Contact& a_cell, const RigidReference::World::Contact& a_recorded, bool a_clothIsB)
	{
		const Vec3 point = a_clothIsB ? a_cell.worldA : a_cell.worldB;
		const Vec3 normal = a_clothIsB ? a_cell.normal * -1.0f : a_cell.normal;
		const float dx = point.x - a_recorded.pointOnB.x;
		const float dy = point.y - a_recorded.pointOnB.y;
		const float dz = point.z - a_recorded.pointOnB.z;
		if (dx * dx + dy * dy + dz * dz >= kPositionTolerance * kPositionTolerance)
			return false;
		if (std::fabs(normal.x - a_recorded.normalOnB.x) >= kNormalTolerance || std::fabs(normal.y - a_recorded.normalOnB.y) >= kNormalTolerance || std::fabs(normal.z - a_recorded.normalOnB.z) >= kNormalTolerance)
			return false;
		return std::fabs(a_cell.depth - a_recorded.distance) < kDepthTolerance;
	}
}

/** @brief Checks that every contact the oracle builds between a traced cloth's meshes and one body mesh is one hdtSMP64 recorded. */
static void CheckOracle(std::string_view a_fixture, std::string_view a_bodyName, const std::vector<std::string_view>& a_clothNames)
{
	const std::filesystem::path directory = TraceDirectory();
	std::ifstream stream(directory / (std::string(a_fixture) + ".json"));
	const nlohmann::json header = nlohmann::json::parse(stream);
	const std::vector<char> bytes = ReadFile(directory / (std::string(a_fixture) + ".bin"));
	const std::vector<TraceMesh> meshes = ReadMeshes(header);
	const std::vector<MeshStepView> steps = ReadMeshSteps(bytes, header, meshes);
	const std::size_t contactBytes = ContactStride(header);

	const std::size_t bodyIndex = MeshIndex(meshes, a_bodyName);
	REQUIRE(bodyIndex < meshes.size());

	std::size_t totalMatched = 0;
	for (std::size_t stepIndex = 0; stepIndex < steps.size(); ++stepIndex) {
		const MeshStepView& step = steps[stepIndex];
		const std::vector<RigidReference::World::Contact> recorded = ExternalContacts(bytes, step, contactBytes, header);
		const OracleMesh body = BuildMesh(bytes, step, meshes, bodyIndex);
		std::size_t stepMatched = 0;
		for (const std::string_view flapName : a_clothNames) {
			const std::size_t flapIndex = MeshIndex(meshes, flapName);
			REQUIRE(flapIndex < meshes.size());
			const std::vector<Contact> cells = BodyPair(BuildMesh(bytes, step, meshes, flapIndex), body);
			for (const Contact& cell : cells) {
				bool found = false;
				for (const RigidReference::World::Contact& record : recorded) {
					const auto bodyName = [&](int a_body) { return a_body >= 0 ? header["bodies"][static_cast<std::size_t>(a_body)]["name"].get<std::string>() : std::string{}; };
					const bool clothIsA = SameBone(bodyName(record.bodyA), cell.bone0);
					if (!clothIsA && !SameBone(bodyName(record.bodyB), cell.bone0))
						continue;
					if (Matches(cell, record, !clothIsA)) {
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

TEST_CASE("The oracle rebuilds hdtSMP64's contacts between the robe and the body", "[smpphysics][hdt_oracle]")
{
	CheckOracle("robe_tree_slice", "RBS Body Col", { "RBS Flap A", "RBS Flap B", "RBS Flap Col" });
}

TEST_CASE("The oracle rebuilds hdtSMP64's contacts between the Yue Qingshu skirt and its body", "[smpphysics][hdt_oracle]")
{
	CheckOracle("yqs_stand_slice", "VirtualBody", { "Skirtpart1", "Skirtpart2" });
	CheckOracle("yqs_walk_slice", "VirtualBody", { "Skirtpart1", "Skirtpart2" });
}
