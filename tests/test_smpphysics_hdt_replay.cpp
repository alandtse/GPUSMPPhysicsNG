#include "rigid_trace_loader.h"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <string>
#include <vector>

using namespace SmpPhysics;
using namespace SmpPhysics::RigidReference;
using namespace SmpPhysics::RigidTrace;

namespace
{
	constexpr std::size_t kReportedBodies{ 8 };

	struct BodyError
	{
		std::string name;
		float position{};
		float rotation{};
	};

	struct ReplayTrace
	{
		json header;
		std::vector<char> bytes;
		std::vector<MeshStepView> steps;
	};

	ReplayTrace LoadReplay(const std::string& a_name)
	{
		ReplayTrace trace;
		trace.header = json::parse(std::ifstream(TraceDirectory() / (a_name + ".json")));
		trace.bytes = ReadFile(TraceDirectory() / (a_name + ".bin"));
		trace.steps = ReadMeshSteps(trace.bytes, trace.header, ReadMeshes(trace.header));
		return trace;
	}

	/** @brief Steps a_world once with the step's recorded contacts; bodies the trace left out stand in as kinematic points. */
	void StepWithRecordedContacts(World& a_world, const ReplayTrace& a_trace, const MeshStepView& a_step, bool a_contacts)
	{
		const std::size_t stride = ContactStride(a_trace.header);
		if (a_contacts) {
			a_world.contacts = ReadContacts(a_trace.bytes, a_step, stride);
			AppendExternalContacts(a_world, a_trace.bytes, a_step, stride);
		}
		a_world.BeginFrame();
		a_world.Step(a_step.timeStep);
		a_world.EndFrame();
	}

	std::vector<BodyError> PostErrors(const World& a_world, const ReplayTrace& a_trace, const MeshStepView& a_step)
	{
		std::vector<BodyError> errors;
		const float* post = FloatsAt(a_trace.bytes, a_step.postOffset);
		for (std::size_t body = 0; body < a_trace.header["bodies"].size(); ++body) {
			const float* values = post + body * kPostFloats;
			const Body& state = a_world.bodies[body];
			errors.push_back({ a_trace.header["bodies"][body]["name"].get<std::string>(),
				Length(Sub(state.worldTransform.origin, { values[0], values[1], values[2] })),
				AngleBetween(RotationFromBasis(state.worldTransform.basis), { values[3], values[4], values[5], values[6] }) });
		}
		return errors;
	}

	/** @brief The worst position error of each body over every step, each step started from hdtSMP64's recorded pre-step state. */
	std::vector<BodyError> OneStepErrors(const ReplayTrace& a_trace, bool a_contacts)
	{
		const World base = ReadWorld(a_trace.header);
		std::vector<BodyError> worst;
		for (const MeshStepView& step : a_trace.steps) {
			World world = base;
			ApplyPreState(world, FloatsAt(a_trace.bytes, step.preOffset), kMeshTracePreFloats);
			StepWithRecordedContacts(world, a_trace, step, a_contacts);
			const std::vector<BodyError> errors = PostErrors(world, a_trace, step);
			if (worst.empty())
				worst = errors;
			for (std::size_t body = 0; body < errors.size(); ++body) {
				worst[body].position = std::max(worst[body].position, errors[body].position);
				worst[body].rotation = std::max(worst[body].rotation, errors[body].rotation);
			}
		}
		return worst;
	}

	constexpr float kMaxMeanStepError{ 0.15f };

	float MeanPosition(const std::vector<BodyError>& a_errors)
	{
		float sum = 0.0f;
		for (const BodyError& error : a_errors)
			sum += error.position;
		return sum / static_cast<float>(a_errors.size());
	}

	std::string Worst(std::vector<BodyError> a_errors)
	{
		std::ranges::sort(a_errors, [](const BodyError& a_left, const BodyError& a_right) { return a_left.position > a_right.position; });
		std::string text;
		for (std::size_t index = 0; index < kReportedBodies && index < a_errors.size(); ++index)
			text += a_errors[index].name + " " + std::to_string(a_errors[index].position) + "\n";
		return text;
	}
}

TEST_CASE("The reference steps hdtSMP64's recorded cloth as hdtSMP64 does, given its contacts", "[smpphysics][rigid_trace][hdt_replay]")
{
	for (const std::string name : { "yqs_stand_slice", "yqs_walk_slice", "robe_walk_slice" }) {
		const ReplayTrace trace = LoadReplay(name);
		REQUIRE(!trace.steps.empty());
		const std::vector<BodyError> contacted = OneStepErrors(trace, true);
		const std::vector<BodyError> free = OneStepErrors(trace, false);
		INFO(name << " worst bodies with contacts:\n"
		          << Worst(contacted));
		CHECK(MeanPosition(contacted) < kMaxMeanStepError);
		CHECK(MeanPosition(contacted) < MeanPosition(free));
	}
}
