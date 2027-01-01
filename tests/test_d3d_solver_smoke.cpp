// Smoke test for the D3D11 layer (src/d3d): a hair rig is added to the GPU solver on a WARP device and stepped
// through the rigid path, which proves the shader root, runtime compile, buffer helpers and dispatch wiring.

#include "GpuPassTimer.h"
#include "Utils/D3D.h"
#include "d3d/ContextLock.h"
#include "d3d/GpuSolver.h"
#include "shader_cache_dir.h"
#include "smp/RigidReference.h"
#include "smp/RigidRigBuilder.h"
#include "smp/SmpRig.h"
#include "smp/StrandGrab.h"

#include <catch2/catch_test_macros.hpp>

#include <d3d11.h>
#include <wrl/client.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <deque>
#include <filesystem>
#include <functional>
#include <iostream>
#include <string_view>
#include <thread>

using namespace SmpPhysics;
using Microsoft::WRL::ComPtr;

namespace
{
	constexpr std::string_view kRigXml = R"XML(<?xml version="1.0" encoding="utf-8"?>
<system xmlns="http://www.example.com/hdt">
	<bone name="NPC Head [Head]">
		<mass>0</mass>
	</bone>
	<bone-default name="hair-default">
		<mass>0.1</mass>
		<inertia x="16" y="8" z="4"/>
		<linearDamping>0.75</linearDamping>
		<angularDamping>0.5</angularDamping>
		<gravity-factor>0.5</gravity-factor>
	</bone-default>
	<bone name="Hair01" template="hair-default"/>
	<bone name="Hair02" template="hair-default"/>
	<generic-constraint-default name="hair-joint">
		<frameInB>
			<basis x="0" y="0" z="0" w="1"/>
			<origin x="0" y="0" z="4"/>
		</frameInB>
		<linearLowerLimit x="0" y="0" z="0"/>
		<linearUpperLimit x="0" y="0" z="0"/>
		<angularLowerLimit x="-0.6" y="-0.5" z="-0.4"/>
		<angularUpperLimit x="0.6" y="0.5" z="0.4"/>
		<angularStiffness x="3" y="4" z="5"/>
		<angularDamping x="0.1" y="0.2" z="0.3"/>
		<angularEquilibrium x="0.05" y="0" z="-0.05"/>
	</generic-constraint-default>
	<constraint-group>
		<generic-constraint bodyA="Hair01" bodyB="NPC Head [Head]" template="hair-joint"/>
		<generic-constraint bodyA="Hair02" bodyB="Hair01" template="hair-joint"/>
	</constraint-group>
</system>
)XML";
}

TEST_CASE("The GPU solver steps a rigid hair claim on a WARP device", "[smpphysics][d3d]")
{
	ComPtr<ID3D11Device> device;
	ComPtr<ID3D11DeviceContext> context;
	const D3D_FEATURE_LEVEL levels[] = { D3D_FEATURE_LEVEL_11_0 };
	REQUIRE(D3D11CreateDevice(nullptr, D3D_DRIVER_TYPE_WARP, nullptr, 0, levels, 1, D3D11_SDK_VERSION,
				device.GetAddressOf(), nullptr, context.GetAddressOf()) == S_OK);
	globals::d3d::device = device.Get();
	globals::d3d::context = context.Get();
	logger::GetSink() = [](logger::Level, const std::string& a_message) { std::cerr << a_message << '\n'; };
	Util::SetShaderRoot(std::filesystem::path(SMPPHYSICS_SHADER_DIR).wstring());
	Util::SetShaderCacheDir(TestShaderCacheDir());

	const ParseResult parsed = ParseSmpXml(kRigXml);
	REQUIRE(parsed.status == ParseStatus::Ok);
	const std::vector<Transform> rest(parsed.rig.bones.size());

	GpuSolver solver;
	std::string reason;
	bool retryable = false;
	const bool added = solver.AddClaim(1, parsed.rig, rest, SolverParams{}, {}, {}, {}, reason, retryable);
	INFO("reason: " << reason << " unavailable: " << solver.UnavailableReason());
	REQUIRE(added);

	std::vector<GpuSolver::FrameClaim> frame(1);
	frame[0].token = 1;
	frame[0].kinematicWorld = &rest;
	frame[0].deltaTime = 1.0f / 60.0f;

	std::vector<GpuSolver::ClaimResult> results;
	bool polled = false;
	// WARP finishes a frame some time after it is submitted, so the readback is awaited rather than counted in frames.
	for (int step = 0; step < 400 && !polled; ++step) {
		frame[0].hasPreviousInput = step > 0;
		REQUIRE(solver.SubmitFrame(frame));
		context->Flush();
		polled = solver.Poll(results);
		if (!polled)
			std::this_thread::sleep_for(std::chrono::milliseconds(5));
	}
	INFO(solver.UnavailableReason());
	REQUIRE(solver.Available());
	REQUIRE(polled);
	REQUIRE(results.size() == 1);
	CHECK_FALSE(results[0].failed);
	REQUIRE(results[0].bones.size() == rest.size());
	for (const Transform& bone : results[0].bones)
		CHECK(std::isfinite(bone.translation.x));

	globals::d3d::device = nullptr;
	globals::d3d::context = nullptr;
}

namespace
{
	struct WarpDevice
	{
		ComPtr<ID3D11Device> device;
		ComPtr<ID3D11DeviceContext> context;

		WarpDevice()
		{
			const D3D_FEATURE_LEVEL levels[] = { D3D_FEATURE_LEVEL_11_0 };
			REQUIRE(D3D11CreateDevice(nullptr, D3D_DRIVER_TYPE_WARP, nullptr, 0, levels, 1, D3D11_SDK_VERSION,
						device.GetAddressOf(), nullptr, context.GetAddressOf()) == S_OK);
			globals::d3d::device = device.Get();
			globals::d3d::context = context.Get();
			Util::SetShaderRoot(std::filesystem::path(SMPPHYSICS_SHADER_DIR).wstring());
			Util::SetShaderCacheDir(TestShaderCacheDir());
		}

		~WarpDevice()
		{
			globals::d3d::device = nullptr;
			globals::d3d::context = nullptr;
		}
	};

	/** @brief Steps the two-bone rig for a_frames frames with a_claim's wind and pins and returns the newest root-relative bones. */
	std::vector<Transform> StepRig(WarpDevice& a_gpu, const std::function<void(GpuSolver::FrameClaim&)>& a_configure, int a_frames)
	{
		const ParseResult parsed = ParseSmpXml(kRigXml);
		REQUIRE(parsed.status == ParseStatus::Ok);
		const std::vector<Transform> rest(parsed.rig.bones.size());
		GpuSolver solver;
		std::string reason;
		bool retryable = false;
		REQUIRE(solver.AddClaim(1, parsed.rig, rest, SolverParams{}, {}, {}, {}, reason, retryable));

		std::vector<GpuSolver::FrameClaim> frame(1);
		frame[0].token = 1;
		frame[0].kinematicWorld = &rest;
		frame[0].deltaTime = 1.0f / 60.0f;
		a_configure(frame[0]);
		std::vector<GpuSolver::ClaimResult> results;
		std::vector<Transform> newest;
		for (int step = 0; step < a_frames; ++step) {
			frame[0].hasPreviousInput = step > 0;
			REQUIRE(solver.SubmitFrame(frame));
			a_gpu.context->Flush();
			if (solver.Poll(results) && !results.empty())
				newest = results[0].bones;
			std::this_thread::sleep_for(std::chrono::milliseconds(2));
		}
		REQUIRE(solver.Available());
		REQUIRE_FALSE(newest.empty());
		return newest;
	}
}

TEST_CASE("Wind pushes a rigid hair claim downwind and a sheltered claim stays put", "[smpphysics][d3d]")
{
	WarpDevice gpu;
	const std::vector<Transform> calm = StepRig(gpu, [](GpuSolver::FrameClaim&) {}, 120);
	const std::vector<Transform> windy = StepRig(gpu, [](GpuSolver::FrameClaim& a_claim) {
		a_claim.wind = { 600.0f, 0.0f, 0.0f };
		a_claim.windFactor = 1.0f; }, 120);
	const std::vector<Transform> sheltered = StepRig(gpu, [](GpuSolver::FrameClaim& a_claim) {
		a_claim.wind = { 600.0f, 0.0f, 0.0f };
		a_claim.windFactor = 0.0f; }, 120);
	REQUIRE(calm.size() == windy.size());
	const std::size_t tip = windy.size() - 1;
	CHECK(windy[tip].translation.x - calm[tip].translation.x > 0.05f);
	CHECK(std::fabs(sheltered[tip].translation.x - calm[tip].translation.x) < 1.0e-3f);
}

TEST_CASE("A grab pin pulls a rigid hair claim's bone toward the hand", "[smpphysics][d3d]")
{
	WarpDevice gpu;
	const std::vector<Transform> free = StepRig(gpu, [](GpuSolver::FrameClaim&) {}, 120);
	const std::size_t tip = free.size() - 1;
	const Vec3 target = free[tip].translation + Vec3{ 0.0f, 8.0f, 0.0f };
	const std::vector<Transform> held = StepRig(gpu, [&](GpuSolver::FrameClaim& a_claim) {
		Grab grab;
		grab.bone = static_cast<int>(tip);
		grab.target = target;
		a_claim.grabs.push_back(grab); }, 120);
	for (const Transform& bone : held)
		REQUIRE(std::isfinite(bone.translation.y));
	CHECK(held[tip].translation.y - free[tip].translation.y > 1.0f);
}

TEST_CASE("Cloth held between two strands comes to the hand and hangs still, although the strands' places are known late", "[smpphysics][d3d]")
{
	constexpr std::string_view kTwoStrandsXml = R"XML(<?xml version="1.0" encoding="utf-8"?>
<system xmlns="http://www.example.com/hdt">
	<bone name="NPC Spine2 [Spn2]"><mass>0</mass></bone>
	<bone-default name="cape">
		<mass>0.1</mass>
		<inertia x="8" y="8" z="8"/>
		<linearDamping>0.5</linearDamping>
		<angularDamping>0.5</angularDamping>
	</bone-default>
	<bone name="Cape A" template="cape"/>
	<bone name="Cape B" template="cape"/>
	<generic-constraint-default name="joint">
		<linearLowerLimit x="0" y="0" z="0"/>
		<linearUpperLimit x="0" y="0" z="0"/>
		<angularLowerLimit x="-1.5" y="-1.5" z="-1.5"/>
		<angularUpperLimit x="1.5" y="1.5" z="1.5"/>
	</generic-constraint-default>
	<generic-constraint bodyA="Cape A" bodyB="NPC Spine2 [Spn2]" template="joint">
		<frameInB><basis x="0" y="0" z="0" w="1"/><origin x="-10" y="0" z="0"/></frameInB>
	</generic-constraint>
	<generic-constraint bodyA="Cape B" bodyB="NPC Spine2 [Spn2]" template="joint">
		<frameInB><basis x="0" y="0" z="0" w="1"/><origin x="10" y="0" z="0"/></frameInB>
	</generic-constraint>
</system>
)XML";
	constexpr int kLate = 6;
	constexpr int kFrames = 1200;
	constexpr int kLastFrames = 60;
	WarpDevice gpu;
	const ParseResult parsed = ParseSmpXml(kTwoStrandsXml);
	REQUIRE(parsed.status == ParseStatus::Ok);
	REQUIRE(parsed.rig.bones.size() == 3);
	std::vector<Transform> rest(3);
	rest[1].translation = { -10.0f, 0.0f, -20.0f };
	rest[2].translation = { 10.0f, 0.0f, -20.0f };
	GpuSolver solver;
	solver.waitForReadback = true;
	std::string reason;
	bool retryable = false;
	REQUIRE(solver.AddClaim(1, parsed.rig, rest, SolverParams{}, {}, {}, {}, reason, retryable));

	std::vector<GpuSolver::FrameClaim> frame(1);
	frame[0].token = 1;
	frame[0].kinematicWorld = &rest;
	frame[0].deltaTime = 1.0f / 60.0f;
	const std::vector<HeldStrand> start{ { rest[1].translation }, { rest[2].translation } };
	const ClothPick cloth{ { -4.0f, 0.0f, -20.0f }, 0.0f, { { 0, start[0].point, 0.7f }, { 1, start[1].point, 0.3f } } };
	ClothHold hold = TakeCloth(cloth, Transform{});
	const Vec3 hand = cloth.point + Vec3{ 0.0f, 6.0f, 1.0f };
	std::deque<std::vector<HeldStrand>> late(kLate, start);
	std::vector<GpuSolver::ClaimResult> results;
	float moved = 0.0f;
	float tension = 0.0f;
	for (int step = 0; step < kFrames; ++step) {
		const float now = PullCloth(hold, late.front(), hand, frame[0].deltaTime).tension;
		frame[0].grabs.clear();
		for (int index = 0; index < 2; ++index)
			frame[0].grabs.push_back({ index + 1, {}, hand + hold.shares[static_cast<std::size_t>(index)].offset, kGrabStiffness });
		frame[0].hasPreviousInput = step > 0;
		REQUIRE(solver.SubmitFrame(frame));
		REQUIRE(solver.Poll(results));
		const std::vector<HeldStrand> before = late.back();
		late.pop_front();
		late.push_back({ { results[0].bones[1].translation }, { results[0].bones[2].translation } });
		for (std::size_t index = 0; index < 2 && step >= kFrames - kLastFrames; ++index) {
			moved = std::max(moved, Length(late.back()[index].point - before[index].point));
			tension = std::max(tension, now);
		}
	}
	CAPTURE(moved, tension);
	CHECK(moved < 0.05f);
	CHECK(tension < 1.0f);
}

namespace
{
	/** @brief A one-triangle body proxy on driver 0 with one vertex just under the rig's Hair01. */
	SkinnedSurface ProxyBody()
	{
		SkinnedSurface body;
		body.name = "body";
		body.margin = 0.55f;
		body.perVertex = true;
		for (const Vec3& position : { Vec3{ 0.0f, 0.0f, -0.3f }, Vec3{ 30.0f, 0.0f, -40.0f }, Vec3{ 0.0f, 30.0f, -40.0f } }) {
			SkinnedVertex vertex;
			vertex.position = position;
			vertex.bone[0] = 0;
			vertex.weight[0] = 1.0f;
			body.vertices.push_back(vertex);
		}
		body.indices = { 0, 1, 2 };
		body.skinToBone = { Transform{} };
		body.boneDriver = { 0 };
		return body;
	}

	/** @brief Steps a_claims copies of the two-bone rig over a body proxy with one vertex just under Hair01, and returns the deepest contact the solver reports for that bone of each claim. */
	std::vector<float> DeepestClothContacts(WarpDevice& a_gpu, bool a_clothTriangles, std::uint64_t a_claims, GpuSolver::ContactWork* a_work = nullptr,
		std::uint64_t a_lateClaims = 0, GpuSolver::SurfacePrepInfo* a_surfaces = nullptr)
	{
		const ParseResult parsed = ParseSmpXml(kRigXml);
		REQUIRE(parsed.status == ParseStatus::Ok);
		const std::vector<Transform> rest(parsed.rig.bones.size());
		constexpr int kHair01 = 1;

		const SkinnedSurface body = ProxyBody();

		GpuRig::CollisionData collision = GpuRig::PackCollision(std::vector<std::vector<BoneSphere>>(rest.size()), {}, 1);
		if (a_clothTriangles) {
			std::vector<SkinnedVertex> vertices;
			for (const Vec3& position : { Vec3{ -2.0f, -2.0f, 0.0f }, Vec3{ 2.0f, -2.0f, 0.0f }, Vec3{ 0.0f, 2.0f, 0.0f } }) {
				SkinnedVertex vertex;
				vertex.position = position;
				vertex.bone[0] = 0;
				vertex.weight[0] = 1.0f;
				vertices.push_back(vertex);
			}
			const std::vector<std::uint16_t> triangles{ 0, 1, 2 };
			const std::vector<int> rigBoneOfSkinBone{ kHair01 };
			const std::vector<Transform> skinToBone(1);
			const std::vector<bool> dynamicBone{ false, true, true };
			const std::vector<float> ones(rest.size(), 1.0f);
			const std::vector<float> zeros(rest.size(), 0.0f);
			ClothTriangleSet cloth;
			REQUIRE(AppendClothTriangles(cloth, { "cloth", &vertices, &triangles, &rigBoneOfSkinBone, &skinToBone, &dynamicBone, &ones, &zeros, 0.1f, -0.1f }) == 1);
			GpuRig::PackClothTriangles(collision, cloth);
		}

		GpuSolver solver;
		std::string reason;
		bool retryable = false;
		const std::vector<Transform> drivers(1);
		std::vector<GpuSolver::FrameClaim> frame(a_claims);
		std::uint64_t registered = 0;
		const auto registerClaims = [&](std::uint64_t a_count) {
			for (; registered < a_count; ++registered) {
				REQUIRE(solver.AddClaim(registered + 1, parsed.rig, rest, SolverParams{}, collision, { body }, {}, reason, retryable));
				frame[registered].token = registered + 1;
				frame[registered].kinematicWorld = &rest;
				frame[registered].driverWorld = &drivers;
				frame[registered].rigidContacts = true;
				frame[registered].deltaTime = 1.0f / 60.0f;
			}
		};
		registerClaims(a_claims - a_lateClaims);
		constexpr int kLateStep = 5;
		std::vector<int> firstStep(a_claims, 0);
		solver.waitForReadback = true;
		std::vector<GpuSolver::ClaimResult> results;
		std::vector<float> deepest(a_claims, 0.0f);
		for (int step = 0; step < 30; ++step) {
			if (step >= kLateStep && (step - kLateStep) % kLateStep == 0 && registered < a_claims) {
				firstStep[registered] = step;
				registerClaims(registered + 1);
			}
			for (std::uint64_t claim = 0; claim < registered; ++claim)
				frame[claim].hasPreviousInput = step > firstStep[claim];
			solver.RequestContactStats();
			REQUIRE(solver.SubmitFrame(std::vector<GpuSolver::FrameClaim>(frame.begin(), frame.begin() + static_cast<std::ptrdiff_t>(registered))));
			a_gpu.context->Flush();
			(void)solver.Poll(results);
			for (const GpuSolver::ContactStat& stat : solver.ContactStats()) {
				for (std::size_t index = 0; index < stat.contacts.size(); ++index) {
					if (stat.bones[index] == kHair01 && stat.contacts[index].normal[2] > 0.9f)
						deepest[stat.token - 1] = std::max(deepest[stat.token - 1], stat.contacts[index].depth);
				}
			}
		}
		INFO(solver.UnavailableReason());
		REQUIRE(solver.Available());
		if (a_work)
			*a_work = solver.Work();
		if (a_surfaces)
			*a_surfaces = solver.SurfacePrep();
		return deepest;
	}

	float DeepestClothContact(WarpDevice& a_gpu, bool a_clothTriangles)
	{
		return DeepestClothContacts(a_gpu, a_clothTriangles, 1).front();
	}
}

TEST_CASE("The solver host runs the cloth triangle passes for a claim that has cloth triangles", "[smpphysics][d3d]")
{
	WarpDevice gpu;
	CHECK(DeepestClothContact(gpu, false) == 0.0f);
	const float deepest = DeepestClothContact(gpu, true);
	CHECK(deepest > 0.05f);
	CHECK(deepest <= 0.55f + 0.1f + 0.1f);
}

TEST_CASE("A claim that has not been stepped yet leaves the other claims' surfaces on the GPU", "[smpphysics][d3d]")
{
	WarpDevice gpu;
	const ParseResult parsed = ParseSmpXml(kRigXml);
	REQUIRE(parsed.status == ParseStatus::Ok);
	const std::vector<Transform> rest(parsed.rig.bones.size());
	const GpuRig::CollisionData collision = GpuRig::PackCollision(std::vector<std::vector<BoneSphere>>(rest.size()), {}, 1);
	GpuSolver solver;
	std::string reason;
	bool retryable = false;
	REQUIRE(solver.AddClaim(1, parsed.rig, rest, SolverParams{}, collision, { ProxyBody() }, {}, reason, retryable));
	REQUIRE(solver.AddClaim(2, parsed.rig, rest, SolverParams{}, collision, { ProxyBody() }, {}, reason, retryable));
	const std::vector<Transform> drivers(1);
	std::vector<GpuSolver::FrameClaim> frame(2);
	for (std::size_t index = 0; index < frame.size(); ++index) {
		frame[index].token = index + 1;
		frame[index].kinematicWorld = &rest;
		frame[index].driverWorld = &drivers;
		frame[index].rigidContacts = true;
		frame[index].deltaTime = 1.0f / 60.0f;
	}
	const auto submit = [&](const std::vector<GpuSolver::FrameClaim>& a_claims) {
		for (int step = 0; step < 3; ++step) {
			REQUIRE(solver.SubmitFrame(a_claims));
			gpu.context->Flush();
		}
		INFO(solver.UnavailableReason());
		REQUIRE(solver.Available());
		return solver.SurfacePrep();
	};

	const GpuSolver::SurfacePrepInfo first = submit({ frame[0] });
	CHECK(first.active);
	CHECK(first.surfaces == 1u);
	const GpuSolver::SurfacePrepInfo both = submit(frame);
	CHECK(both.active);
	CHECK(both.surfaces == 2u);
}

TEST_CASE("A claim added after another uploads its sphere and cloth lists the way the first one did", "[smpphysics][d3d]")
{
	WarpDevice gpu;
	GpuSolver::ContactWork work;
	const std::vector<float> deepest = DeepestClothContacts(gpu, true, 3, &work);
	REQUIRE(deepest.size() == 3);
	CHECK(deepest[0] > 0.05f);
	CHECK(deepest[1] == deepest[0]);
	CHECK(deepest[2] == deepest[0]);
	CHECK(work.clothTriangles == 3u);
}

TEST_CASE("A claim added after the surface prep ran is packed beside the earlier ones", "[smpphysics][d3d]")
{
	WarpDevice gpu;
	GpuSolver::SurfacePrepInfo surfaces;
	const std::vector<float> deepest = DeepestClothContacts(gpu, true, 5, nullptr, 3, &surfaces);
	REQUIRE(deepest.size() == 5);
	CHECK(deepest[0] > 0.05f);
	CHECK(deepest[1] == deepest[0]);
	for (std::size_t claim = 2; claim < deepest.size(); ++claim)
		CHECK(deepest[claim] > 0.05f);
	CHECK(surfaces.active);
	CHECK(surfaces.surfaces == 5u);
}

TEST_CASE("A blocking poll returns the result of the frame just submitted", "[smpphysics][d3d]")
{
	WarpDevice gpu;
	const ParseResult parsed = ParseSmpXml(kRigXml);
	REQUIRE(parsed.status == ParseStatus::Ok);
	const std::vector<Transform> rest(parsed.rig.bones.size());
	GpuSolver solver;
	std::string reason;
	bool retryable = false;
	REQUIRE(solver.AddClaim(1, parsed.rig, rest, SolverParams{}, {}, {}, {}, reason, retryable));

	std::vector<GpuSolver::FrameClaim> frame(1);
	frame[0].token = 1;
	frame[0].kinematicWorld = &rest;
	frame[0].deltaTime = 1.0f / 60.0f;
	solver.waitForReadback = true;
	std::vector<GpuSolver::ClaimResult> results;
	for (int step = 0; step < 3; ++step) {
		frame[0].hasPreviousInput = step > 0;
		REQUIRE(solver.SubmitFrame(frame));
		REQUIRE(solver.Poll(results));
		REQUIRE(results.size() == 1);
		CHECK(results[0].frame == solver.Frame());
		CHECK_FALSE(results[0].failed);
		REQUIRE(results[0].bones.size() == rest.size());
		for (const Transform& bone : results[0].bones)
			CHECK(std::isfinite(bone.translation.x));
	}
}

TEST_CASE("A skipped frame says why, and the next one steps again", "[smpphysics][d3d][contextlock]")
{
	WarpDevice gpu;
	const ParseResult parsed = ParseSmpXml(kRigXml);
	REQUIRE(parsed.status == ParseStatus::Ok);
	const std::vector<Transform> rest(parsed.rig.bones.size());
	GpuSolver solver;
	std::string reason;
	bool retryable = false;
	REQUIRE(solver.AddClaim(1, parsed.rig, rest, SolverParams{}, {}, {}, {}, reason, retryable));

	std::vector<GpuSolver::FrameClaim> frame(1);
	frame[0].token = 1;
	frame[0].kinematicWorld = &rest;
	frame[0].deltaTime = 1.0f / 60.0f;
	int heldElsewhere = 0;
	SmpPhysics::ContextLock::SetLock(&heldElsewhere, [](void*) noexcept { return false; }, [](void*) noexcept {});
	const bool submitted = solver.SubmitFrame(frame);
	SmpPhysics::ContextLock::ClearLock();
	CHECK_FALSE(submitted);
	CHECK(solver.LastSkip() == StepSkip::RendererBusy);
	CHECK(solver.Available());

	frame[0].token = 2;
	CHECK_FALSE(solver.SubmitFrame(frame));
	CHECK(solver.LastSkip() == StepSkip::NothingPacked);

	frame[0].token = 1;
	REQUIRE(solver.SubmitFrame(frame));
	CHECK(solver.LastSkip() == StepSkip::None);
}

TEST_CASE("A refused timer frame closes its slot instead of leaving it open", "[smpphysics][d3d][contextlock]")
{
	WarpDevice gpu;
	// A stand-in for the engine's recursive section, held by another thread to make the next NextFrame refuse.
	std::atomic<std::thread::id> owner{};
	std::atomic<int> recursion{ 0 };
	std::atomic<bool> held{ false };
	std::atomic<bool> release{ false };
	const auto tryEnter = [](void* a_lock) noexcept {
		auto& state = *static_cast<std::pair<std::atomic<std::thread::id>*, std::atomic<int>*>*>(a_lock);
		const std::thread::id self = std::this_thread::get_id();
		if (state.first->load() == std::thread::id{}) {
			state.first->store(self);
			state.second->store(1);
			return true;
		}
		if (state.first->load() == self) {
			state.second->fetch_add(1);
			return true;
		}
		return false;
	};
	const auto leave = [](void* a_lock) noexcept {
		auto& state = *static_cast<std::pair<std::atomic<std::thread::id>*, std::atomic<int>*>*>(a_lock);
		if (state.second->fetch_sub(1) == 1)
			state.first->store(std::thread::id{});
	};
	std::pair<std::atomic<std::thread::id>*, std::atomic<int>*> handle{ &owner, &recursion };
	SmpPhysics::ContextLock::SetLock(&handle, tryEnter, leave);

	GpuPassTimer::SetEnabled(true);
	GpuPassTimer::Reset();
	GpuPassTimer::NextFrame();
	// The open frame takes pass samples, so a refused frame has a slot to retire.
	CHECK(GpuPassTimer::Begin("SmpPhysics::Test") != GpuPassTimer::detail::kNoToken);

	std::thread worker([&] {
		tryEnter(&handle);
		held.store(true);
		while (!release.load())
			std::this_thread::yield();
		leave(&handle);
	});
	while (!held.load())
		std::this_thread::yield();

	GpuPassTimer::NextFrame();
	// The frame was refused, so no slot is open and a pass must not write into the one the refused frame left behind.
	CHECK(GpuPassTimer::Begin("SmpPhysics::Test") == GpuPassTimer::detail::kNoToken);

	release.store(true);
	worker.join();
	GpuPassTimer::NextFrame();
	CHECK(GpuPassTimer::Begin("SmpPhysics::Test") != GpuPassTimer::detail::kNoToken);

	GpuPassTimer::SetEnabled(false);
	GpuPassTimer::NextFrame();
	GpuPassTimer::Reset();
	SmpPhysics::ContextLock::ClearLock();
}

TEST_CASE("Resource names are stored under the narrow debug-name GUID so RenderDoc reads them as text", "[smpphysics][d3d]")
{
	ComPtr<ID3D11Device> device;
	const D3D_FEATURE_LEVEL levels[] = { D3D_FEATURE_LEVEL_11_0 };
	REQUIRE(D3D11CreateDevice(nullptr, D3D_DRIVER_TYPE_WARP, nullptr, 0, levels, 1, D3D11_SDK_VERSION,
				device.GetAddressOf(), nullptr, nullptr) == S_OK);
	D3D11_BUFFER_DESC desc{};
	desc.ByteWidth = 16;
	desc.BindFlags = D3D11_BIND_SHADER_RESOURCE;
	ComPtr<ID3D11Buffer> buffer;
	REQUIRE(device->CreateBuffer(&desc, nullptr, buffer.GetAddressOf()) == S_OK);

	Util::SetResourceName(buffer.Get(), "SmpPhysics::%s", "Probe");

	constexpr GUID kNarrowNameGuid = { 0x429b8c22, 0x9188, 0x4b0c, { 0x87, 0x42, 0xac, 0xb0, 0xbf, 0x85, 0xc2, 0x00 } };
	char name[64]{};
	UINT size = sizeof(name);
	REQUIRE(buffer->GetPrivateData(kNarrowNameGuid, &size, name) == S_OK);
	CHECK(std::string_view(name, size) == "SmpPhysics::Probe");
}

namespace
{
	// A bead free to slide along z under its kinematic root and nothing else, so gravity sets it on whatever is below it.
	constexpr std::string_view kBeadXml = R"XML(<?xml version="1.0" encoding="utf-8"?>
<system xmlns="http://www.example.com/hdt">
	<bone name="Root">
		<mass>0</mass>
	</bone>
	<bone name="Bead">
		<mass>1</mass>
		<inertia x="1" y="1" z="1"/>
		<linearDamping>0.5</linearDamping>
		<angularDamping>0.5</angularDamping>
	</bone>
	<generic-constraint bodyA="Bead" bodyB="Root">
		<frameInB>
			<basis x="0" y="0" z="0" w="1"/>
			<origin x="0" y="0" z="0"/>
		</frameInB>
		<linearLowerLimit x="0" y="0" z="-40"/>
		<linearUpperLimit x="0" y="0" z="40"/>
		<angularLowerLimit x="0" y="0" z="0"/>
		<angularUpperLimit x="0" y="0" z="0"/>
	</generic-constraint>
</system>
)XML";

	struct RestHeight
	{
		float mean{};
		float spread{};  ///< highest minus lowest height while settled
	};

	/** @brief Drops the bead's sphere of a_radius onto a plane at a_floor and measures where it rests over the second two seconds. */
	RestHeight BeadOnPlane(WarpDevice& a_gpu, float a_floor, float a_radius)
	{
		const ParseResult parsed = ParseSmpXml(kBeadXml);
		REQUIRE(parsed.status == ParseStatus::Ok);
		REQUIRE(parsed.rig.bones.size() == 2);
		const std::vector<Transform> rest(parsed.rig.bones.size());

		std::vector<std::vector<BoneSphere>> spheres(rest.size());
		BoneSphere sphere;
		sphere.radius = a_radius;
		spheres[1].push_back(sphere);
		Collider floor;
		floor.type = Collider::Type::Plane;
		floor.driverIndex = 0;
		floor.center = { 0.0f, 0.0f, a_floor };
		const GpuRig::CollisionData collision = GpuRig::PackCollision(spheres, { floor }, 1);

		GpuSolver solver;
		std::string reason;
		bool retryable = false;
		REQUIRE(solver.AddClaim(1, parsed.rig, rest, SolverParams{}, collision, {}, {}, reason, retryable));
		const std::vector<Transform> drivers(1);
		std::vector<GpuSolver::FrameClaim> frame(1);
		frame[0].token = 1;
		frame[0].kinematicWorld = &rest;
		frame[0].driverWorld = &drivers;
		frame[0].rigidContacts = true;
		frame[0].deltaTime = 1.0f / 60.0f;
		solver.waitForReadback = true;
		std::vector<GpuSolver::ClaimResult> results;
		constexpr int kSettleFrames = 120;
		constexpr int kMeasuredFrames = 120;
		float low = 1.0e30f;
		float high = -1.0e30f;
		float sum = 0.0f;
		int measured = 0;
		for (int step = 0; step < kSettleFrames + kMeasuredFrames; ++step) {
			frame[0].hasPreviousInput = step > 0;
			REQUIRE(solver.SubmitFrame(frame));
			a_gpu.context->Flush();
			if (!solver.Poll(results) || results.empty() || step < kSettleFrames)
				continue;
			const float height = results[0].bones[1].translation.z;
			low = std::min(low, height);
			high = std::max(high, height);
			sum += height;
			++measured;
		}
		INFO(solver.UnavailableReason());
		REQUIRE(solver.Available());
		REQUIRE(measured > kMeasuredFrames / 2);
		return { sum / static_cast<float>(measured), high - low };
	}

	/** @brief The same drop through the CPU reference, hdtSMP64's solver, with the contact's true distance to the plane every step. */
	float ReferenceBeadOnPlane(float a_floor, float a_radius)
	{
		const ParseResult parsed = ParseSmpXml(kBeadXml);
		REQUIRE(parsed.status == ParseStatus::Ok);
		const std::vector<Transform> rest(parsed.rig.bones.size());
		RigidReference::World world = BuildRigidWorld(parsed.rig, rest, 1.0f, SolverParams{});
		REQUIRE(world.bodies.size() == 2);
		SmpStepClock clock;
		float height = 0.0f;
		for (int frame = 0; frame < 240; ++frame) {
			const SmpStepClock::Frame plan = clock.Advance(1.0f / 60.0f);
			world.BeginFrame();
			for (int step = 0; step < plan.count; ++step) {
				const RigidReference::Vec3 centre = world.bodies[1].worldTransform.origin;
				RigidReference::World::Contact contact;
				contact.bodyA = 1;
				contact.bodyB = 0;
				contact.pointOnB = { centre.x, centre.y, a_floor };
				contact.normalOnB = { 0.0f, 0.0f, 1.0f };
				contact.distance = centre.z - a_radius - a_floor;
				world.contacts.clear();
				if (contact.distance < 0.0f)
					world.contacts.push_back(contact);
				world.Step(plan.steps[static_cast<std::size_t>(step)]);
			}
			world.EndFrame();
			height = world.bodies[1].worldTransform.origin.z;
		}
		return height;
	}
}

TEST_CASE("A bone resting on a collider sits where hdtSMP64's solver rests it, and does not chatter", "[smpphysics][d3d][contact_rest]")
{
	WarpDevice gpu;
	constexpr float kFloor{ -10.0f };
	constexpr float kRadius{ 1.0f };
	const float expected = ReferenceBeadOnPlane(kFloor, kRadius);
	const RestHeight rest = BeadOnPlane(gpu, kFloor, kRadius);
	INFO("rests at " << rest.mean << " spread " << rest.spread << ", the reference at " << expected);
	CHECK(std::fabs(rest.mean - expected) < 0.02f);
	CHECK(rest.spread < 0.01f);
}
