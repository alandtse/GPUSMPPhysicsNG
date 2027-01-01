// Host-level tests for ClothGpuSolver on a WARP device: parity with the CPU Colored solve, pins, contacts,
// independent claims, invalid meshes, shader failure and skipped frames.

#include "Globals.h"
#include "Utils/D3D.h"
#include "contact_gpu_harness.h"
#include "d3d/ClothGpuSolver.h"
#include "shader_cache_dir.h"
#include "smp/ClothContacts.h"
#include "smp/ClothXpbd.h"
#include "smp/GpuRigPacking.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <d3d11.h>
#include <wrl/client.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <format>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

using namespace SmpPhysics;
using Microsoft::WRL::ComPtr;

namespace
{
	constexpr float kFrameTime = 1.0f / 60.0f;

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
			logger::GetSink() = [](logger::Level, const std::string& a_message) { std::cerr << a_message << '\n'; };
			Util::SetShaderRoot(std::filesystem::path(SMPPHYSICS_SHADER_DIR).wstring());
			Util::SetShaderCacheDir(TestShaderCacheDir());
		}

		~WarpDevice()
		{
			globals::d3d::device = nullptr;
			globals::d3d::context = nullptr;
		}
	};

	Vec3 ParticlePosition(const ClothGpu::Particle& a_particle) noexcept
	{
		return { a_particle.position[0], a_particle.position[1], a_particle.position[2] };
	}

	float MaxPositionDifference(const ClothSolverMesh& a_mesh, const std::vector<ClothGpu::Particle>& a_particles)
	{
		REQUIRE(a_mesh.particles.size() == a_particles.size());
		float worst = 0.0f;
		for (std::size_t index = 0; index < a_mesh.particles.size(); ++index)
			worst = std::max(worst, Length(a_mesh.particles[index].position - ParticlePosition(a_particles[index])));
		return worst;
	}

	std::vector<ClothGpu::Particle> ReadClaim(const ClothGpuSolver& a_solver, std::uint64_t a_token)
	{
		std::vector<ClothGpu::Particle> particles;
		REQUIRE(a_solver.ReadParticles(a_token, particles));
		return particles;
	}

	struct ShaderRootRestore
	{
		std::wstring root{ std::filesystem::path(SMPPHYSICS_SHADER_DIR).wstring() };
		std::wstring cache{ TestShaderCacheDir() };

		~ShaderRootRestore()
		{
			Util::SetShaderRoot(root);
			Util::SetShaderCacheDir(cache);
		}
	};
}

TEST_CASE("The cloth host matches the CPU Colored solve on a hanging sheet", "[smpphysics][clothhost]")
{
	WarpDevice gpu;
	const std::uint32_t columns = 8;
	const std::uint32_t rows = 16;
	ClothSolverMesh cpu = BuildHangingSheet(columns, rows, 0.05f, 1.0f, 0.0f);
	AddBendEdges(cpu, columns, rows, 1e-3f);
	const Vec3 start = cpu.particles[columns * rows - 1].position;

	ClothGpuSolver solver;
	std::string reason;
	INFO("reason: " << reason);
	REQUIRE(solver.AddClaim(7, cpu, reason));
	REQUIRE(solver.Available());
	CHECK(solver.ClaimCount() == 1u);
	CHECK(solver.ParticleView(7).view == nullptr);
	ClothGpuSolver::FrameClaim build;
	build.token = 7;
	build.deltaTime = 0.0f;
	REQUIRE(solver.Dispatch(std::vector<ClothGpuSolver::FrameClaim>{ build }));
	const ClothGpuSolver::ParticleRange view = solver.ParticleView(7);
	CHECK(view.view != nullptr);
	CHECK(view.offset == 0u);
	CHECK(view.count == static_cast<std::uint32_t>(cpu.particles.size()));
	CHECK(solver.ParticleView(99).view == nullptr);

	ClothSettings settings;
	settings.gravity = { 0.0f, -9.81f, 0.0f };
	settings.wind = { 100.0f, 0.0f, 0.0f };
	settings.windTime = 1.3f;
	settings.windFactor = 0.7f;
	settings.area = 600.0f;
	settings.mass = 1.0f;
	settings.damping = 0.393f;
	settings.substeps = 8;
	settings.iterations = 1;

	ClothGpuSolver::FrameClaim frame;
	frame.token = 7;
	frame.settings = settings;
	frame.deltaTime = kFrameTime;
	const std::vector<ClothGpuSolver::FrameClaim> frames{ frame };
	constexpr int kFrames = 60;
	for (int step = 0; step < kFrames; ++step) {
		StepCloth(cpu, settings, kFrameTime, ClothSolveMode::Colored);
		REQUIRE(solver.Dispatch(frames));
	}
	const std::vector<ClothGpu::Particle> particles = ReadClaim(solver, 7);
	const float difference = MaxPositionDifference(cpu, particles);
	INFO("largest position difference " << difference << " m after " << kFrames << " frames");
	CHECK(Length(ParticlePosition(particles[columns * rows - 1]) - start) > 0.01f);
	CHECK(difference < 5e-3f);
	CHECK(MaxEdgeStrain(cpu) < 0.05f);
}

TEST_CASE("Cloth pins follow their moving targets and drag free particles", "[smpphysics][clothhost]")
{
	WarpDevice gpu;
	const std::uint32_t columns = 6;
	const std::uint32_t rows = 10;
	constexpr float kSpacing = 0.05f;
	const ClothSolverMesh mesh = BuildHangingSheet(columns, rows, kSpacing, 1.0f, 0.0f);
	ClothGpuSolver solver;
	std::string reason;
	REQUIRE(solver.AddClaim(3, mesh, reason));

	ClothSettings settings;
	settings.damping = 0.393f;
	settings.substeps = 8;
	settings.iterations = 4;

	constexpr int kFrames = 30;
	constexpr float kShiftPerFrame = 0.02f;
	std::vector<std::pair<std::uint32_t, Vec3>> pins;
	pins.reserve(columns);
	ClothGpuSolver::FrameClaim frame;
	frame.token = 3;
	frame.settings = settings;
	frame.deltaTime = kFrameTime;
	frame.pins = &pins;
	for (int step = 1; step <= kFrames; ++step) {
		pins.clear();
		for (std::uint32_t column = 0; column < columns; ++column) {
			pins.emplace_back(column, Vec3{ static_cast<float>(column) * kSpacing + kShiftPerFrame * static_cast<float>(step), 0.0f, 0.0f });
		}
		const std::vector<ClothGpuSolver::FrameClaim> frames{ frame };
		REQUIRE(solver.Dispatch(frames));
	}
	const std::vector<ClothGpu::Particle> particles = ReadClaim(solver, 3);
	REQUIRE(particles.size() == mesh.particles.size());
	for (std::uint32_t column = 0; column < columns; ++column) {
		const Vec3 expected{ static_cast<float>(column) * kSpacing + kShiftPerFrame * kFrames, 0.0f, 0.0f };
		CHECK(particles[column].position[0] == expected.x);
		CHECK(particles[column].position[1] == expected.y);
		CHECK(particles[column].position[2] == expected.z);
	}
	for (const ClothGpu::Particle& particle : particles) {
		CHECK(std::isfinite(particle.position[0]));
		CHECK(std::isfinite(particle.position[1]));
		CHECK(std::isfinite(particle.position[2]));
	}
	const std::size_t bottom = (rows - 1) * columns + columns / 2;
	const Vec3 initial = mesh.particles[bottom].position;
	const Vec3 moved = ParticlePosition(particles[bottom]);
	INFO("free particle moved from " << initial.x << " to " << moved.x);
	CHECK(moved.x - initial.x > 0.02f);
}

TEST_CASE("Cloth contacts hold a falling sheet above a plane collider", "[smpphysics][clothhost]")
{
	WarpDevice gpu;
	const std::uint32_t columns = 8;
	const std::uint32_t rows = 16;
	ClothSolverMesh mesh = BuildHangingSheet(columns, rows, 0.05f, 1.0f, 0.0f);
	for (ClothParticle& particle : mesh.particles)
		particle.inverseMass = 1.0f;
	ClothGpuSolver solver;
	std::string reason;
	REQUIRE(solver.AddClaim(4, mesh, reason));

	Collider plane;
	plane.type = Collider::Type::Plane;
	plane.driverIndex = 0;
	plane.center = { 0.0f, -1.0f, 0.0f };
	plane.normal = { 0.0f, 1.0f, 0.0f };
	const std::vector<Collider> colliders{ plane };
	const std::vector<Transform> drivers{ Transform{} };
	ContactGpuTest::Scene scene;
	scene.colliders = colliders;
	const ContactGpuTest::ContactSceneGpu contact = ContactGpuTest::BuildContactScene(gpu.device.Get(), scene);

	ClothSettings settings;
	settings.gravity = { 0.0f, -9.81f, 0.0f };
	settings.damping = 0.393f;
	settings.substeps = 8;
	settings.iterations = 4;
	constexpr float kParticleRadius = 0.01f;
	ClothGpuSolver::FrameClaim frame;
	frame.token = 4;
	frame.settings = settings;
	frame.deltaTime = kFrameTime;
	frame.particleRadius = kParticleRadius;
	frame.treeSlot = 0u;
	const std::vector<ClothGpuSolver::FrameClaim> frames{ frame };
	constexpr int kFrames = 30;
	for (int step = 0; step < kFrames; ++step)
		REQUIRE(solver.Dispatch(frames, contact.contact));

	const std::vector<ClothGpu::Particle> particles = ReadClaim(solver, 4);
	float deepest = 0.0f;
	float lowest = 1.0e30f;
	for (const ClothGpu::Particle& particle : particles) {
		const Vec3 position = ParticlePosition(particle);
		lowest = std::min(lowest, position.y);
		deepest = std::max(deepest, QueryColliders(colliders, drivers, position, kParticleRadius).depth);
	}
	INFO("deepest remaining penetration " << deepest << " m, lowest particle " << lowest << " m");
	CHECK(deepest <= kParticleRadius + 0.02f);
	CHECK(lowest < -0.9f);
}

TEST_CASE("Cloth claims step independently and removal leaves the others running", "[smpphysics][clothhost]")
{
	WarpDevice gpu;
	ClothSolverMesh cpuA = BuildHangingSheet(4, 8, 0.1f, 1.0f, 0.0f);
	ClothSolverMesh cpuB = BuildHangingSheet(5, 6, 0.07f, 0.8f, 0.0f);
	ClothGpuSolver solver;
	std::string reason;
	REQUIRE(solver.AddClaim(11, cpuA, reason));
	REQUIRE(solver.AddClaim(22, cpuB, reason));
	CHECK(solver.ClaimCount() == 2u);

	ClothSettings settingsA;
	settingsA.gravity = { 0.0f, -9.81f, 0.0f };
	settingsA.wind = { 3.0f, 0.0f, 0.0f };
	settingsA.damping = 0.5f;
	settingsA.substeps = 4;
	settingsA.iterations = 2;
	ClothSettings settingsB;
	settingsB.gravity = { 0.0f, -9.81f, 0.0f };
	settingsB.wind = { 0.0f, 0.0f, -2.0f };
	settingsB.damping = 0.5f;
	settingsB.substeps = 8;
	settingsB.iterations = 1;
	constexpr float kDeltaTimeA = 1.0f / 60.0f;
	constexpr float kDeltaTimeB = 1.0f / 30.0f;

	ClothGpuSolver::FrameClaim frameA;
	frameA.token = 11;
	frameA.settings = settingsA;
	frameA.deltaTime = kDeltaTimeA;
	ClothGpuSolver::FrameClaim frameB;
	frameB.token = 22;
	frameB.settings = settingsB;
	frameB.deltaTime = kDeltaTimeB;
	const std::vector<ClothGpuSolver::FrameClaim> both{ frameA, frameB };

	constexpr int kFirstFrames = 15;
	for (int step = 0; step < kFirstFrames; ++step) {
		StepCloth(cpuA, settingsA, kDeltaTimeA, ClothSolveMode::Colored);
		StepCloth(cpuB, settingsB, kDeltaTimeB, ClothSolveMode::Colored);
		REQUIRE(solver.Dispatch(both));
	}
	CHECK(MaxPositionDifference(cpuA, ReadClaim(solver, 11)) < 5e-3f);
	CHECK(MaxPositionDifference(cpuB, ReadClaim(solver, 22)) < 5e-3f);
	const std::vector<ClothGpu::Particle> survivorBefore = ReadClaim(solver, 22);
	const ClothGpuSolver::ParticleRange viewBefore = solver.ParticleView(22);
	CHECK(viewBefore.view != nullptr);
	CHECK(viewBefore.count == static_cast<std::uint32_t>(cpuB.particles.size()));

	ClothGpuSolver::ParticleRead read;
	std::vector<ClothGpu::Particle> later;
	CHECK_FALSE(solver.FinishRead(read, later));
	REQUIRE(solver.BeginRead(22, read));
	CHECK(read.pending);
	while (!solver.FinishRead(read, later))
		REQUIRE(read.pending);
	CHECK_FALSE(read.pending);
	REQUIRE(later.size() == survivorBefore.size());
	CHECK(std::memcmp(later.data(), survivorBefore.data(), later.size() * sizeof(ClothGpu::Particle)) == 0);

	solver.RemoveClaim(11);
	CHECK(solver.ClaimCount() == 1u);
	CHECK_FALSE(solver.BeginRead(11, read));
	std::vector<ClothGpu::Particle> removed;
	CHECK_FALSE(solver.ReadParticles(11, removed));
	CHECK(solver.ParticleView(11).view == nullptr);
	const std::vector<ClothGpu::Particle> survivorBetween = ReadClaim(solver, 22);
	REQUIRE(survivorBetween.size() == survivorBefore.size());
	CHECK(std::memcmp(survivorBetween.data(), survivorBefore.data(), survivorBefore.size() * sizeof(ClothGpu::Particle)) == 0);
	const ClothGpuSolver::ParticleRange viewBetween = solver.ParticleView(22);
	CHECK(viewBetween.view != nullptr);
	CHECK(viewBetween.offset == viewBefore.offset);
	CHECK(viewBetween.count == viewBefore.count);

	constexpr int kSecondFrames = 10;
	const std::vector<ClothGpuSolver::FrameClaim> afterRemoval{ frameA, frameB };
	for (int step = 0; step < kSecondFrames; ++step) {
		StepCloth(cpuB, settingsB, kDeltaTimeB, ClothSolveMode::Colored);
		REQUIRE(solver.Dispatch(afterRemoval));
	}
	const float difference = MaxPositionDifference(cpuB, ReadClaim(solver, 22));
	INFO("largest position difference of the surviving claim " << difference << " m");
	CHECK(difference < 5e-3f);
	CHECK(solver.ParticleView(22).offset == 0u);
}

TEST_CASE("An invalid cloth mesh is refused without taking the backend down", "[smpphysics][clothhost]")
{
	WarpDevice gpu;
	ClothGpuSolver solver;
	std::string reason;
	const ClothSolverMesh valid = BuildHangingSheet(3, 3, 0.1f, 1.0f, 0.0f);
	REQUIRE(solver.AddClaim(1, valid, reason));
	CHECK(solver.ClaimCount() == 1u);

	ClothSolverMesh badEdge = valid;
	badEdge.edges.push_back({ 0, static_cast<std::uint32_t>(badEdge.particles.size()), 0.05f, 0.0f });
	reason.clear();
	CHECK_FALSE(solver.AddClaim(2, badEdge, reason));
	CHECK_FALSE(reason.empty());
	CHECK(solver.Available());
	CHECK(solver.ClaimCount() == 1u);

	ClothSolverMesh badTether = valid;
	badTether.tethers.push_back({ 0, static_cast<std::uint32_t>(badTether.particles.size()), 0.05f });
	reason.clear();
	CHECK_FALSE(solver.AddClaim(3, badTether, reason));
	CHECK_FALSE(reason.empty());
	CHECK(solver.Available());
	CHECK(solver.ClaimCount() == 1u);

	const ClothSolverMesh empty;
	reason.clear();
	CHECK_FALSE(solver.AddClaim(4, empty, reason));
	CHECK_FALSE(reason.empty());
	CHECK(solver.Available());
	CHECK(solver.ClaimCount() == 1u);

	std::vector<ClothGpu::Particle> particles;
	CHECK_FALSE(solver.ReadParticles(1, particles));
	ClothGpuSolver::FrameClaim build;
	build.token = 1;
	build.deltaTime = 0.0f;
	REQUIRE(solver.Dispatch(std::vector<ClothGpuSolver::FrameClaim>{ build }));
	CHECK(solver.ReadParticles(1, particles));
}

TEST_CASE("A cloth shader compile failure makes the host unavailable without throwing", "[smpphysics][clothhost]")
{
	WarpDevice gpu;
	const ShaderRootRestore restore;
	const std::filesystem::path emptyRoot = std::filesystem::temp_directory_path() / "GPUSMPPhysicsNG-cloth-empty-shaders";
	const std::filesystem::path emptyCache = std::filesystem::temp_directory_path() / "GPUSMPPhysicsNG-cloth-empty-cache";
	std::error_code error;
	std::filesystem::remove_all(emptyRoot, error);
	std::filesystem::remove_all(emptyCache, error);
	std::filesystem::create_directories(emptyRoot, error);
	std::filesystem::create_directories(emptyCache, error);
	Util::SetShaderRoot(emptyRoot.wstring());
	Util::SetShaderCacheDir(emptyCache.wstring());

	{
		ClothGpuSolver solver;
		const ClothSolverMesh mesh = BuildHangingSheet(4, 4, 0.1f, 1.0f, 0.0f);
		std::string reason;
		bool added = true;
		REQUIRE_NOTHROW(added = solver.AddClaim(1, mesh, reason));
		CHECK_FALSE(added);
		CHECK_FALSE(reason.empty());

		ClothGpuSolver::FrameClaim frame;
		frame.token = 1;
		frame.deltaTime = kFrameTime;
		frame.settings.substeps = 1;
		frame.settings.iterations = 1;
		const std::vector<ClothGpuSolver::FrameClaim> frames{ frame };
		bool dispatched = true;
		REQUIRE_NOTHROW(dispatched = solver.Dispatch(frames));
		CHECK_FALSE(dispatched);
		CHECK_FALSE(solver.Available());
		CHECK_FALSE(solver.UnavailableReason().empty());
	}

	Util::SetShaderRoot(std::filesystem::path(SMPPHYSICS_SHADER_DIR).wstring());
	Util::SetShaderCacheDir(TestShaderCacheDir());
	std::filesystem::remove_all(emptyRoot, error);
	std::filesystem::remove_all(emptyCache, error);
}

TEST_CASE("Cloth host matches the CPU Colored solve with pins, contacts, bend edges and several substeps and iterations", "[smpphysics][clothhost]")
{
	WarpDevice gpu;
	const std::uint32_t columns = 8;
	const std::uint32_t rows = 16;
	constexpr float kSpacing = 0.05f;
	constexpr float kParticleRadius = 0.01f;
	ClothSolverMesh cpu = BuildHangingSheet(columns, rows, kSpacing, 1.0f, 0.0f);
	AddBendEdges(cpu, columns, rows, 1e-3f);

	ClothGpuSolver solver;
	std::string reason;
	REQUIRE(solver.AddClaim(21, cpu, reason));

	ClothSettings settings;
	settings.gravity = { 0.0f, -9.81f, 0.0f };
	settings.wind = { 100.0f, 0.0f, -50.0f };
	settings.windTime = 0.6f;
	settings.windFactor = 0.8f;
	settings.area = 200.0f;
	settings.mass = 1.0f;
	settings.damping = 0.393f;
	settings.substeps = 4;
	settings.iterations = 3;

	Collider plane;
	plane.type = Collider::Type::Plane;
	plane.driverIndex = 0;
	plane.center = { 0.0f, -0.5f, 0.0f };
	plane.normal = { 0.0f, 1.0f, 0.0f };
	Collider capsule;
	capsule.type = Collider::Type::Capsule;
	capsule.driverIndex = 0;
	capsule.segmentA = { -0.1f, -0.65f, 0.05f };
	capsule.segmentB = { 0.6f, -0.65f, 0.05f };
	capsule.radius = 0.08f;
	const std::vector<Collider> colliders{ plane, capsule };
	const std::vector<Transform> drivers{ Transform{} };
	ClothContactWorld world;
	world.colliders = &colliders;
	world.driverWorld = &drivers;
	world.particleRadius = kParticleRadius;
	ContactGpuTest::Scene scene;
	scene.colliders = colliders;
	const ContactGpuTest::ContactSceneGpu contact = ContactGpuTest::BuildContactScene(gpu.device.Get(), scene);

	std::vector<std::pair<std::uint32_t, Vec3>> pins;
	pins.reserve(columns);
	ClothGpuSolver::FrameClaim frame;
	frame.token = 21;
	frame.settings = settings;
	frame.deltaTime = kFrameTime;
	frame.pins = &pins;
	frame.particleRadius = kParticleRadius;
	frame.treeSlot = 0u;
	constexpr int kFrames = 15;
	constexpr float kShiftPerFrame = 0.002f;
	for (int step = 1; step <= kFrames; ++step) {
		pins.clear();
		for (std::uint32_t column = 0; column < columns; ++column) {
			const Vec3 target{ static_cast<float>(column) * kSpacing + kShiftPerFrame * static_cast<float>(step), 0.0f, 0.0f };
			pins.emplace_back(column, target);
		}
		StepCloth(cpu, settings, kFrameTime, ClothSolveMode::Colored, &world, &pins);
		const std::vector<ClothGpuSolver::FrameClaim> frames{ frame };
		REQUIRE(solver.Dispatch(frames, contact.contact));
	}
	const std::vector<ClothGpu::Particle> particles = ReadClaim(solver, 21);
	const float difference = MaxPositionDifference(cpu, particles);
	INFO("largest position difference " << difference << " m after " << kFrames << " frames");
	CHECK(difference < 5e-3f);
	for (const ClothGpu::Particle& particle : particles) {
		CHECK(std::isfinite(particle.position[0]));
		CHECK(std::isfinite(particle.position[1]));
		CHECK(std::isfinite(particle.position[2]));
	}
	CHECK(Length(ParticlePosition(particles[columns * rows - 1]) - cpu.particles[columns * rows - 1].position) < 5e-3f);
}

TEST_CASE("Cloth that starts inside a collider stays on its own side of it only while it is exempt", "[smpphysics][clothhost]")
{
	WarpDevice gpu;
	const float scale = GENERATE(1.0f, 70.0f);
	const bool exempt = GENERATE(true, false);
	INFO("scale " << scale << ", exempt " << exempt);
	constexpr std::uint32_t columns = 3;
	constexpr std::uint32_t rows = 3;
	ClothSolverMesh mesh = BuildHangingSheet(columns, rows, 0.05f * scale, 1.0f, 0.0f);
	for (ClothParticle& particle : mesh.particles)
		particle.inverseMass = 1.0f;
	Collider capsule;
	capsule.type = Collider::Type::Capsule;
	capsule.driverIndex = 0;
	capsule.segmentA = { 0.0f, -2.0f * scale, 0.0f };
	capsule.segmentB = { 0.0f, 2.0f * scale, 0.0f };
	capsule.radius = 1.0f * scale;
	if (exempt)
		ApplyClothRestExemptions(mesh, { capsule }, { Transform{} }, 0.01f * scale);
	const std::vector<ClothParticle> start = mesh.particles;
	ClothGpuSolver solver;
	std::string reason;
	REQUIRE(solver.AddClaim(31, mesh, reason));
	ContactGpuTest::Scene scene;
	scene.colliders = { capsule };
	const ContactGpuTest::ContactSceneGpu contact = ContactGpuTest::BuildContactScene(gpu.device.Get(), scene);

	ClothSettings settings;
	settings.gravity = { 0.0f, 0.0f, 0.0f };
	ClothGpuSolver::FrameClaim frame;
	frame.token = 31;
	frame.settings = settings;
	frame.deltaTime = kFrameTime;
	frame.particleRadius = 0.01f * scale;
	frame.treeSlot = 0u;
	const std::vector<ClothGpuSolver::FrameClaim> frames{ frame };
	for (int step = 0; step < 20; ++step)
		REQUIRE(solver.Dispatch(frames, contact.contact));

	const std::vector<ClothGpu::Particle> particles = ReadClaim(solver, 31);
	REQUIRE(particles.size() == start.size());
	float farthest = 0.0f;
	for (std::size_t index = 0; index < particles.size(); ++index)
		farthest = std::max(farthest, Length(ParticlePosition(particles[index]) - start[index].position));
	for (const ClothGpu::Particle& particle : particles)
		CHECK(particle.exemptMask == (exempt ? 1u : 0u));
	INFO("a particle that began inside the collider moved " << farthest);
	if (exempt)
		CHECK(farthest < 0.05f * scale);
	else
		CHECK(farthest > 0.5f * scale);
}

TEST_CASE("A cloth particle falling onto a capsule collider stops above it", "[smpphysics][clothhost]")
{
	WarpDevice gpu;
	const float scale = GENERATE(1.0f, 70.0f);
	INFO("scale " << scale);
	const float capsuleRadius = 1.0f * scale;
	const float particleRadius = 0.1f * scale;
	const float startHeight = 2.0f * scale;
	Collider capsule;
	capsule.type = Collider::Type::Capsule;
	capsule.driverIndex = 0;
	capsule.segmentA = { -5.0f * scale, 0.0f, 0.0f };
	capsule.segmentB = { 5.0f * scale, 0.0f, 0.0f };
	capsule.radius = capsuleRadius;
	const std::vector<Collider> colliders{ capsule };
	const std::vector<Transform> drivers{ Transform{} };

	ClothSolverMesh mesh;
	mesh.particles.resize(1);
	mesh.particles[0].position = { 0.0f, startHeight, 0.0f };
	mesh.particles[0].previous = mesh.particles[0].position;
	mesh.particles[0].inverseMass = 1.0f;
	mesh.particles[0].windFactor = 1.0f;
	ClothGpuSolver solver;
	std::string reason;
	REQUIRE(solver.AddClaim(61, mesh, reason));
	ContactGpuTest::Scene scene;
	scene.colliders = colliders;
	const ContactGpuTest::ContactSceneGpu contact = ContactGpuTest::BuildContactScene(gpu.device.Get(), scene);

	ClothSettings settings;
	settings.gravity = { 0.0f, -9.81f * scale, 0.0f };
	settings.damping = 0.393f;
	settings.substeps = 4;
	settings.iterations = 4;
	ClothGpuSolver::FrameClaim frame;
	frame.token = 61;
	frame.settings = settings;
	frame.deltaTime = kFrameTime;
	frame.particleRadius = particleRadius;
	frame.treeSlot = 0u;
	const std::vector<ClothGpuSolver::FrameClaim> frames{ frame };
	constexpr int kFrames = 60;
	for (int step = 0; step < kFrames; ++step)
		REQUIRE(solver.Dispatch(frames, contact.contact));

	const std::vector<ClothGpu::Particle> particles = ReadClaim(solver, 61);
	REQUIRE(particles.size() == 1u);
	const Vec3 position = ParticlePosition(particles[0]);
	INFO("particle at y " << position.y << " m, capsule top " << capsuleRadius << " m");
	CHECK(position.y > capsuleRadius);
	CHECK(startHeight - position.y > 0.5f * scale);
	CHECK(position.y >= capsuleRadius + particleRadius - 0.01f * scale);
	CHECK(QueryColliders(colliders, drivers, position, particleRadius).depth <= 0.01f * scale);
}

TEST_CASE("A cloth particle against a one-sided surface is pushed out in front and not pulled through from behind", "[smpphysics][clothhost]")
{
	WarpDevice gpu;
	const float scale = GENERATE(1.0f, 70.0f);
	INFO("scale " << scale);
	const float particleRadius = 0.05f * scale;
	const float margin = kArmorSurfaceMargin * scale;
	const float allowance = kArmorSurfacePenetration * scale;
	const float reach = particleRadius + margin;
	SkinnedSurface surface;
	surface.name = "one-sided";
	for (const Vec3& corner : { Vec3{ -10.0f, -10.0f, 0.0f }, Vec3{ 10.0f, -10.0f, 0.0f }, Vec3{ 0.0f, 10.0f, 0.0f } }) {
		SkinnedVertex vertex;
		vertex.position = { corner.x * scale, corner.y * scale, corner.z * scale };
		vertex.bone[0] = 0;
		vertex.weight[0] = 1.0f;
		surface.vertices.push_back(vertex);
	}
	surface.indices = { 0, 1, 2 };
	surface.skinToBone = { Transform{} };
	surface.boneDriver = { 0 };
	surface.margin = margin;
	surface.contactPenetration = allowance;
	surface.deepPush = false;

	ClothSolverMesh mesh;
	mesh.particles.resize(3);
	const std::array<float, 3> heights{ 0.1f * scale, -0.5f * allowance, -(allowance + 0.5f * scale) };
	for (std::size_t index = 0; index < heights.size(); ++index) {
		mesh.particles[index].position = { 0.0f, 0.0f, heights[index] };
		mesh.particles[index].previous = mesh.particles[index].position;
		mesh.particles[index].inverseMass = 1.0f;
		mesh.particles[index].windFactor = 1.0f;
	}
	ClothGpuSolver solver;
	std::string reason;
	REQUIRE(solver.AddClaim(62, mesh, reason));
	ContactGpuTest::Scene scene;
	scene.surfaces = { surface };
	scene.contactSkin = 0.0f;
	const ContactGpuTest::ContactSceneGpu contact = ContactGpuTest::BuildContactScene(gpu.device.Get(), scene);

	ClothSettings settings;
	settings.substeps = 1;
	settings.iterations = 2;
	ClothGpuSolver::FrameClaim frame;
	frame.token = 62;
	frame.settings = settings;
	frame.deltaTime = kFrameTime;
	frame.particleRadius = particleRadius;
	frame.treeSlot = 0u;
	const std::vector<ClothGpuSolver::FrameClaim> frames{ frame };
	REQUIRE(solver.Dispatch(frames, contact.contact));

	const std::vector<ClothGpu::Particle> particles = ReadClaim(solver, 62);
	REQUIRE(particles.size() == 3u);
	const Vec3 front = ParticlePosition(particles[0]);
	const Vec3 heldAcrossAllowance = ParticlePosition(particles[1]);
	const Vec3 behind = ParticlePosition(particles[2]);
	INFO("front z " << front.z << ", held z " << heldAcrossAllowance.z << ", behind z " << behind.z);
	CHECK(front.z >= reach - 0.01f * scale);
	CHECK(heldAcrossAllowance.z >= reach - 0.01f * scale);
	CHECK(behind.z <= -(allowance + 0.4f * scale));
}

TEST_CASE("A cloth particle with no tree slot falls through a collider", "[smpphysics][clothhost]")
{
	WarpDevice gpu;
	const float scale = GENERATE(1.0f, 70.0f);
	INFO("scale " << scale);
	const float capsuleRadius = 1.0f * scale;
	const float particleRadius = 0.1f * scale;
	Collider capsule;
	capsule.type = Collider::Type::Capsule;
	capsule.driverIndex = 0;
	capsule.segmentA = { -5.0f * scale, 0.0f, 0.0f };
	capsule.segmentB = { 5.0f * scale, 0.0f, 0.0f };
	capsule.radius = capsuleRadius;

	ClothSolverMesh mesh;
	mesh.particles.resize(1);
	mesh.particles[0].position = { 0.0f, 2.0f * scale, 0.0f };
	mesh.particles[0].previous = mesh.particles[0].position;
	mesh.particles[0].inverseMass = 1.0f;
	mesh.particles[0].windFactor = 1.0f;
	ClothGpuSolver solver;
	std::string reason;
	REQUIRE(solver.AddClaim(63, mesh, reason));
	ContactGpuTest::Scene scene;
	scene.colliders = { capsule };
	const ContactGpuTest::ContactSceneGpu contact = ContactGpuTest::BuildContactScene(gpu.device.Get(), scene);

	ClothSettings settings;
	settings.gravity = { 0.0f, -9.81f * scale, 0.0f };
	settings.damping = 0.393f;
	settings.substeps = 4;
	settings.iterations = 4;
	ClothGpuSolver::FrameClaim frame;
	frame.token = 63;
	frame.settings = settings;
	frame.deltaTime = kFrameTime;
	frame.particleRadius = particleRadius;
	frame.treeSlot = GpuRig::kNoTree;
	const std::vector<ClothGpuSolver::FrameClaim> frames{ frame };
	constexpr int kFrames = 60;
	for (int step = 0; step < kFrames; ++step)
		REQUIRE(solver.Dispatch(frames, contact.contact));

	const std::vector<ClothGpu::Particle> particles = ReadClaim(solver, 63);
	REQUIRE(particles.size() == 1u);
	const Vec3 position = ParticlePosition(particles[0]);
	INFO("particle at y " << position.y << " m with no tree slot");
	CHECK(position.y < -capsuleRadius);
}

TEST_CASE("The cloth host strides edge and tether batches past one thread group", "[smpphysics][clothhost]")
{
	WarpDevice gpu;
	constexpr std::uint32_t kPairs = 600;
	ClothSolverMesh mesh;
	mesh.particles.resize(kPairs * 2);
	for (std::uint32_t pair = 0; pair < kPairs; ++pair) {
		const float x = static_cast<float>(pair) * 0.5f;
		const std::uint32_t first = pair * 2;
		const std::uint32_t second = pair * 2 + 1;
		mesh.particles[first].position = { x, 0.0f, 0.0f };
		mesh.particles[first].previous = { x, 0.0f, 0.0f };
		mesh.particles[first].inverseMass = 1.0f;
		mesh.particles[first].windFactor = 1.0f;
		mesh.particles[second].position = { x + 0.2f, 0.0f, 0.0f };
		mesh.particles[second].previous = { x + 0.2f, 0.0f, 0.0f };
		mesh.particles[second].inverseMass = 1.0f;
		mesh.particles[second].windFactor = 1.0f;
		mesh.edges.push_back({ first, second, 0.1f, 0.0f });
		mesh.tethers.push_back({ second, first, 0.15f });
	}
	const ClothGpu::Packed packed = ClothGpu::Pack(mesh);
	const auto longerThanGroup = [](const std::vector<std::uint32_t>& a_counts) {
		return std::any_of(a_counts.begin(), a_counts.end(), [](std::uint32_t a_count) { return a_count > ClothGpu::kClothGroupThreads; });
	};
	REQUIRE(mesh.particles.size() > 1024u);
	REQUIRE(longerThanGroup(packed.batchCounts));
	REQUIRE(longerThanGroup(packed.tetherBatchCounts));

	ClothSolverMesh cpu = mesh;
	ClothSolverMesh smallMesh = BuildHangingSheet(3, 4, 0.1f, 1.0f, 0.0f);
	ClothSolverMesh smallCpu = smallMesh;
	ClothGpuSolver solver;
	std::string reason;
	REQUIRE(solver.AddClaim(31, mesh, reason));
	REQUIRE(solver.AddClaim(32, smallMesh, reason));

	ClothSettings settings;
	settings.gravity = { 0.0f, -9.81f, 0.0f };
	settings.wind = { 1.0f, 0.0f, 0.0f };
	settings.damping = 0.393f;
	settings.substeps = 4;
	settings.iterations = 2;

	ClothGpuSolver::FrameClaim frame;
	frame.token = 31;
	frame.settings = settings;
	frame.deltaTime = kFrameTime;
	ClothGpuSolver::FrameClaim smallFrame;
	smallFrame.token = 32;
	smallFrame.settings = settings;
	smallFrame.deltaTime = kFrameTime;
	const std::vector<ClothGpuSolver::FrameClaim> frames{ frame, smallFrame };
	constexpr int kFrames = 10;
	for (int step = 0; step < kFrames; ++step) {
		StepCloth(cpu, settings, kFrameTime, ClothSolveMode::Colored);
		StepCloth(smallCpu, settings, kFrameTime, ClothSolveMode::Colored);
		REQUIRE(solver.Dispatch(frames));
	}
	const std::vector<ClothGpu::Particle> particles = ReadClaim(solver, 31);
	const float difference = MaxPositionDifference(cpu, particles);
	INFO("largest position difference " << difference << " m after " << kFrames << " frames");
	CHECK(difference < 5e-3f);
	const float smallDifference = MaxPositionDifference(smallCpu, ReadClaim(solver, 32));
	INFO("largest small claim position difference " << smallDifference << " m after " << kFrames << " frames");
	CHECK(smallDifference < 5e-3f);
}

TEST_CASE("Cloth claims with zero edges, tethers or pins dispatch and stay finite", "[smpphysics][clothhost]")
{
	WarpDevice gpu;
	ClothGpuSolver solver;
	ClothSettings settings;
	settings.gravity = { 0.0f, -9.81f, 0.0f };
	settings.wind = { 1.0f, 0.0f, 0.0f };
	settings.damping = 0.393f;
	settings.substeps = 2;
	settings.iterations = 1;

	const auto makeParticles = [](std::uint32_t a_count, float a_inverseMass) {
		std::vector<ClothParticle> particles(a_count);
		for (std::uint32_t index = 0; index < a_count; ++index) {
			const Vec3 position{ static_cast<float>(index) * 0.1f, 0.0f, 0.0f };
			particles[index].position = position;
			particles[index].previous = position;
			particles[index].inverseMass = a_inverseMass;
			particles[index].windFactor = 1.0f;
		}
		return particles;
	};
	const auto stepClaim = [&](std::uint64_t a_token, const ClothSolverMesh& a_mesh, const std::vector<std::pair<std::uint32_t, Vec3>>* a_pins) {
		std::string addedReason;
		REQUIRE(solver.AddClaim(a_token, a_mesh, addedReason));
		ClothGpuSolver::FrameClaim frame;
		frame.token = a_token;
		frame.settings = settings;
		frame.deltaTime = kFrameTime;
		frame.pins = a_pins;
		const std::vector<ClothGpuSolver::FrameClaim> frames{ frame };
		for (int step = 0; step < 5; ++step)
			REQUIRE(solver.Dispatch(frames));
		const std::vector<ClothGpu::Particle> particles = ReadClaim(solver, a_token);
		REQUIRE(particles.size() == a_mesh.particles.size());
		for (const ClothGpu::Particle& particle : particles) {
			CHECK(std::isfinite(particle.position[0]));
			CHECK(std::isfinite(particle.position[1]));
			CHECK(std::isfinite(particle.position[2]));
		}
	};

	ClothSolverMesh noEdges;
	noEdges.particles = makeParticles(4, 1.0f);
	noEdges.tethers.push_back({ 1, 0, 0.05f });
	stepClaim(41, noEdges, nullptr);

	ClothSolverMesh noTethers;
	noTethers.particles = makeParticles(4, 1.0f);
	noTethers.edges.push_back({ 0, 1, 0.05f, 0.0f });
	stepClaim(42, noTethers, nullptr);

	ClothSolverMesh noPins;
	noPins.particles = makeParticles(4, 1.0f);
	noPins.edges.push_back({ 0, 1, 0.05f, 0.0f });
	const std::vector<std::pair<std::uint32_t, Vec3>> emptyPins;
	stepClaim(43, noPins, &emptyPins);
}

TEST_CASE("A cloth frame with a bad delta time or unknown token leaves particles unchanged", "[smpphysics][clothhost]")
{
	WarpDevice gpu;
	const ClothSolverMesh mesh = BuildHangingSheet(4, 6, 0.1f, 1.0f, 0.0f);
	ClothGpuSolver solver;
	std::string reason;
	REQUIRE(solver.AddClaim(5, mesh, reason));
	ClothGpuSolver::FrameClaim build;
	build.token = 5;
	build.deltaTime = 0.0f;
	REQUIRE(solver.Dispatch(std::vector<ClothGpuSolver::FrameClaim>{ build }));
	const std::vector<ClothGpu::Particle> initial = ReadClaim(solver, 5);
	REQUIRE(initial.size() == mesh.particles.size());

	const auto unchanged = [&] {
		const std::vector<ClothGpu::Particle> particles = ReadClaim(solver, 5);
		REQUIRE(particles.size() == initial.size());
		CHECK(std::memcmp(particles.data(), initial.data(), initial.size() * sizeof(ClothGpu::Particle)) == 0);
	};
	ClothGpuSolver::FrameClaim frame;
	frame.settings.gravity = { 0.0f, -9.81f, 0.0f };
	frame.settings.substeps = 2;
	frame.settings.iterations = 1;
	frame.token = 5;
	for (const float deltaTime : { 0.0f, std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity(), -kFrameTime }) {
		frame.deltaTime = deltaTime;
		const std::vector<ClothGpuSolver::FrameClaim> frames{ frame };
		REQUIRE(solver.Dispatch(frames));
		unchanged();
	}
	frame.token = 999;
	frame.deltaTime = kFrameTime;
	const std::vector<ClothGpuSolver::FrameClaim> frames{ frame };
	REQUIRE(solver.Dispatch(frames));
	unchanged();
}

TEST_CASE("Two pooled cloths of different meshes, each held by a moving hand, match the CPU Colored solve", "[smpphysics][clothhost]")
{
	WarpDevice gpu;
	ClothSolverMesh cpuA = BuildHangingSheet(6, 10, 0.05f, 1.0f, 0.0f);
	AddBendEdges(cpuA, 6, 10, 1e-3f);
	ClothSolverMesh cpuB = BuildHangingSheet(7, 8, 0.07f, 0.8f, 0.0f);
	AddBendEdges(cpuB, 7, 8, 2e-3f);
	ClothGpuSolver solver;
	std::string reason;
	REQUIRE(solver.AddClaim(101, cpuA, reason));
	REQUIRE(solver.AddClaim(202, cpuB, reason));

	ClothSettings settingsA;
	settingsA.gravity = { 0.0f, -9.81f, 0.0f };
	settingsA.wind = { 3.0f, 0.0f, -1.0f };
	settingsA.damping = 0.5f;
	settingsA.substeps = 4;
	settingsA.iterations = 2;
	ClothSettings settingsB;
	settingsB.gravity = { 0.0f, -9.81f, 0.0f };
	settingsB.wind = { -2.0f, 0.0f, 2.0f };
	settingsB.damping = 0.3f;
	settingsB.substeps = 8;
	settingsB.iterations = 1;
	ClothGpuSolver::FrameClaim frameA;
	frameA.token = 101;
	frameA.settings = settingsA;
	frameA.deltaTime = kFrameTime;
	ClothGpuSolver::FrameClaim frameB;
	frameB.token = 202;
	frameB.settings = settingsB;
	frameB.deltaTime = kFrameTime;
	std::vector<ClothSwing> heldA{ { 59, cpuA.particles[59].position, 0.001f } };
	std::vector<ClothSwing> heldB{ { 49, cpuB.particles[49].position, 0.002f } };
	frameA.swings = &heldA;
	frameB.swings = &heldB;
	const std::vector<ClothGpuSolver::FrameClaim> frames{ frameA, frameB };
	constexpr int kFrames = 20;
	for (int step = 0; step < kFrames; ++step) {
		heldA[0].start = heldA[0].target;
		heldB[0].start = heldB[0].target;
		heldA[0].target = heldA[0].target + Vec3{ 0.001f, 0.004f, 0.005f };
		heldB[0].target = heldB[0].target + Vec3{ -0.004f, 0.006f, -0.003f };
		StepCloth(cpuA, settingsA, kFrameTime, ClothSolveMode::Colored, nullptr, nullptr, &heldA);
		StepCloth(cpuB, settingsB, kFrameTime, ClothSolveMode::Colored, nullptr, nullptr, &heldB);
		REQUIRE(solver.Dispatch(frames));
	}
	const ClothGpuSolver::ParticleRange rangeA = solver.ParticleView(101);
	const ClothGpuSolver::ParticleRange rangeB = solver.ParticleView(202);
	CHECK(rangeA.offset == 0u);
	CHECK(rangeA.count == static_cast<std::uint32_t>(cpuA.particles.size()));
	CHECK(rangeB.offset == rangeA.count);
	CHECK(rangeB.count == static_cast<std::uint32_t>(cpuB.particles.size()));
	CHECK(MaxPositionDifference(cpuA, ReadClaim(solver, 101)) < 5e-3f);
	CHECK(Length(ParticlePosition(ReadClaim(solver, 101)[59]) - heldA[0].target) < 2e-3f);
	CHECK(MaxPositionDifference(cpuB, ReadClaim(solver, 202)) < 5e-3f);
}

TEST_CASE("A cloth claim added and another removed leave the survivor running without a jump", "[smpphysics][clothhost]")
{
	WarpDevice gpu;
	const ClothSolverMesh meshA = BuildHangingSheet(4, 8, 0.1f, 1.0f, 0.0f);
	const ClothSolverMesh meshB = BuildHangingSheet(5, 7, 0.08f, 1.0f, 0.0f);
	const ClothSolverMesh meshC = BuildHangingSheet(3, 6, 0.12f, 1.0f, 0.0f);
	ClothSolverMesh cpuB = meshB;
	ClothSolverMesh cpuC = meshC;
	ClothSettings settings;
	settings.gravity = { 0.0f, -9.81f, 0.0f };
	settings.wind = { 1.0f, 0.0f, 0.0f };
	settings.damping = 0.393f;
	settings.substeps = 4;
	settings.iterations = 2;

	ClothGpuSolver solver;
	ClothGpuSolver fresh;
	std::string reason;
	REQUIRE(solver.AddClaim(1, meshA, reason));
	REQUIRE(solver.AddClaim(2, meshB, reason));
	REQUIRE(fresh.AddClaim(2, meshB, reason));
	ClothGpuSolver::FrameClaim frameA;
	frameA.token = 1;
	frameA.settings = settings;
	frameA.deltaTime = kFrameTime;
	ClothGpuSolver::FrameClaim frameB;
	frameB.token = 2;
	frameB.settings = settings;
	frameB.deltaTime = kFrameTime;
	ClothGpuSolver::FrameClaim frameC;
	frameC.token = 3;
	frameC.settings = settings;
	frameC.deltaTime = kFrameTime;
	const std::vector<ClothGpuSolver::FrameClaim> first{ frameA, frameB };
	const std::vector<ClothGpuSolver::FrameClaim> freshFirst{ frameB };
	constexpr int kFirstFrames = 12;
	for (int step = 0; step < kFirstFrames; ++step) {
		StepCloth(cpuB, settings, kFrameTime, ClothSolveMode::Colored);
		REQUIRE(solver.Dispatch(first));
		REQUIRE(fresh.Dispatch(freshFirst));
	}
	const std::vector<ClothGpu::Particle> before = ReadClaim(solver, 2);
	const ClothGpuSolver::ParticleRange rangeBefore = solver.ParticleView(2);
	CHECK(rangeBefore.offset == static_cast<std::uint32_t>(meshA.particles.size()));

	solver.RemoveClaim(1);
	REQUIRE(solver.AddClaim(3, meshC, reason));
	CHECK(solver.ParticleView(2).view != nullptr);
	CHECK(solver.ParticleView(2).offset == rangeBefore.offset);
	const std::vector<ClothGpu::Particle> between = ReadClaim(solver, 2);
	REQUIRE(between.size() == before.size());
	CHECK(std::memcmp(between.data(), before.data(), before.size() * sizeof(ClothGpu::Particle)) == 0);

	const std::vector<ClothGpuSolver::FrameClaim> second{ frameB, frameC };
	const std::vector<ClothGpuSolver::FrameClaim> freshSecond{ frameB };
	constexpr int kSecondFrames = 10;
	for (int step = 0; step < kSecondFrames; ++step) {
		StepCloth(cpuB, settings, kFrameTime, ClothSolveMode::Colored);
		StepCloth(cpuC, settings, kFrameTime, ClothSolveMode::Colored);
		REQUIRE(solver.Dispatch(second));
		REQUIRE(fresh.Dispatch(freshSecond));
	}
	const std::vector<ClothGpu::Particle> survivor = ReadClaim(solver, 2);
	const std::vector<ClothGpu::Particle> freshSurvivor = ReadClaim(fresh, 2);
	float freshDifference = 0.0f;
	REQUIRE(survivor.size() == freshSurvivor.size());
	for (std::size_t index = 0; index < survivor.size(); ++index)
		freshDifference = std::max(freshDifference, Length(ParticlePosition(survivor[index]) - ParticlePosition(freshSurvivor[index])));
	INFO("largest difference from a fresh solver " << freshDifference << " m");
	CHECK(freshDifference < 5e-3f);
	CHECK(MaxPositionDifference(cpuB, survivor) < 5e-3f);
	CHECK(MaxPositionDifference(cpuC, ReadClaim(solver, 3)) < 5e-3f);
	CHECK(solver.ParticleView(2).offset == 0u);
}

TEST_CASE("Replacing a cloth token starts from the new mesh's packed particles", "[smpphysics][clothhost]")
{
	WarpDevice gpu;
	const ClothSolverMesh meshOld = BuildHangingSheet(4, 6, 0.1f, 1.0f, 0.0f);
	const ClothSolverMesh meshNew = BuildHangingSheet(3, 5, 0.07f, 1.0f, 0.0f);
	ClothGpuSolver solver;
	std::string reason;
	REQUIRE(solver.AddClaim(5, meshOld, reason));
	ClothSettings settings;
	settings.gravity = { 0.0f, -9.81f, 0.0f };
	settings.wind = { 2.0f, 0.0f, 0.0f };
	settings.damping = 0.393f;
	settings.substeps = 4;
	settings.iterations = 2;
	ClothGpuSolver::FrameClaim frame;
	frame.token = 5;
	frame.settings = settings;
	frame.deltaTime = kFrameTime;
	const std::vector<ClothGpuSolver::FrameClaim> frames{ frame };
	for (int step = 0; step < 5; ++step)
		REQUIRE(solver.Dispatch(frames));

	REQUIRE(solver.AddClaim(5, meshNew, reason));
	std::vector<ClothGpu::Particle> unavailable;
	CHECK_FALSE(solver.ReadParticles(5, unavailable));
	CHECK(solver.ParticleView(5).view == nullptr);
	ClothGpuSolver::FrameClaim rebuild = frame;
	rebuild.deltaTime = 0.0f;
	REQUIRE(solver.Dispatch(std::vector<ClothGpuSolver::FrameClaim>{ rebuild }));
	const std::vector<ClothGpu::Particle> fresh = ReadClaim(solver, 5);
	const ClothGpu::Packed packedNew = ClothGpu::Pack(meshNew);
	REQUIRE(fresh.size() == packedNew.particles.size());
	CHECK(std::memcmp(fresh.data(), packedNew.particles.data(), fresh.size() * sizeof(ClothGpu::Particle)) == 0);

	ClothSolverMesh cpuNew = meshNew;
	for (int step = 0; step < 10; ++step) {
		StepCloth(cpuNew, settings, kFrameTime, ClothSolveMode::Colored);
		REQUIRE(solver.Dispatch(frames));
	}
	CHECK(MaxPositionDifference(cpuNew, ReadClaim(solver, 5)) < 5e-3f);
}

TEST_CASE("A cloth put back at given positions starts from them at rest and leaves the other cloth alone", "[smpphysics][clothhost]")
{
	WarpDevice gpu;
	const ClothSolverMesh sheet = BuildHangingSheet(4, 6, 0.1f, 1.0f, 0.0f);
	ClothSolverMesh moved = sheet;
	std::vector<Vec3> positions;
	for (ClothParticle& particle : moved.particles) {
		particle.position = particle.position + Vec3{ 500.0f, 20.0f, -300.0f };
		particle.previous = particle.position;
		positions.push_back(particle.position);
	}
	ClothGpuSolver solver;
	std::string reason;
	REQUIRE(solver.AddClaim(1, sheet, reason));
	REQUIRE(solver.AddClaim(2, sheet, reason));
	ClothGpuSolver::FrameClaim first;
	first.token = 1;
	first.settings.gravity = { 0.0f, -9.81f, 0.0f };
	first.settings.wind = { 2.0f, 0.0f, 0.0f };
	first.settings.damping = 0.393f;
	first.settings.substeps = 4;
	first.settings.iterations = 2;
	first.deltaTime = kFrameTime;
	ClothGpuSolver::FrameClaim second = first;
	second.token = 2;
	const std::vector<ClothGpuSolver::FrameClaim> frames{ first, second };
	for (int step = 0; step < 10; ++step)
		REQUIRE(solver.Dispatch(frames));
	const std::vector<ClothGpu::Particle> untouched = ReadClaim(solver, 2);

	CHECK_FALSE(solver.ResetParticles(3, positions));
	CHECK_FALSE(solver.ResetParticles(1, { positions.front() }));
	std::vector<Vec3> broken = positions;
	broken.back().x = std::numeric_limits<float>::quiet_NaN();
	CHECK_FALSE(solver.ResetParticles(1, broken));

	REQUIRE(solver.ResetParticles(1, positions));
	const std::vector<ClothGpu::Particle> placed = ReadClaim(solver, 1);
	const ClothGpu::Packed expected = ClothGpu::Pack(moved);
	REQUIRE(placed.size() == expected.particles.size());
	CHECK(std::memcmp(placed.data(), expected.particles.data(), placed.size() * sizeof(ClothGpu::Particle)) == 0);
	const std::vector<ClothGpu::Particle> other = ReadClaim(solver, 2);
	CHECK(std::memcmp(other.data(), untouched.data(), other.size() * sizeof(ClothGpu::Particle)) == 0);

	for (int step = 0; step < 10; ++step) {
		StepCloth(moved, first.settings, kFrameTime, ClothSolveMode::Colored);
		REQUIRE(solver.Dispatch(frames));
	}
	CHECK(MaxPositionDifference(moved, ReadClaim(solver, 1)) < 5e-3f);
}

TEST_CASE("A cloth token repeated in one frame steps once", "[smpphysics][clothhost]")
{
	WarpDevice gpu;
	ClothSolverMesh cpu = BuildHangingSheet(5, 8, 0.08f, 1.0f, 0.0f);
	cpu.tethers.clear();
	for (ClothParticle& particle : cpu.particles)
		particle.inverseMass = 1.0f;
	ClothSolverMesh cpuDouble = cpu;
	ClothGpuSolver solver;
	std::string reason;
	REQUIRE(solver.AddClaim(9, cpu, reason));
	ClothSettings settings;
	settings.gravity = { 0.0f, -9.81f, 0.0f };
	settings.wind = { 2.0f, 0.0f, 0.0f };
	settings.damping = 0.393f;
	settings.substeps = 4;
	settings.iterations = 2;
	ClothGpuSolver::FrameClaim frame;
	frame.token = 9;
	frame.settings = settings;
	frame.deltaTime = kFrameTime;
	const std::vector<ClothGpuSolver::FrameClaim> frames{ frame, frame };
	constexpr int kFrames = 20;
	for (int step = 0; step < kFrames; ++step) {
		StepCloth(cpu, settings, kFrameTime, ClothSolveMode::Colored);
		StepCloth(cpuDouble, settings, kFrameTime, ClothSolveMode::Colored);
		StepCloth(cpuDouble, settings, kFrameTime, ClothSolveMode::Colored);
		REQUIRE(solver.Dispatch(frames));
	}
	const float difference = MaxPositionDifference(cpu, ReadClaim(solver, 9));
	INFO("largest position difference " << difference << " m");
	CHECK(difference < 5e-3f);
	float doubleDifference = 0.0f;
	for (std::size_t index = 0; index < cpu.particles.size(); ++index)
		doubleDifference = std::max(doubleDifference, Length(cpu.particles[index].position - cpuDouble.particles[index].position));
	CHECK(doubleDifference > 1e-2f);
}

TEST_CASE("Cloth claims keep their own substeps, iterations and delta time in one dispatch", "[smpphysics][clothhost]")
{
	WarpDevice gpu;
	ClothSolverMesh cpuA = BuildHangingSheet(4, 6, 0.09f, 1.0f, 0.0f);
	ClothSolverMesh cpuB = BuildHangingSheet(5, 7, 0.07f, 1.0f, 0.0f);
	const ClothSolverMesh meshC = BuildHangingSheet(4, 7, 0.08f, 1.0f, 0.0f);
	const ClothGpu::Packed packedC = ClothGpu::Pack(meshC);
	ClothGpuSolver solver;
	std::string reason;
	REQUIRE(solver.AddClaim(1, cpuA, reason));
	REQUIRE(solver.AddClaim(2, cpuB, reason));
	REQUIRE(solver.AddClaim(3, meshC, reason));
	ClothSettings settingsA;
	settingsA.gravity = { 0.0f, -9.81f, 0.0f };
	settingsA.wind = { 1.0f, 0.0f, 0.0f };
	settingsA.damping = 0.5f;
	settingsA.substeps = 2;
	settingsA.iterations = 3;
	ClothSettings settingsB;
	settingsB.gravity = { 0.0f, -9.81f, 0.0f };
	settingsB.wind = { 0.0f, 0.0f, -3.0f };
	settingsB.damping = 0.4f;
	settingsB.substeps = 8;
	settingsB.iterations = 1;
	ClothGpuSolver::FrameClaim frameA;
	frameA.token = 1;
	frameA.settings = settingsA;
	frameA.deltaTime = kFrameTime;
	ClothGpuSolver::FrameClaim frameB;
	frameB.token = 2;
	frameB.settings = settingsB;
	frameB.deltaTime = kFrameTime;
	ClothGpuSolver::FrameClaim frameC;
	frameC.token = 3;
	frameC.settings = settingsA;
	frameC.deltaTime = 0.0f;
	constexpr int kFrames = 12;
	for (int step = 0; step < kFrames; ++step) {
		frameC.deltaTime = step < kFrames / 2 ? 0.0f : -kFrameTime;
		const std::vector<ClothGpuSolver::FrameClaim> frames{ frameA, frameB, frameC };
		StepCloth(cpuA, settingsA, kFrameTime, ClothSolveMode::Colored);
		StepCloth(cpuB, settingsB, kFrameTime, ClothSolveMode::Colored);
		REQUIRE(solver.Dispatch(frames));
	}
	CHECK(MaxPositionDifference(cpuA, ReadClaim(solver, 1)) < 5e-3f);
	CHECK(MaxPositionDifference(cpuB, ReadClaim(solver, 2)) < 5e-3f);
	const std::vector<ClothGpu::Particle> unchanged = ReadClaim(solver, 3);
	REQUIRE(unchanged.size() == packedC.particles.size());
	CHECK(std::memcmp(unchanged.data(), packedC.particles.data(), unchanged.size() * sizeof(ClothGpu::Particle)) == 0);
}

TEST_CASE("Zero-edge, zero-tether and zero-pin cloth claims dispatch beside a normal cloth", "[smpphysics][clothhost]")
{
	WarpDevice gpu;
	ClothGpuSolver solver;
	ClothSettings settings;
	settings.gravity = { 0.0f, -9.81f, 0.0f };
	settings.wind = { 1.0f, 0.0f, 0.0f };
	settings.damping = 0.393f;
	settings.substeps = 2;
	settings.iterations = 1;
	const auto makeParticles = [](std::uint32_t a_count) {
		std::vector<ClothParticle> particles(a_count);
		for (std::uint32_t index = 0; index < a_count; ++index) {
			const Vec3 position{ static_cast<float>(index) * 0.1f, 0.0f, 0.0f };
			particles[index].position = position;
			particles[index].previous = position;
			particles[index].inverseMass = 1.0f;
			particles[index].windFactor = 1.0f;
		}
		return particles;
	};
	ClothSolverMesh noEdges;
	noEdges.particles = makeParticles(4);
	noEdges.tethers.push_back({ 1, 0, 0.05f });
	ClothSolverMesh noTethers;
	noTethers.particles = makeParticles(5);
	noTethers.edges.push_back({ 0, 1, 0.05f, 0.0f });
	ClothSolverMesh noPins;
	noPins.particles = makeParticles(6);
	noPins.edges.push_back({ 0, 1, 0.05f, 0.0f });
	ClothSolverMesh normal = BuildHangingSheet(5, 8, 0.08f, 1.0f, 0.0f);
	ClothSolverMesh cpuNormal = normal;
	std::string reason;
	REQUIRE(solver.AddClaim(51, noEdges, reason));
	REQUIRE(solver.AddClaim(52, noTethers, reason));
	REQUIRE(solver.AddClaim(53, noPins, reason));
	REQUIRE(solver.AddClaim(54, normal, reason));
	const std::vector<std::pair<std::uint32_t, Vec3>> emptyPins;
	ClothGpuSolver::FrameClaim frameNoEdges;
	frameNoEdges.token = 51;
	frameNoEdges.settings = settings;
	frameNoEdges.deltaTime = kFrameTime;
	ClothGpuSolver::FrameClaim frameNoTethers;
	frameNoTethers.token = 52;
	frameNoTethers.settings = settings;
	frameNoTethers.deltaTime = kFrameTime;
	ClothGpuSolver::FrameClaim frameNoPins;
	frameNoPins.token = 53;
	frameNoPins.settings = settings;
	frameNoPins.deltaTime = kFrameTime;
	frameNoPins.pins = &emptyPins;
	ClothGpuSolver::FrameClaim frameNormal;
	frameNormal.token = 54;
	frameNormal.settings = settings;
	frameNormal.deltaTime = kFrameTime;
	const std::vector<ClothGpuSolver::FrameClaim> frames{ frameNoEdges, frameNoTethers, frameNoPins, frameNormal };
	constexpr int kFrames = 8;
	for (int step = 0; step < kFrames; ++step) {
		StepCloth(cpuNormal, settings, kFrameTime, ClothSolveMode::Colored);
		REQUIRE(solver.Dispatch(frames));
	}
	const std::pair<std::uint64_t, std::size_t> smallClaims[] = {
		{ 51, noEdges.particles.size() },
		{ 52, noTethers.particles.size() },
		{ 53, noPins.particles.size() },
	};
	for (const auto& [token, size] : smallClaims) {
		const std::vector<ClothGpu::Particle> particles = ReadClaim(solver, token);
		REQUIRE(particles.size() == size);
		for (const ClothGpu::Particle& particle : particles) {
			CHECK(std::isfinite(particle.position[0]));
			CHECK(std::isfinite(particle.position[1]));
			CHECK(std::isfinite(particle.position[2]));
		}
	}
	CHECK(MaxPositionDifference(cpuNormal, ReadClaim(solver, 54)) < 5e-3f);
}

TEST_CASE("A cloth solver declines a dispatch with more than 65535 claims", "[smpphysics][clothhost]")
{
	WarpDevice gpu;
	ClothSolverMesh mesh;
	const Vec3 position{ 0.0f, 0.0f, 0.0f };
	mesh.particles.push_back({ position, position, {}, 1.0f, 1.0f });
	ClothGpuSolver solver;
	std::string reason;
	constexpr std::uint64_t kClaims = 65536;
	bool added = true;
	for (std::uint64_t token = 0; token < kClaims; ++token)
		added = solver.AddClaim(token + 1, mesh, reason) && added;
	REQUIRE(added);
	CHECK(solver.ClaimCount() == kClaims);
	ClothGpuSolver::FrameClaim frame;
	frame.token = 1;
	frame.settings.substeps = 1;
	frame.settings.iterations = 1;
	frame.deltaTime = kFrameTime;
	CHECK_FALSE(solver.Dispatch(std::vector<ClothGpuSolver::FrameClaim>{ frame }));
}

namespace
{
	/** @brief A box with outward-facing triangles, one surface bound to bone 0 of driver 0. */
	SkinnedSurface BoxSurface(const char* a_name, const Vec3& a_min, const Vec3& a_max)
	{
		SkinnedSurface surface;
		surface.name = a_name;
		for (int corner = 0; corner < 8; ++corner) {
			SkinnedVertex vertex;
			vertex.position = { (corner & 1) ? a_max.x : a_min.x, (corner & 2) ? a_max.y : a_min.y, (corner & 4) ? a_max.z : a_min.z };
			vertex.bone[0] = 0;
			vertex.weight[0] = 1.0f;
			surface.vertices.push_back(vertex);
		}
		const std::uint16_t quads[6][4] = { { 0, 2, 3, 1 }, { 4, 5, 7, 6 }, { 0, 1, 5, 4 }, { 2, 6, 7, 3 }, { 0, 4, 6, 2 }, { 1, 3, 7, 5 } };
		for (const auto& quad : quads) {
			surface.indices.insert(surface.indices.end(), { quad[0], quad[1], quad[2], quad[0], quad[2], quad[3] });
		}
		const Vec3 centre = (a_min + a_max) * 0.5f;
		for (std::size_t triangle = 0; triangle + 2 < surface.indices.size(); triangle += 3) {
			const Vec3& first = surface.vertices[surface.indices[triangle]].position;
			const Vec3 normal = Cross(surface.vertices[surface.indices[triangle + 1]].position - first, surface.vertices[surface.indices[triangle + 2]].position - first);
			if (Dot(normal, first - centre) < 0.0f)
				std::swap(surface.indices[triangle + 1], surface.indices[triangle + 2]);
		}
		surface.skinToBone = { Transform{} };
		surface.boneDriver = { 0 };
		surface.margin = kArmorSurfaceMargin;
		surface.contactPenetration = kArmorSurfacePenetration;
		surface.deepPush = false;
		return surface;
	}

	struct RunningCloak
	{
		float highestRise{};   ///< The most any free particle ever stood above the pin line.
		float finalRise{};     ///< The same, after the cloak has settled.
		float farthestBack{};  ///< The farthest any free particle got behind the body.
	};

	/** @brief A cloak pinned at the neck with the body held still and the run applied as its start-up acceleration, in the body's frame. */
	RunningCloak RunCloak(WarpDevice& a_gpu, bool a_withQuiver, bool a_worldFrame, int a_hitchEvery = 0)
	{
		constexpr std::uint32_t columns = 16;
		constexpr std::uint32_t rows = 28;
		constexpr float spacing = 3.5f;
		constexpr float clothZ = 14.0f;
		ClothSolverMesh mesh = BuildHangingSheet(columns, rows, spacing, 1.0f, 0.0f);
		for (ClothParticle& particle : mesh.particles) {
			particle.position = particle.position + Vec3{ -0.5f * spacing * (columns - 1), 0.0f, clothZ };
			particle.previous = particle.position;
		}
		Collider torso;
		torso.type = Collider::Type::Ellipsoid;
		torso.driverIndex = 0;
		torso.center = { 0.0f, -40.0f, 0.0f };
		torso.halfExtents = { 22.0f, 50.0f, 12.0f };
		ContactGpuTest::Scene scene;
		scene.colliders = { torso };
		if (a_withQuiver)
			scene.surfaces = { BoxSurface("quiver", { -7.0f, -40.0f, 15.0f }, { 7.0f, 8.0f, 29.0f }) };
		scene.contactSkin = 0.0f;
		const std::vector<ClothParticle> start = mesh.particles;

		ClothGpuSolver solver;
		std::string reason;
		REQUIRE(solver.AddClaim(71, mesh, reason));
		ClothGpuSolver::FrameClaim frame;
		frame.token = 71;
		frame.settings.damping = 0.5f;
		frame.settings.substeps = 4;
		frame.settings.iterations = 6;
		frame.deltaTime = kFrameTime;
		frame.particleRadius = 1.5f;
		frame.treeSlot = 0u;
		RunningCloak result;
		constexpr int accelerateFrames = 42;
		constexpr int totalFrames = 160;
		float speed = 0.0f;
		float travelled = 0.0f;
		for (int step = 0; step < totalFrames; ++step) {
			const float delta = a_hitchEvery > 0 && step % a_hitchEvery == a_hitchEvery - 1 ? 4.0f * kFrameTime : kFrameTime;
			frame.deltaTime = delta;
			if (a_worldFrame) {
				speed = std::min(400.0f, speed + 570.0f * delta);
				travelled += speed * delta;
			}
			frame.settings.gravity = { 0.0f, -686.5f, !a_worldFrame && step < accelerateFrames ? 570.0f : 0.0f };
			scene.driver.translation = { 0.0f, 0.0f, -travelled };
			const ContactGpuTest::ContactSceneGpu contact = ContactGpuTest::BuildContactScene(a_gpu.device.Get(), scene);
			std::vector<std::pair<std::uint32_t, Vec3>> pins;
			for (std::uint32_t column = 0; column < columns; ++column)
				pins.emplace_back(column, start[column].position + Vec3{ 0.0f, 0.0f, -travelled });
			frame.pins = &pins;
			const std::vector<ClothGpuSolver::FrameClaim> frames{ frame };
			REQUIRE(solver.Dispatch(frames, contact.contact));
			float rise = 0.0f;
			for (const ClothGpu::Particle& particle : ReadClaim(solver, 71)) {
				if (particle.inverseMass > 0.0f) {
					rise = std::max(rise, particle.position[1]);
					result.farthestBack = std::max(result.farthestBack, particle.position[2] - clothZ + travelled);
				}
			}
			result.highestRise = std::max(result.highestRise, rise);
			result.finalRise = rise;
		}
		return result;
	}
}

TEST_CASE("A cloak streaming back at the start of a run stays below its pins with or without a quiver on its back", "[smpphysics][clothhost][running]")
{
	WarpDevice gpu;
	for (const int hitchEvery : { 0, 10 }) {
		const bool worldFrame = true;
		const RunningCloak bare = RunCloak(gpu, false, worldFrame, hitchEvery);
		const RunningCloak quiver = RunCloak(gpu, true, worldFrame, hitchEvery);
		WARN("hitch every " << hitchEvery);
		WARN((worldFrame ? "world" : "body") << " bare: rise " << bare.highestRise << " final " << bare.finalRise << " back " << bare.farthestBack);
		WARN((worldFrame ? "world" : "body") << " quiver: rise " << quiver.highestRise << " final " << quiver.finalRise << " back " << quiver.farthestBack);
		CHECK(bare.highestRise < 2.0f);
		CHECK(quiver.highestRise < 2.0f);
		CHECK(quiver.finalRise < 2.0f);
	}
}

namespace
{
	/** @brief The pairs of neighbouring grid cells whose faces turn more than 110 degrees apart: a crease, whichever way the sheet is facing. */
	int CountCreases(const std::vector<ClothGpu::Particle>& a_particles, std::size_t a_rows, std::size_t a_columns)
	{
		const auto cellNormal = [&](std::size_t a_row, std::size_t a_column) {
			const std::size_t first = a_row * a_columns + a_column;
			const auto at = [&](std::size_t a_index) {
				return Vec3{ a_particles[a_index].position[0], a_particles[a_index].position[1], a_particles[a_index].position[2] };
			};
			const Vec3 normal = Cross(at(first + 1) - at(first), at(first + a_columns) - at(first));
			const float length = Length(normal);
			return length > 1.0e-6f ? normal / length : Vec3{};
		};
		int creased = 0;
		for (std::size_t row = 0; row + 1 < a_rows; ++row) {
			for (std::size_t column = 0; column + 1 < a_columns; ++column) {
				const Vec3 here = cellNormal(row, column);
				if (column + 2 < a_columns && Dot(here, cellNormal(row, column + 1)) < -0.342f)
					++creased;
				if (row + 2 < a_rows && Dot(here, cellNormal(row + 1, column)) < -0.342f)
					++creased;
			}
		}
		return creased;
	}

	struct TurningCloak
	{
		float deepestInFront{};  ///< The farthest any free particle got in front of the torso's back plane, over the torso's width and height.
		float finalInFront{};
		int mostFolded{};  ///< The most grid cells whose face pointed the wrong way at once.
		int finalFolded{};
		int mostCreased{};
		int finalCreased{};
		float deepestInside{};  ///< How far inside the torso's ellipsoid any free particle got, in units.
	};

	/** @brief A cloak pinned at the neck of a body that yaws at a_yawRate for a_turnFrames, then back for as long, then stands still. */
	TurningCloak TurnCloak(WarpDevice& a_gpu, float a_yawRate, int a_turnFrames, bool a_reverse, float a_swing, float a_airDrag = 0.0f, float a_bend = 7.0e-4f, std::uint32_t a_substeps = 4, std::uint32_t a_iterations = 6)
	{
		constexpr std::uint32_t columns = 16;
		constexpr std::uint32_t rows = 28;
		constexpr float spacing = 3.5f;
		constexpr float clothZ = 14.0f;
		ClothSolverMesh mesh = BuildHangingSheet(columns, rows, spacing, 1.0f, 0.0f);
		constexpr std::uint32_t pinnedRows = 21;
		for (std::uint32_t index = 0; index < pinnedRows * columns; ++index)
			mesh.particles[index].inverseMass = 0.0f;
		AddBendEdges(mesh, columns, rows, a_bend);
		for (ClothParticle& particle : mesh.particles) {
			particle.position = particle.position + Vec3{ -0.5f * spacing * (columns - 1), 0.0f, clothZ };
			particle.previous = particle.position;
		}
		Collider torso;
		torso.type = Collider::Type::Ellipsoid;
		torso.driverIndex = 0;
		torso.center = { 0.0f, -40.0f, 0.0f };
		torso.halfExtents = { 22.0f, 50.0f, 12.0f };
		ContactGpuTest::Scene scene;
		scene.colliders = { torso };
		scene.contactSkin = 0.0f;
		const std::vector<ClothParticle> start = mesh.particles;

		ClothGpuSolver solver;
		std::string reason;
		REQUIRE(solver.AddClaim(72, mesh, reason));
		ClothGpuSolver::FrameClaim frame;
		frame.token = 72;
		frame.settings.damping = 0.8f;
		frame.settings.substeps = a_substeps;
		frame.settings.iterations = a_iterations;
		frame.settings.gravity = { 0.0f, -686.5f, 0.0f };
		frame.settings.airDrag = a_airDrag;
		frame.deltaTime = kFrameTime;
		frame.particleRadius = 1.5f;
		frame.treeSlot = 0u;
		TurningCloak result;
		const int totalFrames = (a_reverse ? 2 : 1) * a_turnFrames + 120;
		float yaw = 0.0f;
		for (int step = 0; step < totalFrames; ++step) {
			if (step < a_turnFrames)
				yaw += a_yawRate * kFrameTime;
			else if (a_reverse && step < 2 * a_turnFrames)
				yaw -= a_yawRate * kFrameTime;
			const Quat rotation = FromAxisAngle({ 0.0f, 1.0f, 0.0f }, yaw);
			scene.driver.rotation = rotation;
			const ContactGpuTest::ContactSceneGpu contact = ContactGpuTest::BuildContactScene(a_gpu.device.Get(), scene);
			std::vector<std::pair<std::uint32_t, Vec3>> pins;
			for (std::uint32_t index = 0; index < pinnedRows * columns; ++index)
				pins.emplace_back(index, rotation.Rotate(start[index].position));
			frame.pins = &pins;
			std::vector<ClothSwing> swings;
			if (a_swing > 0.0f) {
				for (std::uint32_t index = pinnedRows * columns; index < rows * columns; ++index)
					swings.push_back({ index, rotation.Rotate(start[index].position), a_swing * spacing * static_cast<float>(index / columns - (pinnedRows - 1)) });
			}
			frame.swings = &swings;
			REQUIRE(solver.Dispatch(std::vector<ClothGpuSolver::FrameClaim>{ frame }, contact.contact));
			const Quat inverse = Conjugate(rotation);
			float inFront = 0.0f;
			const std::vector<ClothGpu::Particle> particles = ReadClaim(solver, 72);
			const auto local = [&](std::size_t a_index) {
				return inverse.Rotate({ particles[a_index].position[0], particles[a_index].position[1], particles[a_index].position[2] });
			};
			int folded = 0;
			for (std::size_t row = 0; row + 1 < rows; ++row) {
				for (std::size_t column = 0; column + 1 < columns; ++column) {
					const std::size_t first = row * columns + column;
					const Vec3 across = local(first + 1) - local(first);
					const Vec3 down = local(first + columns) - local(first);
					if (Cross(across, down).z > 0.0f)
						++folded;
				}
			}
			result.mostFolded = std::max(result.mostFolded, folded);
			result.finalFolded = folded;
			const int creased = CountCreases(particles, rows, columns);
			result.mostCreased = std::max(result.mostCreased, creased);
			result.finalCreased = creased;
			for (const ClothGpu::Particle& particle : particles) {
				if (!(particle.inverseMass > 0.0f))
					continue;
				const Vec3 body = inverse.Rotate({ particle.position[0], particle.position[1], particle.position[2] });
				if (std::abs(body.x) < torso.halfExtents.x && body.y > -90.0f && body.y < 0.0f)
					inFront = std::max(inFront, -body.z);
			}
			for (const ClothGpu::Particle& particle : particles) {
				if (!(particle.inverseMass > 0.0f))
					continue;
				const Vec3 body = inverse.Rotate({ particle.position[0], particle.position[1], particle.position[2] }) - torso.center;
				const float implicit = std::sqrt(body.x * body.x / (torso.halfExtents.x * torso.halfExtents.x) + body.y * body.y / (torso.halfExtents.y * torso.halfExtents.y) + body.z * body.z / (torso.halfExtents.z * torso.halfExtents.z));
				result.deepestInside = std::max(result.deepestInside, (1.0f - implicit) * torso.halfExtents.z);
			}
			result.deepestInFront = std::max(result.deepestInFront, inFront);
			result.finalInFront = inFront;
		}
		return result;
	}

	struct FallingCloak
	{
		float highestLift{};  ///< most any free particle of rows 5..20 rose above its place on the falling body
		float deepestInFront{};
		float hemHeight{};  ///< The hem's height over the collar at the end, as a share of the cloak's length: -1 hangs, 0 is level, 1 is straight up.
	};

	/** @brief A cloak whose top a_pinnedRows rows follow a body that falls at a_speed; the rows below are held by the swing limit alone. */
	FallingCloak FallCloak(WarpDevice& a_gpu, std::uint32_t a_pinnedRows, float a_swing, float a_speed, float a_airDrag = 0.0f, float a_radiusCap = 1.0e9f, float a_frameInheritance = 0.0f, int a_freeFallFrames = 0)
	{
		constexpr std::uint32_t columns = 16;
		constexpr std::uint32_t rows = 28;
		constexpr float spacing = 3.5f;
		ClothSolverMesh mesh = BuildHangingSheet(columns, rows, spacing, 1.0f, 0.0f);
		for (std::uint32_t index = 0; index < a_pinnedRows * columns; ++index)
			mesh.particles[index].inverseMass = 0.0f;
		AddBendEdges(mesh, columns, rows, 7.0e-4f);
		for (std::uint32_t row = 0; row + 1 < rows; ++row) {
			for (std::uint32_t column = 0; column + 1 < columns; ++column) {
				const std::uint32_t first = row * columns + column;
				mesh.triangles.push_back({ first, first + 1, first + columns });
				mesh.triangles.push_back({ first + 1, first + columns + 1, first + columns });
			}
		}
		for (ClothParticle& particle : mesh.particles) {
			particle.position = particle.position + Vec3{ -0.5f * spacing * (columns - 1), 0.0f, 14.0f };
			particle.previous = particle.position;
		}
		Collider torso;
		torso.type = Collider::Type::Ellipsoid;
		torso.driverIndex = 0;
		torso.center = { 0.0f, -40.0f, 0.0f };
		torso.halfExtents = { 22.0f, 50.0f, 12.0f };
		ContactGpuTest::Scene scene;
		scene.colliders = { torso };
		scene.contactSkin = 0.0f;
		const std::vector<ClothParticle> start = mesh.particles;

		ClothGpuSolver solver;
		std::string reason;
		REQUIRE(solver.AddClaim(73, mesh, reason));
		ClothGpuSolver::FrameClaim frame;
		frame.token = 73;
		frame.settings.damping = 0.8f;
		frame.settings.substeps = 4;
		frame.settings.iterations = 6;
		frame.settings.gravity = { 0.0f, -686.5f, 0.0f };
		frame.settings.airDrag = a_airDrag;
		frame.settings.frameInheritance = a_frameInheritance;
		frame.deltaTime = kFrameTime;
		frame.particleRadius = 1.5f;
		frame.treeSlot = 0u;
		FallingCloak result;
		for (int step = 0; step < (a_freeFallFrames > 0 ? a_freeFallFrames : 60); ++step) {
			const float elapsed = kFrameTime * static_cast<float>(step + 1);
			const float drop = a_freeFallFrames > 0 ? 0.5f * 686.5f * elapsed * elapsed : (step < 40 ? a_speed * kFrameTime * static_cast<float>(step + 1) : a_speed * kFrameTime * 40.0f);
			const Vec3 offset{ 0.0f, -drop, 0.0f };
			scene.driver.translation = offset;
			const ContactGpuTest::ContactSceneGpu contact = ContactGpuTest::BuildContactScene(a_gpu.device.Get(), scene);
			std::vector<std::pair<std::uint32_t, Vec3>> pins;
			for (std::uint32_t index = 0; index < a_pinnedRows * columns; ++index)
				pins.emplace_back(index, start[index].position + offset);
			frame.pins = &pins;
			std::vector<ClothSwing> swings;
			if (a_swing > 0.0f) {
				for (std::uint32_t index = a_pinnedRows * columns; index < rows * columns; ++index)
					swings.push_back({ index, start[index].position + offset, std::min(a_radiusCap, a_swing * spacing * static_cast<float>(index / columns - (a_pinnedRows - 1))) });
			}
			frame.swings = &swings;
			REQUIRE(solver.Dispatch(std::vector<ClothGpuSolver::FrameClaim>{ frame }, contact.contact));
			const std::vector<ClothGpu::Particle> particles = ReadClaim(solver, 73);
			float hem = 0.0f;
			for (std::uint32_t column = 0; column < columns; ++column)
				hem += (particles[(rows - 1) * columns + column].position[1] - particles[column].position[1]) / static_cast<float>(columns);
			result.hemHeight = hem / (spacing * static_cast<float>(rows - 1));
			for (std::uint32_t row = 5; row < 21; ++row) {
				for (std::uint32_t column = 0; column < columns; ++column) {
					const std::size_t index = row * columns + column;
					if (particles[index].inverseMass > 0.0f)
						result.highestLift = std::max(result.highestLift, particles[index].position[1] - (start[index].position.y + offset.y));
				}
			}
			for (const ClothGpu::Particle& particle : particles) {
				if (!(particle.inverseMass > 0.0f))
					continue;
				const Vec3 body = Vec3{ particle.position[0], particle.position[1], particle.position[2] } - offset;
				if (std::abs(body.x) < torso.halfExtents.x && body.y > -90.0f && body.y < 0.0f)
					result.deepestInFront = std::max(result.deepestInFront, -body.z);
			}
		}
		return result;
	}

	struct StrideCloakSetup
	{
		std::uint32_t pinnedRows{ 3 };
		float swing{ 0.6f };
		float airDrag{ 0.0f };
		std::uint32_t gradeRows{ 0 };  ///< rows below the collar whose particles are heavier, fading to 1
		float heaviest{ 0.2f };        ///< inverse mass of the first graded row
		float radiusCap{ 1.0e9f };
		float frameInheritance{};
		float bendCompliance{ 7.0e-4f };
		float damping{ 0.8f };
		float swayAmplitude{ 8.0f };
		float twistDegrees{ 12.0f };
		float strideHertz{ 2.0f };
		float speed{ 400.0f };
		std::uint32_t substeps{ 4 };
		std::uint32_t iterations{ 6 };
	};

	struct StrideCloak
	{
		int mostFolded{};
		float meanFolded{};
		float meanCrossings{};
		float meanHemBack{};      ///< How far the hem stands behind the body on average.
		float meanFoldSeconds{};  ///< How long a cell stays folded once it folds, averaged over every fold.
		float longestFoldSeconds{};
		float stuckShare{};  ///< The share of folded cell-frames spent in folds that last half a second or more.
		int mostCreased{};
		float meanCreased{};
		float meanOnBoundary{};
		float deepestInFront{};
	};

	StrideCloak RunStrideCloak(WarpDevice& a_gpu, const StrideCloakSetup& a_setup)
	{
		constexpr std::uint32_t columns = 16;
		constexpr std::uint32_t rows = 28;
		constexpr float spacing = 3.5f;
		constexpr float pi = 3.14159265f;
		ClothSolverMesh mesh = BuildHangingSheet(columns, rows, spacing, 1.0f, 0.0f);
		for (std::uint32_t index = 0; index < a_setup.pinnedRows * columns; ++index)
			mesh.particles[index].inverseMass = 0.0f;
		AddBendEdges(mesh, columns, rows, a_setup.bendCompliance);
		for (std::uint32_t row = 0; row + 1 < rows; ++row) {
			for (std::uint32_t column = 0; column + 1 < columns; ++column) {
				const std::uint32_t first = row * columns + column;
				mesh.triangles.push_back({ first, first + 1, first + columns });
				mesh.triangles.push_back({ first + 1, first + columns + 1, first + columns });
			}
		}
		for (std::uint32_t row = a_setup.pinnedRows; row < a_setup.pinnedRows + a_setup.gradeRows && row < rows; ++row) {
			const float fade = static_cast<float>(row - a_setup.pinnedRows) / static_cast<float>(a_setup.gradeRows);
			for (std::uint32_t column = 0; column < columns; ++column)
				mesh.particles[row * columns + column].inverseMass = a_setup.heaviest + (1.0f - a_setup.heaviest) * fade;
		}
		for (ClothParticle& particle : mesh.particles) {
			particle.position = particle.position + Vec3{ -0.5f * spacing * (columns - 1), 0.0f, 14.0f };
			particle.previous = particle.position;
		}
		Collider torso;
		torso.type = Collider::Type::Ellipsoid;
		torso.driverIndex = 0;
		torso.center = { 0.0f, -40.0f, 0.0f };
		torso.halfExtents = { 22.0f, 50.0f, 12.0f };
		ContactGpuTest::Scene scene;
		scene.colliders = { torso };
		scene.contactSkin = 0.0f;
		const std::vector<ClothParticle> start = mesh.particles;

		ClothGpuSolver solver;
		std::string reason;
		REQUIRE(solver.AddClaim(74, mesh, reason));
		ClothGpuSolver::FrameClaim frame;
		frame.token = 74;
		frame.settings.damping = a_setup.damping;
		frame.settings.substeps = a_setup.substeps;
		frame.settings.iterations = a_setup.iterations;
		frame.settings.gravity = { 0.0f, -686.5f, 0.0f };
		frame.settings.airDrag = a_setup.airDrag;
		frame.settings.frameInheritance = a_setup.frameInheritance;
		frame.deltaTime = kFrameTime;
		frame.particleRadius = 1.5f;
		frame.treeSlot = 0u;
		StrideCloak result;
		constexpr int frames = 120;
		constexpr int settle = 20;
		int foldedSum = 0;
		int crossingSum = 0;
		int boundarySum = 0;
		int creaseSum = 0;
		float hemSum = 0.0f;
		std::vector<int> foldRuns((rows - 1) * (columns - 1), 0);
		std::vector<int> finishedRuns;
		for (int step = 0; step < frames; ++step) {
			const float time = static_cast<float>(step) * kFrameTime;
			const float phase = 2.0f * pi * a_setup.strideHertz * time;
			const Vec3 offset{ a_setup.swayAmplitude * std::sin(phase), 0.0f, -a_setup.speed * time };
			const Quat rotation = FromAxisAngle({ 0.0f, 1.0f, 0.0f }, a_setup.twistDegrees * pi / 180.0f * std::sin(phase + 1.0f));
			scene.driver.rotation = rotation;
			scene.driver.translation = offset;
			const ContactGpuTest::ContactSceneGpu contact = ContactGpuTest::BuildContactScene(a_gpu.device.Get(), scene);
			std::vector<std::pair<std::uint32_t, Vec3>> pins;
			for (std::uint32_t index = 0; index < a_setup.pinnedRows * columns; ++index)
				pins.emplace_back(index, rotation.Rotate(start[index].position) + offset);
			frame.pins = &pins;
			std::vector<ClothSwing> swings;
			std::vector<Vec3> targets(rows * columns);
			for (std::uint32_t index = 0; index < rows * columns; ++index)
				targets[index] = rotation.Rotate(start[index].position) + offset;
			if (a_setup.swing > 0.0f) {
				for (std::uint32_t index = a_setup.pinnedRows * columns; index < rows * columns; ++index) {
					ClothSwing entry{ index, targets[index], std::min(a_setup.radiusCap, a_setup.swing * spacing * static_cast<float>(index / columns - (a_setup.pinnedRows - 1))) };
					swings.push_back(entry);
				}
			}
			frame.swings = &swings;
			REQUIRE(solver.Dispatch(std::vector<ClothGpuSolver::FrameClaim>{ frame }, contact.contact));
			if (step < settle)
				continue;
			const Quat inverse = Conjugate(rotation);
			const std::vector<ClothGpu::Particle> particles = ReadClaim(solver, 74);
			const auto world = [&](std::size_t a_index) {
				return Vec3{ particles[a_index].position[0], particles[a_index].position[1], particles[a_index].position[2] };
			};
			const auto local = [&](std::size_t a_index) { return inverse.Rotate(world(a_index) - offset); };
			int folded = 0;
			for (std::size_t row = 0; row + 1 < rows; ++row) {
				for (std::size_t column = 0; column + 1 < columns; ++column) {
					const std::size_t first = row * columns + column;
					int& run = foldRuns[row * (columns - 1) + column];
					if (Cross(local(first + 1) - local(first), local(first + columns) - local(first)).z > 0.0f) {
						++folded;
						++run;
					} else if (run > 0) {
						finishedRuns.push_back(run);
						run = 0;
					}
				}
			}
			const int creased = CountCreases(particles, rows, columns);
			for (std::size_t column = 0; column < columns; ++column)
				hemSum += local((rows - 1) * columns + column).z / static_cast<float>(columns);
			result.mostCreased = std::max(result.mostCreased, creased);
			creaseSum += creased;
			result.mostFolded = std::max(result.mostFolded, folded);
			foldedSum += folded;
			int crossings = 0;
			for (std::size_t first = 0; first < particles.size(); ++first) {
				for (std::size_t second = first + 1; second < particles.size(); ++second) {
					const int rowGap = static_cast<int>(second / columns) - static_cast<int>(first / columns);
					const int columnGap = std::abs(static_cast<int>(second % columns) - static_cast<int>(first % columns));
					if (rowGap <= 2 && columnGap <= 2)
						continue;
					if (Length(world(first) - world(second)) < 0.5f * spacing)
						++crossings;
				}
			}
			crossingSum += crossings;
			for (const ClothSwing& entry : swings) {
				if (Length(world(entry.index) - entry.target) >= 0.98f * entry.radius)
					++boundarySum;
			}
			for (std::size_t index = 0; index < particles.size(); ++index) {
				const Vec3 body = local(index);
				if (particles[index].inverseMass > 0.0f && std::abs(body.x) < torso.halfExtents.x && body.y > -90.0f && body.y < 0.0f)
					result.deepestInFront = std::max(result.deepestInFront, -body.z);
			}
		}
		const float counted = static_cast<float>(frames - settle);
		result.meanFolded = static_cast<float>(foldedSum) / counted;
		result.meanCrossings = static_cast<float>(crossingSum) / counted;
		result.meanCreased = static_cast<float>(creaseSum) / counted;
		result.meanHemBack = hemSum / counted;
		for (const int run : foldRuns) {
			if (run > 0)
				finishedRuns.push_back(run);
		}
		constexpr int stuckFrames = 30;
		int totalFrames = 0;
		int stuckFramesTotal = 0;
		int longest = 0;
		for (const int run : finishedRuns) {
			totalFrames += run;
			longest = std::max(longest, run);
			if (run >= stuckFrames)
				stuckFramesTotal += run;
		}
		if (!finishedRuns.empty())
			result.meanFoldSeconds = static_cast<float>(totalFrames) / static_cast<float>(finishedRuns.size()) * kFrameTime;
		result.longestFoldSeconds = static_cast<float>(longest) * kFrameTime;
		if (totalFrames > 0)
			result.stuckShare = static_cast<float>(stuckFramesTotal) / static_cast<float>(totalFrames);
		result.meanOnBoundary = static_cast<float>(boundarySum) / counted;
		return result;
	}
}

TEST_CASE("A cloak's hem stays unfolded through a fast turn and the turn back when the rig's swing limit holds it", "[smpphysics][clothhost][turning]")
{
	WarpDevice gpu;
	constexpr float pi = 3.14159265f;
	constexpr float rigSwing = 0.6f;
	for (const float degreesPerSecond : { 180.0f, 360.0f, 720.0f }) {
		for (const bool reverse : { false, true }) {
			const float yawRate = degreesPerSecond * pi / 180.0f;
			const TurningCloak limited = TurnCloak(gpu, yawRate, 30, reverse, rigSwing);
			WARN(degreesPerSecond << " deg/s" << (reverse ? " and back" : "") << ": folded cells " << limited.mostFolded << " final " << limited.finalFolded
			                      << ", deepest in front " << limited.deepestInFront);
			CHECK(limited.mostFolded <= 10);
			CHECK(limited.finalFolded == 0);
			CHECK(limited.deepestInFront < 2.0f);
		}
	}
	const TurningCloak unlimited = TurnCloak(gpu, 2.0f * pi, 30, true, 0.0f);
	const TurningCloak limited = TurnCloak(gpu, 2.0f * pi, 30, true, rigSwing);
	CHECK(unlimited.mostFolded > limited.mostFolded + 20);
}

TEST_CASE("A cloak pinned only at its collar billows up the length of its back in a fall", "[smpphysics][clothhost][falling]")
{
	WarpDevice gpu;
	const FallingCloak wholeBack = FallCloak(gpu, 21, 0.6f, 1500.0f);
	const FallingCloak collar = FallCloak(gpu, 3, 0.6f, 1500.0f);
	WARN("whole back pinned: lift " << wholeBack.highestLift << ", in front " << wholeBack.deepestInFront);
	WARN("collar pinned: lift " << collar.highestLift << ", in front " << collar.deepestInFront);
	CHECK(wholeBack.highestLift < 0.5f);
	CHECK(collar.highestLift > 3.0f);
	CHECK(collar.deepestInFront < 2.0f);
}

TEST_CASE("The cloth host matches the CPU solve with air pressure on a hanging sheet", "[smpphysics][clothhost]")
{
	WarpDevice gpu;
	const std::uint32_t columns = 8;
	const std::uint32_t rows = 16;
	ClothSolverMesh cpu = BuildHangingSheet(columns, rows, 3.5f, 1.0f, 0.0f);
	for (std::uint32_t index = 0; index < columns; ++index)
		cpu.particles[index].inverseMass = 0.0f;
	for (ClothParticle& particle : cpu.particles) {
		particle.position.z = -0.4f * particle.position.y;
		particle.previous = particle.position;
	}
	for (std::uint32_t row = 0; row + 1 < rows; ++row) {
		for (std::uint32_t column = 0; column + 1 < columns; ++column) {
			const std::uint32_t first = row * columns + column;
			cpu.triangles.push_back({ first, first + 1, first + columns });
			cpu.triangles.push_back({ first + 1, first + columns + 1, first + columns });
		}
	}
	ClothSettings settings;
	settings.gravity = { 0.0f, -686.5f, 0.0f };
	settings.wind = { 0.0f, 0.0f, 60.0f };
	settings.windFactor = 1.0f;
	settings.damping = 0.3f;
	settings.substeps = 4;
	settings.iterations = 6;
	settings.airDrag = kClothAirDrag * 40.0f;

	ClothGpuSolver solver;
	std::string reason;
	REQUIRE(solver.AddClaim(75, cpu, reason));
	ClothGpuSolver::FrameClaim frame;
	frame.token = 75;
	frame.settings = settings;
	frame.deltaTime = kFrameTime;
	ClothSolverMesh noAir = cpu;
	ClothSettings noAirSettings = settings;
	noAirSettings.airDrag = 0.0f;
	for (int step = 0; step < 6; ++step) {
		StepCloth(cpu, settings, kFrameTime, ClothSolveMode::Colored);
		StepCloth(noAir, noAirSettings, kFrameTime, ClothSolveMode::Colored);
		REQUIRE(solver.Dispatch(std::vector<ClothGpuSolver::FrameClaim>{ frame }));
	}
	float separation = 0.0f;
	for (std::size_t index = 0; index < cpu.particles.size(); ++index)
		separation = std::max(separation, Length(cpu.particles[index].position - noAir.particles[index].position));
	CHECK(separation > 2.0f);
	CHECK(MaxPositionDifference(cpu, ReadClaim(solver, 75)) < 0.2f * separation);
}

TEST_CASE("Probe: a cloak running with a stride sway", "[.][smpphysics][clothhost][stride-probe]")
{
	WarpDevice gpu;
	const auto report = [&](const char* a_label, const StrideCloakSetup& a_setup) {
		const StrideCloak run = RunStrideCloak(gpu, a_setup);
		WARN(a_label << ": creases max " << run.mostCreased << " mean " << run.meanCreased << "; fold lasts mean " << run.meanFoldSeconds << " s, longest " << run.longestFoldSeconds << " s, stuck share " << run.stuckShare << "; hem back " << run.meanHemBack << "; folded max " << run.mostFolded << " mean " << run.meanFolded << ", crossings " << run.meanCrossings << ", on boundary " << run.meanOnBoundary << ", in front " << run.deepestInFront);
	};
	StrideCloakSetup base;
	report("base", base);
	StrideCloakSetup air = base;
	air.airDrag = kClothAirDrag;
	report("air on", air);
	StrideCloakSetup whole = base;
	whole.pinnedRows = 21;
	report("whole back pinned", whole);
	StrideCloakSetup carried = air;
	carried.frameInheritance = 0.75f;
	report("air on, frame inheritance 0.75", carried);
	StrideCloakSetup graded = base;
	graded.gradeRows = 8;
	graded.heaviest = 0.1f;
	report("graded mass", graded);
}

namespace
{
	constexpr float kProbeFrameInheritance = 0.75f;
}

TEST_CASE("A cloak that takes its pins' motion along stays unfolded through a run stride", "[smpphysics][clothhost]")
{
	WarpDevice gpu;
	StrideCloakSetup setup;
	setup.airDrag = kClothAirDrag;
	const StrideCloak adrift = RunStrideCloak(gpu, setup);
	setup.frameInheritance = kProbeFrameInheritance;
	const StrideCloak carried = RunStrideCloak(gpu, setup);
	REQUIRE(adrift.meanFolded > 5.0f);
	REQUIRE(carried.meanFolded < 1.5f);
	REQUIRE(carried.meanCrossings < 0.5f);
	REQUIRE(carried.deepestInFront < 2.0f);
	const FallingCloak fall = FallCloak(gpu, 3, 0.6f, 1500.0f, kClothAirDrag, 1.0e9f, kProbeFrameInheritance);
	const FallingCloak free = FallCloak(gpu, 3, 0.6f, 1500.0f, kClothAirDrag);
	REQUIRE(fall.highestLift > 0.9f * free.highestLift);
}

namespace
{
	struct AboutFaceSetup
	{
		float turnSeconds{ 0.2f };
		float speedBefore{ 300.0f };
		float speedAfter{ 300.0f };
		bool facing{};  ///< Whether the solver knows which way the wearer faces.
		float turnDegrees{ 180.0f };
	};

	struct AboutFaceResult
	{
		float mostInFront{};     ///< The largest share of the free cloth in front of the body in any frame after the turn starts.
		float secondsInFront{};  ///< How long more than a fifth of it was there.
		float fastest{};         ///< The fastest free particle after the turn starts, in units per second.
		float mostStrain{};      ///< The most stretched cloth edge, averaged over the last second.
		float hemBack{};         ///< How far the hem trails behind the body in the last second.
		float hemBackBefore{};   ///< The same just before the turn.
	};

	/** @brief Runs a cloak's wearer, turns it round and runs it on. */
	AboutFaceResult AboutFace(WarpDevice& a_gpu, const AboutFaceSetup& a_setup)
	{
		constexpr std::uint32_t columns = 16;
		constexpr std::uint32_t rows = 24;
		constexpr std::uint32_t pinned = 3 * columns;
		constexpr float spacing = 3.5f;
		constexpr float pi = 3.14159265f;
		ClothSolverMesh mesh = BuildHangingSheet(columns, rows, spacing, 1.0f, 0.0f);
		for (std::uint32_t index = 0; index < pinned; ++index)
			mesh.particles[index].inverseMass = 0.0f;
		AddBendEdges(mesh, columns, rows, 5.0e-5f);
		for (std::uint32_t row = 0; row + 1 < rows; ++row) {
			for (std::uint32_t column = 0; column + 1 < columns; ++column) {
				const std::uint32_t first = row * columns + column;
				mesh.triangles.push_back({ first, first + 1, first + columns });
				mesh.triangles.push_back({ first + 1, first + columns + 1, first + columns });
			}
		}
		for (ClothParticle& particle : mesh.particles) {
			particle.position = particle.position + Vec3{ -0.5f * spacing * (columns - 1), 0.0f, 14.0f };
			particle.previous = particle.position;
		}
		Collider torso;
		torso.type = Collider::Type::Ellipsoid;
		torso.driverIndex = 0;
		torso.center = { 0.0f, -40.0f, 0.0f };
		torso.halfExtents = { 22.0f, 50.0f, 12.0f };
		ContactGpuTest::Scene scene;
		scene.colliders = { torso };
		scene.contactSkin = 0.0f;
		const std::vector<ClothParticle> start = mesh.particles;
		ClothGpuSolver solver;
		std::string reason;
		REQUIRE(solver.AddClaim(76, mesh, reason));
		ClothGpuSolver::FrameClaim frame;
		frame.token = 76;
		frame.settings.damping = 0.5f;
		frame.settings.substeps = 4;
		frame.settings.iterations = 4;
		frame.settings.gravity = { 0.0f, -686.5f, 0.0f };
		frame.settings.airDrag = kClothAirDrag;
		frame.deltaTime = kFrameTime;
		frame.particleRadius = 1.5f;
		frame.treeSlot = 0u;
		constexpr int before = 60;
		constexpr int after = 180;
		Vec3 offset{};
		AboutFaceResult result;
		for (int step = 0; step < before + after; ++step) {
			const float turned = std::clamp(static_cast<float>(step - before) * kFrameTime / a_setup.turnSeconds, 0.0f, 1.0f);
			const Quat rotation = FromAxisAngle({ 0.0f, 1.0f, 0.0f }, turned * a_setup.turnDegrees * pi / 180.0f);
			const float speed = step < before ? a_setup.speedBefore : a_setup.speedAfter;
			offset = offset + rotation.Rotate({ 0.0f, 0.0f, -speed * kFrameTime });
			scene.driver.rotation = rotation;
			scene.driver.translation = offset;
			const ContactGpuTest::ContactSceneGpu contact = ContactGpuTest::BuildContactScene(a_gpu.device.Get(), scene);
			std::vector<std::pair<std::uint32_t, Vec3>> pins;
			for (std::uint32_t index = 0; index < pinned; ++index)
				pins.emplace_back(index, rotation.Rotate(start[index].position) + offset);
			frame.pins = &pins;
			if (a_setup.facing)
				frame.settings.facing = { offset, rotation.Rotate({ 0.0f, 0.0f, 1.0f }) };
			REQUIRE(solver.Dispatch(std::vector<ClothGpuSolver::FrameClaim>{ frame }, contact.contact));
			if (step + 1 < before)
				continue;
			const std::vector<ClothGpu::Particle> particles = ReadClaim(solver, 76);
			int front = 0;
			for (std::size_t index = pinned; index < particles.size(); ++index) {
				front += Conjugate(rotation).Rotate(ParticlePosition(particles[index]) - offset).z < 0.0f;
				if (step >= before)
					result.fastest = std::max(result.fastest, Length(Vec3{ particles[index].velocity[0], particles[index].velocity[1], particles[index].velocity[2] }));
			}
			float hemBack = 0.0f;
			for (std::size_t index = particles.size() - columns; index < particles.size(); ++index)
				hemBack += Conjugate(rotation).Rotate(ParticlePosition(particles[index]) - offset).z / static_cast<float>(columns);
			if (step < before) {
				result.hemBackBefore = hemBack;
				continue;
			}
			const float share = static_cast<float>(front) / static_cast<float>(particles.size() - pinned);
			result.mostInFront = std::max(result.mostInFront, share);
			result.secondsInFront += share > 0.2f ? kFrameTime : 0.0f;
			if (step >= before + after - 60) {
				result.hemBack += hemBack / 60.0f;
				ClothGpu::Unpack(particles, mesh);
				result.mostStrain += MaxEdgeStrain(mesh) / 60.0f;
			}
		}
		return result;
	}
}

TEST_CASE("The cloth host turns lagging cloth back as the CPU solve does", "[smpphysics][clothhost]")
{
	WarpDevice gpu;
	constexpr std::uint32_t columns = 8;
	constexpr std::uint32_t rows = 16;
	const float away = GENERATE(14.0f, -14.0f);
	const Vec3 carry = GENERATE(Vec3{}, Vec3{ 120.0f, 0.0f, -300.0f });
	CAPTURE(away, carry.z);
	ClothSolverMesh cpu = BuildHangingSheet(columns, rows, 3.5f, 1.0f, 0.0f);
	for (ClothParticle& particle : cpu.particles) {
		particle.position = particle.position + Vec3{ -0.5f * 3.5f * (columns - 1), 0.0f, away };
		particle.previous = particle.position;
	}
	const Vec3 hem = cpu.particles[columns * rows - 1].position;
	ClothGpuSolver solver;
	std::string reason;
	REQUIRE(solver.AddClaim(77, cpu, reason));
	ClothGpuSolver::FrameClaim frame;
	frame.token = 77;
	frame.deltaTime = kFrameTime;
	frame.settings.gravity = { 0.0f, -686.5f, 0.0f };
	frame.settings.damping = 0.5f;
	frame.settings.substeps = 4;
	frame.settings.iterations = 4;
	frame.settings.facing = { { 0.0f, 0.0f, 0.0f }, { 1.0f, 0.0f, 0.0f }, carry };
	for (int step = 0; step < 4; ++step) {
		StepCloth(cpu, frame.settings, kFrameTime, ClothSolveMode::Colored);
		REQUIRE(solver.Dispatch(std::vector<ClothGpuSolver::FrameClaim>{ frame }));
	}
	CHECK(cpu.particles[columns * rows - 1].position.x > hem.x + 1.0f);
	CHECK(MaxPositionDifference(cpu, ReadClaim(solver, 77)) < 0.05f);
}

TEST_CASE("A cloak does not stay in front of a wearer who turned round, and trails a straight run as freely as before", "[smpphysics][clothhost]")
{
	WarpDevice gpu;
	float freeSeconds = 0.0f;
	float heldSeconds = 0.0f;
	for (const float turnSeconds : { 0.1f, 0.2f, 0.3f, 0.4f }) {
		for (const float after : { 0.0f, 300.0f }) {
			AboutFaceSetup setup;
			setup.turnSeconds = turnSeconds;
			setup.speedAfter = after;
			freeSeconds += AboutFace(gpu, setup).secondsInFront;
			setup.facing = true;
			const AboutFaceResult held = AboutFace(gpu, setup);
			heldSeconds += held.secondsInFront;
			INFO("turn " << turnSeconds << " s, then " << after << ": in front for " << held.secondsInFront << " s, hem back " << held.hemBack);
			CHECK(held.secondsInFront < 1.0f);
			CHECK(held.hemBack > 0.0f);
		}
	}
	INFO("in front for " << heldSeconds << " s in all, " << freeSeconds << " s without a facing");
	CHECK(heldSeconds < 0.5f * freeSeconds);

	AboutFaceSetup straight;
	straight.turnDegrees = 0.0f;
	const AboutFaceResult loose = AboutFace(gpu, straight);
	straight.facing = true;
	const AboutFaceResult kept = AboutFace(gpu, straight);
	CHECK(kept.hemBack == loose.hemBack);
	CHECK(kept.fastest == loose.fastest);
}

TEST_CASE("Probe: a cloak whose wearer turns round at a run", "[.][smpphysics][clothhost][aboutface]")
{
	WarpDevice gpu;
	for (const bool facing : { false, true }) {
		for (const float turnSeconds : { 0.05f, 0.1f, 0.2f, 0.3f, 0.4f }) {
			for (const auto& [before, after] : { std::pair{ 0.0f, 0.0f }, std::pair{ 300.0f, 0.0f }, std::pair{ 300.0f, 300.0f }, std::pair{ 0.0f, 300.0f } }) {
				AboutFaceSetup setup;
				setup.turnSeconds = turnSeconds;
				setup.speedBefore = before;
				setup.speedAfter = after;
				setup.facing = facing;
				const AboutFaceResult result = AboutFace(gpu, setup);
				std::cout << std::format("ABOUTFACE facing {} turn {} s run {} then {}: in front {:.2f} for {:.2f} s, fastest {:.0f}, strain {:.2f}, hem back {:.1f} then {:.1f}\n",
					facing, turnSeconds, before, after, result.mostInFront, result.secondsInFront, result.fastest, result.mostStrain, result.hemBackBefore, result.hemBack);
			}
		}
	}
}

TEST_CASE("Probe: how far the swing limit and air drag let a cloak lift and fold", "[.][smpphysics][clothhost][physical-probe]")
{
	WarpDevice gpu;
	constexpr float pi = 3.14159265f;
	for (const float swing : { 0.6f, 0.0f }) {
		for (const float bend : { 7.0e-4f, 1.0e-4f, 5.0e-5f, 2.0e-5f, 0.0f }) {
			if (swing > 0.0f && bend != 7.0e-4f)
				continue;
			StrideCloakSetup setup;
			setup.swing = swing;
			setup.airDrag = kClothAirDrag;
			setup.bendCompliance = bend;
			const StrideCloak stride = RunStrideCloak(gpu, setup);
			std::ostringstream line;
			line << "swing " << swing << " bend " << bend << ": stride creases " << stride.meanCreased << "/" << stride.mostCreased << " hem back " << stride.meanHemBack << " in front " << stride.deepestInFront;
			for (const float degreesPerSecond : { 360.0f, 720.0f }) {
				const TurningCloak turn = TurnCloak(gpu, degreesPerSecond * pi / 180.0f, 30, true, swing, kClothAirDrag, bend);
				line << " | turn " << degreesPerSecond << ": creases " << turn.mostCreased << " final " << turn.finalCreased << " inside " << turn.deepestInside;
			}
			WARN(line.str());
		}
	}
}

TEST_CASE("A cloth too large for group memory steps, and the small one beside it moves as it does alone", "[smpphysics][clothhost]")
{
	WarpDevice gpu;
	const ClothSolverMesh smallSheet = BuildHangingSheet(6, 10, 0.1f, 1.0f, 0.0f);
	const ClothSolverMesh largeSheet = BuildHangingSheet(40, 40, 0.1f, 1.0f, 0.0f);
	REQUIRE(smallSheet.particles.size() <= ClothGpu::kClothLocalParticles);
	REQUIRE(largeSheet.particles.size() > ClothGpu::kClothLocalParticles);
	ClothGpuSolver alone;
	ClothGpuSolver together;
	std::string reason;
	REQUIRE(alone.AddClaim(1, smallSheet, reason));
	REQUIRE(together.AddClaim(1, smallSheet, reason));
	REQUIRE(together.AddClaim(2, largeSheet, reason));
	ClothGpuSolver::FrameClaim frame;
	frame.token = 1;
	frame.settings.substeps = 4;
	frame.settings.iterations = 4;
	frame.settings.gravity = { 3.0f, -9.8f, 1.0f };
	frame.deltaTime = kFrameTime;
	ClothGpuSolver::FrameClaim largeFrame = frame;
	largeFrame.token = 2;
	for (int step = 0; step < 30; ++step) {
		REQUIRE(alone.Dispatch(std::vector<ClothGpuSolver::FrameClaim>{ frame }));
		REQUIRE(together.Dispatch(std::vector<ClothGpuSolver::FrameClaim>{ frame, largeFrame }));
	}
	const std::vector<ClothGpu::Particle> fast = ReadClaim(alone, 1);
	const std::vector<ClothGpu::Particle> slow = ReadClaim(together, 1);
	REQUIRE(fast.size() == slow.size());
	float worst = 0.0f;
	for (std::size_t index = 0; index < fast.size(); ++index)
		worst = std::max(worst, Length(ParticlePosition(fast[index]) - ParticlePosition(slow[index])));
	CHECK(worst < 1e-4f);
	CHECK(Length(ParticlePosition(fast.back()) - smallSheet.particles.back().position) > 0.01f);
	CHECK(MaxPositionDifference(largeSheet, ReadClaim(together, 2)) > 0.01f);
}

namespace
{
	/** @brief An ellipsoid of one-sided triangles facing outward, in the density of a worn body mesh. */
	SkinnedSurface BodySurface(Vec3 a_centre, Vec3 a_radii, std::uint32_t a_rings, std::uint32_t a_segments)
	{
		SkinnedSurface surface = BoxSurface("body", a_centre, a_centre + Vec3{ 1.0f, 1.0f, 1.0f });
		const SkinnedVertex pattern = surface.vertices.front();
		surface.vertices.clear();
		surface.indices.clear();
		for (std::uint32_t ring = 0; ring <= a_rings; ++ring) {
			const float polar = 3.14159265f * static_cast<float>(ring) / static_cast<float>(a_rings);
			for (std::uint32_t segment = 0; segment < a_segments; ++segment) {
				const float around = 6.2831853f * static_cast<float>(segment) / static_cast<float>(a_segments);
				SkinnedVertex vertex = pattern;
				vertex.position = a_centre + Vec3{ a_radii.x * std::sin(polar) * std::cos(around), a_radii.y * std::cos(polar), a_radii.z * std::sin(polar) * std::sin(around) };
				surface.vertices.push_back(vertex);
			}
		}
		for (std::uint32_t ring = 0; ring < a_rings; ++ring) {
			for (std::uint32_t segment = 0; segment < a_segments; ++segment) {
				const std::uint32_t next = (segment + 1u) % a_segments;
				const std::uint32_t a = ring * a_segments + segment;
				const std::uint32_t b = ring * a_segments + next;
				const std::uint32_t c = a + a_segments;
				const std::uint32_t d = b + a_segments;
				for (const std::uint32_t index : { a, b, c, b, d, c })
					surface.indices.push_back(index);
			}
		}
		surface.contactPenetration = 1.0f;
		return surface;
	}

	/** @brief A game-sized cloak: 22 x 31 particles with the top 12 rows pinned, bend edges and air drag, over a torso and a quiver. */
	struct BenchCloak
	{
		ClothSolverMesh mesh;
		std::vector<std::pair<std::uint32_t, Vec3>> pins;
		ContactGpuTest::Scene scene;

		explicit BenchCloak(std::uint32_t a_rows)
		{
			constexpr std::uint32_t columns = 22;
			constexpr float spacing = 3.0f;
			mesh = BuildHangingSheet(columns, a_rows, spacing, 1.0f, 0.0f);
			AddBendEdges(mesh, columns, a_rows, 1.0e-6f);
			for (std::uint32_t index = 0; index < mesh.particles.size(); ++index) {
				ClothParticle& particle = mesh.particles[index];
				particle.position = particle.position + Vec3{ -0.5f * spacing * (columns - 1), 0.0f, 14.0f };
				particle.previous = particle.position;
				if (index < columns * 12u) {
					particle.inverseMass = 0.0f;
					pins.emplace_back(index, particle.position);
				}
			}
			Collider torso;
			torso.type = Collider::Type::Ellipsoid;
			torso.driverIndex = 0;
			torso.center = { 0.0f, -40.0f, 0.0f };
			torso.halfExtents = { 22.0f, 50.0f, 12.0f };
			scene.colliders = { torso };
			scene.surfaces = { BodySurface({ 0.0f, -40.0f, 0.0f }, { 22.0f, 50.0f, 12.0f }, 50, 60), BoxSurface("quiver", { -7.0f, -40.0f, 15.0f }, { 7.0f, 8.0f, 29.0f }) };
			scene.contactSkin = 0.0f;
		}

		[[nodiscard]] ClothGpuSolver::FrameClaim Frame(std::uint64_t a_token) const
		{
			ClothGpuSolver::FrameClaim frame;
			frame.token = a_token;
			frame.settings.damping = 0.5f;
			frame.settings.substeps = 4;
			frame.settings.iterations = 4;
			frame.settings.airDrag = 0.002f;
			frame.settings.gravity = { 0.0f, -686.5f, 0.0f };
			frame.deltaTime = kFrameTime;
			frame.particleRadius = 1.5f;
			if (std::getenv("GPUSMP_BENCH_FACING"))
				frame.settings.facing = { {}, { 0.0f, 0.0f, 1.0f } };
			frame.treeSlot = std::getenv("GPUSMP_BENCH_NO_CONTACT") ? GpuRig::kNoTree : 0u;
			frame.pins = &pins;
			return frame;
		}
	};
}

TEST_CASE("Bench: the cloth solve on the graphics card against another shader folder", "[.][clothbench]")
{
	const char* baseline = std::getenv("GPUSMP_BENCH_BASELINE");
	REQUIRE(baseline);
	WarpDevice gpu;
	const D3D_FEATURE_LEVEL levels[] = { D3D_FEATURE_LEVEL_11_0 };
	RigidGpuTest::GpuDevice hardware;
	REQUIRE(D3D11CreateDevice(nullptr, D3D_DRIVER_TYPE_HARDWARE, nullptr, 0, levels, 1, D3D11_SDK_VERSION, hardware.device.GetAddressOf(), nullptr, hardware.context.GetAddressOf()) == S_OK);
	globals::d3d::device = hardware.device.Get();
	globals::d3d::context = hardware.context.Get();
	const ShaderRootRestore restore;
	const BenchCloak cloak(31);
	const ContactGpuTest::ContactSceneGpu contact = ContactGpuTest::BuildContactScene(hardware.device.Get(), cloak.scene);
	const RigidGpuTest::GpuTimer timer(hardware);
	for (const std::uint64_t count : { 1u, 3u, 12u }) {
		std::array<ClothGpuSolver, 2> solvers;
		std::array<std::vector<double>, 2> times;
		std::vector<ClothGpuSolver::FrameClaim> frames;
		for (std::uint64_t token = 1; token <= count; ++token)
			frames.push_back(cloak.Frame(token));
		for (std::size_t arm = 0; arm < solvers.size(); ++arm) {
			Util::SetShaderRoot(arm == 0 ? std::filesystem::path(baseline).wstring() : restore.root);
			std::string reason;
			for (const auto& frame : frames)
				REQUIRE(solvers[arm].AddClaim(frame.token, cloak.mesh, reason));
			REQUIRE(solvers[arm].Dispatch(frames, contact.contact));
		}
		for (int step = 0; step < 600; ++step) {
			for (std::size_t turn = 0; turn < 2; ++turn) {
				const std::size_t arm = (turn + static_cast<std::size_t>(step)) % 2;
				timer.Begin();
				REQUIRE(solvers[arm].Dispatch(frames, contact.contact));
				times[arm].push_back(timer.End());
			}
		}
		float worst = 0.0f;
		const auto before = ReadClaim(solvers[0], 1);
		const auto after = ReadClaim(solvers[1], 1);
		for (std::size_t index = 0; index < before.size(); ++index)
			worst = std::max(worst, Length(ParticlePosition(before[index]) - ParticlePosition(after[index])));
		for (auto& samples : times)
			std::ranges::sort(samples);
		const auto at = [&](std::size_t a_arm, double a_share) { return times[a_arm][static_cast<std::size_t>(a_share * static_cast<double>(times[a_arm].size() - 1))]; };
		std::cout << std::format("BENCH {} cloaks: baseline median {:.3f} p10 {:.3f} ms, new median {:.3f} p10 {:.3f} ms, largest difference {:.4f} units\n", count, at(0, 0.5), at(0, 0.1), at(1, 0.5), at(1, 0.1), worst);
	}
}

TEST_CASE("Probe: how few substeps and iterations a cloak needs", "[.][smpphysics][clothhost][solve-probe]")
{
	WarpDevice gpu;
	for (const float bend : { 5.0e-5f, 2.0e-4f }) {
		for (const auto& [substeps, iterations] : std::vector<std::pair<std::uint32_t, std::uint32_t>>{ { 4, 6 }, { 4, 4 }, { 4, 3 }, { 4, 2 }, { 3, 4 }, { 2, 6 }, { 2, 4 }, { 2, 3 }, { 3, 3 }, { 2, 2 }, { 1, 6 }, { 1, 4 } }) {
			StrideCloakSetup setup;
			setup.airDrag = kClothAirDrag;
			setup.swing = 0.0f;
			setup.bendCompliance = bend;
			setup.substeps = substeps;
			setup.iterations = iterations;
			const StrideCloak stride = RunStrideCloak(gpu, setup);
			const TurningCloak turn = TurnCloak(gpu, 720.0f * 3.14159265f / 180.0f, 30, true, 0.0f, kClothAirDrag, bend, substeps, iterations);
			WARN("bend " << bend << " substeps " << substeps << " iterations " << iterations << " (steps " << substeps * iterations << "): stride creases " << stride.meanCreased << "/" << stride.mostCreased << " hem back " << stride.meanHemBack << " in front " << stride.deepestInFront << " folded " << stride.meanFolded << " | turn creases " << turn.mostCreased << " final " << turn.finalCreased);
		}
	}
}
