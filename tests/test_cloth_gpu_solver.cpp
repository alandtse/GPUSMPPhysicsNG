// Host-level tests for ClothGpuSolver on a WARP device: parity with the CPU Colored solve, pins, contacts,
// independent claims, invalid meshes, shader failure and skipped frames.

#include "Globals.h"
#include "Utils/D3D.h"
#include "d3d/ClothGpuSolver.h"
#include "shader_cache_dir.h"
#include "smp/ClothXpbd.h"
#include "smp/GpuRigPacking.h"

#include <catch2/catch_test_macros.hpp>

#include <d3d11.h>
#include <wrl/client.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <limits>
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
	CHECK(solver.ParticleView(7) != nullptr);
	CHECK(solver.ParticleView(99) == nullptr);

	ClothSettings settings;
	settings.gravity = { 0.0f, -9.81f, 0.0f };
	settings.wind = { 10.0f, 0.0f, 0.0f };
	settings.damping = 0.5f;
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
	settings.damping = 0.5f;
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
	const std::vector<GpuRig::ColliderPacked> colliderRecords{ GpuRig::PackCollider(plane) };
	GpuRig::DriverWorld driver{};
	driver.rotation = { 1.0f, 0.0f, 0.0f, 0.0f };
	const std::vector<GpuRig::DriverWorld> driverRecords{ driver };

	ClothSettings settings;
	settings.gravity = { 0.0f, -9.81f, 0.0f };
	settings.damping = 0.5f;
	settings.substeps = 8;
	settings.iterations = 4;
	constexpr float kParticleRadius = 0.01f;
	ClothGpuSolver::FrameClaim frame;
	frame.token = 4;
	frame.settings = settings;
	frame.deltaTime = kFrameTime;
	frame.colliders = &colliderRecords;
	frame.drivers = &driverRecords;
	frame.particleRadius = kParticleRadius;
	const std::vector<ClothGpuSolver::FrameClaim> frames{ frame };
	constexpr int kFrames = 30;
	for (int step = 0; step < kFrames; ++step)
		REQUIRE(solver.Dispatch(frames));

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

	solver.RemoveClaim(11);
	CHECK(solver.ClaimCount() == 1u);
	std::vector<ClothGpu::Particle> removed;
	CHECK_FALSE(solver.ReadParticles(11, removed));
	CHECK(solver.ParticleView(11) == nullptr);

	constexpr int kSecondFrames = 10;
	const std::vector<ClothGpuSolver::FrameClaim> afterRemoval{ frameA, frameB };
	for (int step = 0; step < kSecondFrames; ++step) {
		StepCloth(cpuB, settingsB, kDeltaTimeB, ClothSolveMode::Colored);
		REQUIRE(solver.Dispatch(afterRemoval));
	}
	const float difference = MaxPositionDifference(cpuB, ReadClaim(solver, 22));
	INFO("largest position difference of the surviving claim " << difference << " m");
	CHECK(difference < 5e-3f);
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
	settings.wind = { 2.0f, 0.0f, -1.0f };
	settings.damping = 0.5f;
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

	std::vector<GpuRig::ColliderPacked> colliderRecords;
	colliderRecords.reserve(colliders.size());
	for (const Collider& collider : colliders)
		colliderRecords.push_back(GpuRig::PackCollider(collider));
	GpuRig::DriverWorld driver{};
	driver.rotation = { 1.0f, 0.0f, 0.0f, 0.0f };
	const std::vector<GpuRig::DriverWorld> driverRecords{ driver };

	std::vector<std::pair<std::uint32_t, Vec3>> pins;
	pins.reserve(columns);
	ClothGpuSolver::FrameClaim frame;
	frame.token = 21;
	frame.settings = settings;
	frame.deltaTime = kFrameTime;
	frame.pins = &pins;
	frame.colliders = &colliderRecords;
	frame.drivers = &driverRecords;
	frame.particleRadius = kParticleRadius;
	constexpr int kFrames = 15;
	constexpr float kShiftPerFrame = 0.002f;
	for (int step = 1; step <= kFrames; ++step) {
		pins.clear();
		for (std::uint32_t column = 0; column < columns; ++column) {
			const Vec3 target{ static_cast<float>(column) * kSpacing + kShiftPerFrame * static_cast<float>(step), 0.0f, 0.0f };
			pins.emplace_back(column, target);
			cpu.particles[column].position = target;
			cpu.particles[column].previous = target;
		}
		StepCloth(cpu, settings, kFrameTime, ClothSolveMode::Colored, &world);
		const std::vector<ClothGpuSolver::FrameClaim> frames{ frame };
		REQUIRE(solver.Dispatch(frames));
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
	ClothGpuSolver solver;
	std::string reason;
	REQUIRE(solver.AddClaim(31, mesh, reason));

	ClothSettings settings;
	settings.gravity = { 0.0f, -9.81f, 0.0f };
	settings.wind = { 1.0f, 0.0f, 0.0f };
	settings.damping = 0.5f;
	settings.substeps = 4;
	settings.iterations = 2;

	ClothGpuSolver::FrameClaim frame;
	frame.token = 31;
	frame.settings = settings;
	frame.deltaTime = kFrameTime;
	const std::vector<ClothGpuSolver::FrameClaim> frames{ frame };
	constexpr int kFrames = 10;
	for (int step = 0; step < kFrames; ++step) {
		StepCloth(cpu, settings, kFrameTime, ClothSolveMode::Colored);
		REQUIRE(solver.Dispatch(frames));
	}
	const std::vector<ClothGpu::Particle> particles = ReadClaim(solver, 31);
	const float difference = MaxPositionDifference(cpu, particles);
	INFO("largest position difference " << difference << " m after " << kFrames << " frames");
	CHECK(difference < 5e-3f);
}

TEST_CASE("Cloth claims with zero edges, tethers or pins dispatch and stay finite", "[smpphysics][clothhost]")
{
	WarpDevice gpu;
	ClothGpuSolver solver;
	ClothSettings settings;
	settings.gravity = { 0.0f, -9.81f, 0.0f };
	settings.wind = { 1.0f, 0.0f, 0.0f };
	settings.damping = 0.5f;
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
