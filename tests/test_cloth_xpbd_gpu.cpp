// Replays the CPU cloth oracle's Colored mode on the GPU kernels (WARP) and compares the poses.

#include "rigid_gpu_harness.h"
#include "smp/ClothXpbdGpu.h"
#include "smp/GpuRigPacking.h"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <vector>

using namespace SmpPhysics;
using RigidGpuTest::CompileKernel;
using RigidGpuTest::ComPtr;
using RigidGpuTest::CreateDevice;
using RigidGpuTest::CreateSrv;
using RigidGpuTest::CreateTyped;
using RigidGpuTest::CreateUav;
using RigidGpuTest::GroupCount;
using RigidGpuTest::ReadBack;

namespace
{
	constexpr float kFrameTime = 1.0f / 60.0f;

	struct ClothKernels
	{
		RigidGpuTest::GpuDevice gpu;
		ComPtr<ID3D11ComputeShader> predict;
		ComPtr<ID3D11ComputeShader> resetLambda;
		ComPtr<ID3D11ComputeShader> solveBatch;
		ComPtr<ID3D11ComputeShader> solveTethers;
		ComPtr<ID3D11ComputeShader> velocity;
		ComPtr<ID3D11ComputeShader> contacts;
	};

	const ClothKernels& LoadKernels()
	{
		static const ClothKernels built = [] {
			ClothKernels value;
			value.gpu = CreateDevice(D3D_DRIVER_TYPE_WARP);
			const std::filesystem::path path = std::filesystem::path(SMPPHYSICS_FEATURE_SHADER_DIR) / "SmpPhysics" / "ClothXpbdCS.hlsl";
			ID3D11Device* device = value.gpu.device.Get();
			value.predict = CompileKernel(device, "ClothPredict", path);
			value.resetLambda = CompileKernel(device, "ClothResetLambda", path);
			value.solveBatch = CompileKernel(device, "ClothSolveBatch", path);
			value.solveTethers = CompileKernel(device, "ClothSolveTethers", path);
			value.velocity = CompileKernel(device, "ClothVelocity", path);
			value.contacts = CompileKernel(device, "ClothContacts", path);
			return value;
		}();
		return built;
	}

	void RunFramesOnGpu(ClothSolverMesh& a_mesh, const ClothSettings& a_settings, int a_frames, const ClothContactWorld* a_contacts = nullptr)
	{
		const ClothKernels& kernels = LoadKernels();
		ID3D11Device* device = kernels.gpu.device.Get();
		ID3D11DeviceContext* context = kernels.gpu.context.Get();
		const ClothGpu::Packed packed = ClothGpu::Pack(a_mesh);

		const ComPtr<ID3D11Buffer> particles = CreateTyped(device, packed.particles, D3D11_BIND_UNORDERED_ACCESS);
		const ComPtr<ID3D11Buffer> lambdas = RigidGpuTest::CreateStructured(device, sizeof(float), packed.edges.size(), D3D11_BIND_UNORDERED_ACCESS);
		const ComPtr<ID3D11Buffer> edges = CreateTyped(device, packed.edges, D3D11_BIND_SHADER_RESOURCE);
		const ComPtr<ID3D11Buffer> batchEdges = CreateTyped(device, packed.batchEdges, D3D11_BIND_SHADER_RESOURCE);
		const ComPtr<ID3D11Buffer> tethers = CreateTyped(device, packed.tethers, D3D11_BIND_SHADER_RESOURCE);
		const ComPtr<ID3D11UnorderedAccessView> particlesUav = CreateUav(device, particles.Get(), packed.particles.size());
		const ComPtr<ID3D11UnorderedAccessView> lambdasUav = CreateUav(device, lambdas.Get(), packed.edges.size());
		const ComPtr<ID3D11ShaderResourceView> edgesSrv = CreateSrv(device, edges.Get(), packed.edges.size());
		const ComPtr<ID3D11ShaderResourceView> batchEdgesSrv = CreateSrv(device, batchEdges.Get(), packed.batchEdges.size());
		const ComPtr<ID3D11ShaderResourceView> tethersSrv = CreateSrv(device, tethers.Get(), packed.tethers.size());

		std::vector<GpuRig::ColliderPacked> colliderRecords;
		std::vector<GpuRig::DriverWorld> driverRecords;
		if (a_contacts && a_contacts->colliders && a_contacts->driverWorld) {
			for (const Collider& collider : *a_contacts->colliders)
				colliderRecords.push_back(GpuRig::PackCollider(collider));
			for (const Transform& world : *a_contacts->driverWorld) {
				GpuRig::DriverWorld record;
				record.rotation = { world.rotation.w, world.rotation.x, world.rotation.y, world.rotation.z };
				record.translation = { world.translation.x, world.translation.y, world.translation.z, 0.0f };
				driverRecords.push_back(record);
			}
		}
		const ComPtr<ID3D11Buffer> colliders = CreateTyped(device, colliderRecords, D3D11_BIND_SHADER_RESOURCE);
		const ComPtr<ID3D11Buffer> drivers = CreateTyped(device, driverRecords, D3D11_BIND_SHADER_RESOURCE);
		const ComPtr<ID3D11ShaderResourceView> collidersSrv = CreateSrv(device, colliders.Get(), colliderRecords.size());
		const ComPtr<ID3D11ShaderResourceView> driversSrv = CreateSrv(device, drivers.Get(), driverRecords.size());

		D3D11_BUFFER_DESC constantsDesc{};
		constantsDesc.ByteWidth = sizeof(ClothGpu::Params);
		constantsDesc.Usage = D3D11_USAGE_DEFAULT;
		constantsDesc.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
		ComPtr<ID3D11Buffer> constants;
		REQUIRE(device->CreateBuffer(&constantsDesc, nullptr, constants.GetAddressOf()) == S_OK);

		ID3D11ShaderResourceView* sources[] = { edgesSrv.Get(), batchEdgesSrv.Get(), tethersSrv.Get(), collidersSrv.Get(), driversSrv.Get() };
		ID3D11UnorderedAccessView* targets[] = { particlesUav.Get(), lambdasUav.Get() };
		context->CSSetShaderResources(0, 5, sources);
		context->CSSetUnorderedAccessViews(0, 2, targets, nullptr);
		ID3D11Buffer* constantBuffers[] = { constants.Get() };
		context->CSSetConstantBuffers(0, 1, constantBuffers);

		const float dtSub = kFrameTime / static_cast<float>(a_settings.substeps);
		ClothGpu::Params params{};
		params.gravity[0] = a_settings.gravity.x;
		params.gravity[1] = a_settings.gravity.y;
		params.gravity[2] = a_settings.gravity.z;
		params.wind[0] = a_settings.wind.x;
		params.wind[1] = a_settings.wind.y;
		params.wind[2] = a_settings.wind.z;
		params.dtSub = dtSub;
		params.dampingFactor = std::exp(-a_settings.damping * dtSub);
		params.particleCount = static_cast<std::uint32_t>(packed.particles.size());
		params.edgeCount = static_cast<std::uint32_t>(packed.edges.size());
		params.tetherCount = static_cast<std::uint32_t>(packed.tethers.size());
		params.colliderCount = static_cast<std::uint32_t>(colliderRecords.size());
		params.driverCount = static_cast<std::uint32_t>(driverRecords.size());
		params.particleRadius = a_contacts ? a_contacts->particleRadius : 0.0f;

		const auto dispatch = [&](ID3D11ComputeShader* a_kernel, std::uint32_t a_threads) {
			context->UpdateSubresource(constants.Get(), 0, nullptr, &params, 0, 0);
			context->CSSetShader(a_kernel, nullptr, 0);
			context->Dispatch(GroupCount(a_threads), 1, 1);
		};

		for (int frame = 0; frame < a_frames; ++frame) {
			for (std::uint32_t substep = 0; substep < a_settings.substeps; ++substep) {
				dispatch(kernels.predict.Get(), params.particleCount);
				dispatch(kernels.resetLambda.Get(), params.edgeCount);
				for (std::uint32_t iteration = 0; iteration < a_settings.iterations; ++iteration) {
					for (std::size_t batch = 0; batch < packed.batchCounts.size(); ++batch) {
						params.batchOffset = packed.batchOffsets[batch];
						params.batchCount = packed.batchCounts[batch];
						dispatch(kernels.solveBatch.Get(), params.batchCount);
					}
					dispatch(kernels.solveTethers.Get(), params.tetherCount);
					if (params.colliderCount > 0)
						dispatch(kernels.contacts.Get(), params.particleCount);
				}
				dispatch(kernels.velocity.Get(), params.particleCount);
			}
		}

		ClothGpu::Unpack(ReadBack<ClothGpu::Particle>(device, context, particles.Get(), packed.particles.size()), a_mesh);
	}

	float MaxPositionDifference(const ClothSolverMesh& a_left, const ClothSolverMesh& a_right)
	{
		float worst = 0.0f;
		for (std::size_t index = 0; index < a_left.particles.size(); ++index)
			worst = std::max(worst, Length(a_left.particles[index].position - a_right.particles[index].position));
		return worst;
	}
}

TEST_CASE("The GPU cloth kernels follow the CPU Colored solve on a banner-sized sheet", "[smpphysics][clothxpbd][gpu]")
{
	const std::uint32_t columns = 12;
	const std::uint32_t rows = 40;
	ClothSolverMesh cpu = BuildHangingSheet(columns, rows, 0.05f, 1.0f, 0.0f);
	AddBendEdges(cpu, columns, rows, 1e-3f);
	ClothSolverMesh gpu = cpu;
	const Vec3 start = cpu.particles[columns * rows - 1].position;

	ClothSettings settings;
	settings.gravity = { 0.0f, -9.81f, 0.0f };
	settings.wind = { 10.0f, 0.0f, 0.0f };
	settings.damping = 0.5f;
	settings.substeps = 16;
	settings.iterations = 1;

	constexpr int kFrames = 30;
	for (int frame = 0; frame < kFrames; ++frame)
		StepCloth(cpu, settings, kFrameTime, ClothSolveMode::Colored);
	RunFramesOnGpu(gpu, settings, kFrames);

	const float difference = MaxPositionDifference(cpu, gpu);
	INFO("largest position difference " << difference << " m after " << kFrames << " frames");
	CHECK(Length(gpu.particles[columns * rows - 1].position - start) > 0.01f);
	CHECK(difference < 5e-3f);
	CHECK(MaxEdgeStrain(gpu) < 0.05f);
	CHECK(Length(gpu.particles[columns * rows - 1].position - cpu.particles[columns * rows - 1].position) < 5e-3f);
}

TEST_CASE("The GPU cloth contact kernel pushes a sheet out of a collider as the CPU does", "[smpphysics][clothxpbd][gpu]")
{
	const std::uint32_t columns = 12;
	const std::uint32_t rows = 40;
	ClothSolverMesh cpu = BuildHangingSheet(columns, rows, 0.05f, 1.0f, 0.0f);
	AddBendEdges(cpu, columns, rows, 1e-3f);
	ClothSolverMesh gpu = cpu;
	ClothSolverMesh free = cpu;

	Collider ball;
	ball.type = Collider::Type::Ellipsoid;
	ball.driverIndex = 0;
	ball.center = { 0.275f, -1.0f, -0.12f };
	ball.halfExtents = { 0.2f, 0.2f, 0.2f };
	const std::vector<Collider> colliders{ ball };
	const std::vector<Transform> drivers{ Transform{} };
	ClothContactWorld world;
	world.colliders = &colliders;
	world.driverWorld = &drivers;
	world.particleRadius = 0.01f;

	ClothSettings settings;
	settings.gravity = { 0.0f, -9.81f, 0.0f };
	settings.wind = { 0.0f, 0.0f, -10.0f };
	settings.damping = 0.5f;
	settings.substeps = 16;
	settings.iterations = 1;

	constexpr int kFrames = 30;
	for (int frame = 0; frame < kFrames; ++frame) {
		StepCloth(cpu, settings, kFrameTime, ClothSolveMode::Colored, &world);
		StepCloth(free, settings, kFrameTime, ClothSolveMode::Colored);
	}
	RunFramesOnGpu(gpu, settings, kFrames, &world);

	const float difference = MaxPositionDifference(cpu, gpu);
	INFO("largest position difference " << difference << " m, collider moved the sheet " << MaxPositionDifference(cpu, free) << " m");
	CHECK(MaxPositionDifference(cpu, free) > 0.02f);
	CHECK(difference < 5e-3f);
	float deepest = 0.0f;
	for (const ClothParticle& particle : gpu.particles) {
		const Contact contact = QueryColliders(colliders, drivers, particle.position, world.particleRadius);
		deepest = std::max(deepest, contact.depth);
	}
	INFO("deepest remaining penetration " << deepest << " m");
	CHECK(deepest < 0.02f);
}
