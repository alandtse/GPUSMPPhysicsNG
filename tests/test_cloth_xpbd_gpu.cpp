// Replays the CPU cloth oracle's Colored mode on the GPU kernels (WARP) and compares the poses.

#include "contact_gpu_harness.h"
#include "rigid_gpu_harness.h"
#include "smp/ClothXpbdGpu.h"
#include "smp/GpuRigPacking.h"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>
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
		ComPtr<ID3D11ComputeShader> solveFrame;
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
			value.solveFrame = CompileKernel(device, "ClothSolveFrame", path);
			return value;
		}();
		return built;
	}

	void RunFramesOnGpu(ClothSolverMesh& a_mesh, const ClothSettings& a_settings, int a_frames)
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

		D3D11_BUFFER_DESC constantsDesc{};
		constantsDesc.ByteWidth = sizeof(ClothGpu::Params);
		constantsDesc.Usage = D3D11_USAGE_DEFAULT;
		constantsDesc.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
		ComPtr<ID3D11Buffer> constants;
		REQUIRE(device->CreateBuffer(&constantsDesc, nullptr, constants.GetAddressOf()) == S_OK);

		ID3D11ShaderResourceView* sources[32] = {};
		sources[24] = edgesSrv.Get();
		sources[25] = batchEdgesSrv.Get();
		sources[26] = tethersSrv.Get();
		ID3D11UnorderedAccessView* targets[] = { particlesUav.Get(), lambdasUav.Get() };
		context->CSSetShaderResources(0, 32, sources);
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
		params.dampingFactor = ClothDampingFactor(a_settings.damping, dtSub);
		params.windTime = a_settings.windTime;
		params.windFactor = a_settings.windFactor;
		params.windArea = a_settings.area;
		params.windMass = a_settings.mass;
		params.particleCount = static_cast<std::uint32_t>(packed.particles.size());
		params.edgeCount = static_cast<std::uint32_t>(packed.edges.size());
		params.tetherCount = static_cast<std::uint32_t>(packed.tethers.size());
		params.batchLength = static_cast<std::uint32_t>(packed.batchEdges.size());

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
					for (std::size_t batch = 0; batch < packed.tetherBatchCounts.size(); ++batch) {
						params.batchOffset = packed.tetherBatchOffsets[batch];
						params.batchCount = packed.tetherBatchCounts[batch];
						dispatch(kernels.solveTethers.Get(), params.batchCount);
					}
				}
				dispatch(kernels.velocity.Get(), params.particleCount);
			}
		}
		ID3D11ShaderResourceView* noSources[32] = {};
		context->CSSetShaderResources(0, 32, noSources);
		context->CSSetShader(nullptr, nullptr, 0);

		ClothGpu::Unpack(ReadBack<ClothGpu::Particle>(device, context, particles.Get(), packed.particles.size()), a_mesh);
	}

	std::vector<ClothGpu::Particle> RunKernelOnce(const ClothGpu::Packed& a_packed, const ClothGpu::Params& a_params,
		ID3D11ComputeShader* a_kernel, std::uint32_t a_threads)
	{
		const ClothKernels& kernels = LoadKernels();
		ID3D11Device* device = kernels.gpu.device.Get();
		ID3D11DeviceContext* context = kernels.gpu.context.Get();
		const ComPtr<ID3D11Buffer> particles = CreateTyped(device, a_packed.particles, D3D11_BIND_UNORDERED_ACCESS);
		const ComPtr<ID3D11Buffer> lambdas = RigidGpuTest::CreateStructured(device, sizeof(float), a_packed.edges.size(), D3D11_BIND_UNORDERED_ACCESS);
		const ComPtr<ID3D11Buffer> edges = CreateTyped(device, a_packed.edges, D3D11_BIND_SHADER_RESOURCE);
		const ComPtr<ID3D11Buffer> batchEdges = CreateTyped(device, a_packed.batchEdges, D3D11_BIND_SHADER_RESOURCE);
		const ComPtr<ID3D11Buffer> tethers = CreateTyped(device, a_packed.tethers, D3D11_BIND_SHADER_RESOURCE);
		const ComPtr<ID3D11UnorderedAccessView> particlesUav = CreateUav(device, particles.Get(), a_packed.particles.size());
		const ComPtr<ID3D11UnorderedAccessView> lambdasUav = CreateUav(device, lambdas.Get(), a_packed.edges.size());
		const ComPtr<ID3D11ShaderResourceView> edgesSrv = CreateSrv(device, edges.Get(), a_packed.edges.size());
		const ComPtr<ID3D11ShaderResourceView> batchEdgesSrv = CreateSrv(device, batchEdges.Get(), a_packed.batchEdges.size());
		const ComPtr<ID3D11ShaderResourceView> tethersSrv = CreateSrv(device, tethers.Get(), a_packed.tethers.size());

		D3D11_BUFFER_DESC constantsDesc{};
		constantsDesc.ByteWidth = sizeof(ClothGpu::Params);
		constantsDesc.Usage = D3D11_USAGE_DEFAULT;
		constantsDesc.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
		ComPtr<ID3D11Buffer> constants;
		REQUIRE(device->CreateBuffer(&constantsDesc, nullptr, constants.GetAddressOf()) == S_OK);
		context->UpdateSubresource(constants.Get(), 0, nullptr, &a_params, 0, 0);

		ID3D11ShaderResourceView* sources[32] = {};
		sources[24] = edgesSrv.Get();
		sources[25] = batchEdgesSrv.Get();
		sources[26] = tethersSrv.Get();
		ID3D11UnorderedAccessView* targets[] = { particlesUav.Get(), lambdasUav.Get() };
		context->CSSetShaderResources(0, 32, sources);
		context->CSSetUnorderedAccessViews(0, 2, targets, nullptr);
		ID3D11Buffer* constantBuffers[] = { constants.Get() };
		context->CSSetConstantBuffers(0, 1, constantBuffers);
		context->CSSetShader(a_kernel, nullptr, 0);
		context->Dispatch(GroupCount(a_threads), 1, 1);
		ID3D11ShaderResourceView* noSources[32] = {};
		context->CSSetShaderResources(0, 32, noSources);
		context->CSSetShader(nullptr, nullptr, 0);
		return ReadBack<ClothGpu::Particle>(device, context, particles.Get(), a_packed.particles.size());
	}

	std::vector<ClothGpu::Particle> RunSolveFrameOnce(const ClothGpu::Packed& a_packed, const ClothGpu::Params& a_params,
		const std::vector<ClothGpu::Pin>& a_pins, const std::vector<ClothGpu::Batch>& a_batches)
	{
		const ClothKernels& kernels = LoadKernels();
		ID3D11Device* device = kernels.gpu.device.Get();
		ID3D11DeviceContext* context = kernels.gpu.context.Get();
		const ComPtr<ID3D11Buffer> particles = CreateTyped(device, a_packed.particles, D3D11_BIND_UNORDERED_ACCESS);
		const ComPtr<ID3D11Buffer> lambdas = RigidGpuTest::CreateStructured(device, sizeof(float), a_packed.edges.size(), D3D11_BIND_UNORDERED_ACCESS);
		const ComPtr<ID3D11Buffer> edges = CreateTyped(device, a_packed.edges, D3D11_BIND_SHADER_RESOURCE);
		const ComPtr<ID3D11Buffer> batchEdges = CreateTyped(device, a_packed.batchEdges, D3D11_BIND_SHADER_RESOURCE);
		const ComPtr<ID3D11Buffer> tethers = CreateTyped(device, a_packed.tethers, D3D11_BIND_SHADER_RESOURCE);
		const ComPtr<ID3D11Buffer> pins = CreateTyped(device, a_pins, D3D11_BIND_SHADER_RESOURCE);
		const ComPtr<ID3D11Buffer> batchTable = CreateTyped(device, a_batches, D3D11_BIND_SHADER_RESOURCE);
		ClothGpu::ClothClaimRecord record{};
		record.particleOffset = 0u;
		record.particleCount = a_params.particleCount;
		record.edgeOffset = 0u;
		record.edgeCount = a_params.edgeCount;
		record.batchEdgesOffset = 0u;
		record.batchLength = a_params.batchLength;
		record.tetherOffset = 0u;
		record.tetherCount = a_params.tetherCount;
		record.batchTableOffset = 0u;
		record.edgeBatchCount = a_params.edgeBatchCount;
		record.tetherBatchCount = a_params.tetherBatchCount;
		record.pinOffset = 0u;
		record.pinCount = static_cast<std::uint32_t>(a_pins.size());
		record.treeSlot = GpuRig::kNoTree;
		record.worldNodeCount = 0u;
		record.substeps = a_params.substeps;
		record.iterations = a_params.iterations;
		record.gravity[0] = a_params.gravity[0];
		record.gravity[1] = a_params.gravity[1];
		record.gravity[2] = a_params.gravity[2];
		record.gravity[3] = a_params.dtSub;
		record.wind[0] = a_params.wind[0];
		record.wind[1] = a_params.wind[1];
		record.wind[2] = a_params.wind[2];
		record.wind[3] = a_params.dampingFactor;
		record.radius[0] = a_params.particleRadius;
		record.body[0] = a_params.windTime;
		record.body[1] = a_params.windFactor;
		record.body[2] = a_params.windArea;
		record.body[3] = a_params.windMass;
		const std::vector<ClothGpu::ClothClaimRecord> records{ record };
		const ComPtr<ID3D11Buffer> claimRecords = CreateTyped(device, records, D3D11_BIND_SHADER_RESOURCE);
		const ComPtr<ID3D11UnorderedAccessView> particlesUav = CreateUav(device, particles.Get(), a_packed.particles.size());
		const ComPtr<ID3D11UnorderedAccessView> lambdasUav = CreateUav(device, lambdas.Get(), a_packed.edges.size());
		const ComPtr<ID3D11ShaderResourceView> edgesSrv = CreateSrv(device, edges.Get(), a_packed.edges.size());
		const ComPtr<ID3D11ShaderResourceView> batchEdgesSrv = CreateSrv(device, batchEdges.Get(), a_packed.batchEdges.size());
		const ComPtr<ID3D11ShaderResourceView> tethersSrv = CreateSrv(device, tethers.Get(), a_packed.tethers.size());
		const ComPtr<ID3D11ShaderResourceView> pinsSrv = CreateSrv(device, pins.Get(), a_pins.size());
		const ComPtr<ID3D11ShaderResourceView> batchTableSrv = CreateSrv(device, batchTable.Get(), a_batches.size());
		const ComPtr<ID3D11ShaderResourceView> claimRecordsSrv = CreateSrv(device, claimRecords.Get(), records.size());

		ID3D11ShaderResourceView* sources[32] = {};
		sources[24] = edgesSrv.Get();
		sources[25] = batchEdgesSrv.Get();
		sources[26] = tethersSrv.Get();
		sources[27] = pinsSrv.Get();
		sources[28] = batchTableSrv.Get();
		sources[29] = claimRecordsSrv.Get();
		ID3D11UnorderedAccessView* targets[] = { particlesUav.Get(), lambdasUav.Get() };
		context->CSSetShaderResources(0, 32, sources);
		context->CSSetUnorderedAccessViews(0, 2, targets, nullptr);
		context->CSSetShader(kernels.solveFrame.Get(), nullptr, 0);
		context->Dispatch(1, 1, 1);
		ID3D11ShaderResourceView* noSources[32] = {};
		context->CSSetShaderResources(0, 32, noSources);
		context->CSSetShader(nullptr, nullptr, 0);
		return ReadBack<ClothGpu::Particle>(device, context, particles.Get(), a_packed.particles.size());
	}

	void RunSolveFrameOnGpu(ClothSolverMesh& a_mesh, const ClothSettings& a_settings, int a_frames, const ContactViews& a_contacts,
		std::uint32_t a_treeSlot, float a_particleRadius)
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
		const std::vector<ClothGpu::Pin> pins;
		const ComPtr<ID3D11Buffer> pinBuffer = CreateTyped(device, pins, D3D11_BIND_SHADER_RESOURCE);
		std::vector<ClothGpu::Batch> batches;
		batches.reserve(packed.batchCounts.size() + packed.tetherBatchCounts.size());
		for (std::size_t batch = 0; batch < packed.batchCounts.size(); ++batch)
			batches.push_back({ packed.batchOffsets[batch], packed.batchCounts[batch] });
		for (std::size_t batch = 0; batch < packed.tetherBatchCounts.size(); ++batch)
			batches.push_back({ packed.tetherBatchOffsets[batch], packed.tetherBatchCounts[batch] });
		const ComPtr<ID3D11Buffer> batchTable = CreateTyped(device, batches, D3D11_BIND_SHADER_RESOURCE);

		const float dtSub = kFrameTime / static_cast<float>(a_settings.substeps);
		ClothGpu::ClothClaimRecord record{};
		record.particleOffset = 0u;
		record.particleCount = static_cast<std::uint32_t>(packed.particles.size());
		record.edgeOffset = 0u;
		record.edgeCount = static_cast<std::uint32_t>(packed.edges.size());
		record.batchEdgesOffset = 0u;
		record.batchLength = static_cast<std::uint32_t>(packed.batchEdges.size());
		record.tetherOffset = 0u;
		record.tetherCount = static_cast<std::uint32_t>(packed.tethers.size());
		record.batchTableOffset = 0u;
		record.edgeBatchCount = static_cast<std::uint32_t>(packed.batchCounts.size());
		record.tetherBatchCount = static_cast<std::uint32_t>(packed.tetherBatchCounts.size());
		record.pinOffset = 0u;
		record.pinCount = 0u;
		record.treeSlot = a_treeSlot;
		record.worldNodeCount = a_contacts.worldNodeCount;
		record.substeps = a_settings.substeps;
		record.iterations = a_settings.iterations;
		record.gravity[0] = a_settings.gravity.x;
		record.gravity[1] = a_settings.gravity.y;
		record.gravity[2] = a_settings.gravity.z;
		record.gravity[3] = dtSub;
		record.wind[0] = a_settings.wind.x;
		record.wind[1] = a_settings.wind.y;
		record.wind[2] = a_settings.wind.z;
		record.wind[3] = ClothDampingFactor(a_settings.damping, dtSub);
		record.radius[0] = a_particleRadius;
		record.radius[1] = a_contacts.worldPenetration;
		record.body[0] = a_settings.windTime;
		record.body[1] = a_settings.windFactor;
		record.body[2] = a_settings.area;
		record.body[3] = a_settings.mass;
		const std::vector<ClothGpu::ClothClaimRecord> records{ record };
		const ComPtr<ID3D11Buffer> claimRecords = CreateTyped(device, records, D3D11_BIND_SHADER_RESOURCE);
		const ComPtr<ID3D11UnorderedAccessView> particlesUav = CreateUav(device, particles.Get(), packed.particles.size());
		const ComPtr<ID3D11UnorderedAccessView> lambdasUav = CreateUav(device, lambdas.Get(), packed.edges.size());
		const ComPtr<ID3D11ShaderResourceView> edgesSrv = CreateSrv(device, edges.Get(), packed.edges.size());
		const ComPtr<ID3D11ShaderResourceView> batchEdgesSrv = CreateSrv(device, batchEdges.Get(), packed.batchEdges.size());
		const ComPtr<ID3D11ShaderResourceView> tethersSrv = CreateSrv(device, tethers.Get(), packed.tethers.size());
		const ComPtr<ID3D11ShaderResourceView> pinsSrv = CreateSrv(device, pinBuffer.Get(), pins.size());
		const ComPtr<ID3D11ShaderResourceView> batchTableSrv = CreateSrv(device, batchTable.Get(), batches.size());
		const ComPtr<ID3D11ShaderResourceView> claimRecordsSrv = CreateSrv(device, claimRecords.Get(), records.size());

		ID3D11ShaderResourceView* sources[32] = {};
		sources[1] = a_contacts.trees;
		sources[2] = a_contacts.treeInputs;
		sources[6] = a_contacts.colliders;
		sources[7] = a_contacts.drivers;
		sources[8] = a_contacts.surfaces;
		sources[9] = a_contacts.surfaceTriangles;
		sources[10] = a_contacts.surfaceNodes;
		sources[18] = a_contacts.worldTriangles;
		sources[19] = a_contacts.worldNodes;
		sources[24] = edgesSrv.Get();
		sources[25] = batchEdgesSrv.Get();
		sources[26] = tethersSrv.Get();
		sources[27] = pinsSrv.Get();
		sources[28] = batchTableSrv.Get();
		sources[29] = claimRecordsSrv.Get();
		ID3D11UnorderedAccessView* targets[] = { particlesUav.Get(), lambdasUav.Get() };
		context->CSSetShaderResources(0, 32, sources);
		context->CSSetUnorderedAccessViews(0, 2, targets, nullptr);
		context->CSSetShader(kernels.solveFrame.Get(), nullptr, 0);
		for (int frame = 0; frame < a_frames; ++frame)
			context->Dispatch(1, 1, 1);
		ID3D11ShaderResourceView* noSources[32] = {};
		context->CSSetShaderResources(0, 32, noSources);
		context->CSSetShader(nullptr, nullptr, 0);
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
	settings.gravity = { 10.0f, -9.81f, 0.0f };
	settings.wind = {};
	settings.area = 0.0f;
	settings.mass = 0.0f;
	settings.damping = 0.393f;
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

TEST_CASE("The GPU cloth kernels follow the CPU Colored solve with several iterations and compliant edges", "[smpphysics][clothxpbd][gpu]")
{
	const std::uint32_t columns = 8;
	const std::uint32_t rows = 16;
	ClothSolverMesh cpu = BuildHangingSheet(columns, rows, 0.05f, 1.0f, 0.0f);
	for (ClothEdge& edge : cpu.edges)
		edge.compliance = 1e-3f;
	ClothSolverMesh gpu = cpu;
	const Vec3 start = cpu.particles[columns * rows - 1].position;

	ClothSettings settings;
	settings.gravity = { 0.0f, -9.81f, 0.0f };
	settings.wind = { 100.0f, 0.0f, 0.0f };
	settings.area = 200.0f;
	settings.mass = 1.0f;
	settings.damping = 0.393f;
	settings.substeps = 8;
	settings.iterations = 3;

	constexpr int kFrames = 20;
	for (int frame = 0; frame < kFrames; ++frame)
		StepCloth(cpu, settings, kFrameTime, ClothSolveMode::Colored);
	RunFramesOnGpu(gpu, settings, kFrames);

	const float difference = MaxPositionDifference(cpu, gpu);
	INFO("largest position difference " << difference << " m after " << kFrames << " frames");
	CHECK(Length(gpu.particles[columns * rows - 1].position - start) > 0.01f);
	CHECK(difference < 5e-3f);
}

TEST_CASE("The GPU cloth wind drag follows the CPU WindForce helper", "[smpphysics][clothxpbd][gpu]")
{
	ClothSolverMesh cpu;
	cpu.particles.resize(3);
	const float windFactors[] = { 1.0f, 0.5f, 0.0f };
	for (std::size_t index = 0; index < cpu.particles.size(); ++index) {
		ClothParticle& particle = cpu.particles[index];
		particle.position = { static_cast<float>(index) * 10.0f, -static_cast<float>(index) * 4.0f, static_cast<float>(index) * 2.0f };
		particle.previous = particle.position;
		particle.inverseMass = 1.0f;
		particle.windFactor = windFactors[index];
	}
	ClothSolverMesh gpu = cpu;
	const Vec3 start = cpu.particles[0].position;
	const Vec3 stillStart = cpu.particles[2].position;

	ClothSettings settings;
	settings.wind = { 300.0f, -50.0f, 100.0f };
	settings.windTime = 2.75f;
	settings.windFactor = 0.8f;
	settings.damping = 0.2f;
	settings.area = 500.0f;
	settings.mass = 0.5f;
	settings.substeps = 4;
	settings.iterations = 1;

	constexpr int kFrames = 12;
	for (int frame = 0; frame < kFrames; ++frame)
		StepCloth(cpu, settings, kFrameTime, ClothSolveMode::Colored);
	RunSolveFrameOnGpu(gpu, settings, kFrames, ContactViews{}, GpuRig::kNoTree, 0.0f);

	const float difference = MaxPositionDifference(cpu, gpu);
	INFO("largest position difference " << difference << " m after " << kFrames << " frames");
	CHECK(Length(gpu.particles[0].position - start) > 0.05f);
	CHECK(Length(gpu.particles[2].position - stillStart) < 1e-5f);
	CHECK(difference < 5e-3f);
}

TEST_CASE("The GPU cloth tethers match the CPU when tethers share a particle or move an anchor", "[smpphysics][clothxpbd][gpu]")
{
	const std::uint32_t columns = 8;
	const std::uint32_t rows = 16;
	ClothSolverMesh cpu = BuildHangingSheet(columns, rows, 0.1f, 1.0f, 0.0f);
	cpu.tethers.clear();
	cpu.tethers.push_back({ columns + 2, 0, 0.12f });
	cpu.tethers.push_back({ columns + 2, 1, 0.12f });
	cpu.tethers.push_back({ columns * 6 + 4, columns + 5, 0.2f });
	ClothSolverMesh gpu = cpu;
	const Vec3 start = cpu.particles[columns * 6 + 4].position;

	ClothSettings settings;
	settings.gravity = { 0.0f, -9.81f, -2.0f };
	settings.wind = {};
	settings.area = 0.0f;
	settings.mass = 0.0f;
	settings.damping = 0.393f;
	settings.substeps = 8;
	settings.iterations = 4;

	constexpr int kFrames = 30;
	for (int frame = 0; frame < kFrames; ++frame)
		StepCloth(cpu, settings, kFrameTime, ClothSolveMode::Colored);
	RunFramesOnGpu(gpu, settings, kFrames);

	const float difference = MaxPositionDifference(cpu, gpu);
	INFO("largest position difference " << difference << " m after " << kFrames << " frames");
	CHECK(Length(gpu.particles[columns * 6 + 4].position - start) > 0.05f);
	CHECK(difference < 5e-3f);
}

TEST_CASE("The GPU cloth contacts match the CPU for plane and capsule colliders under rotated drivers", "[smpphysics][clothxpbd][gpu]")
{
	struct ColliderCase
	{
		const char* name;
		Collider collider;
		Transform driver;
	};
	const Transform rotatedDriver{ FromAxisAngle({ 1.0f, 0.0f, 0.0f }, 1.57079632679f), { 0.1f, -0.05f, -0.09f } };
	Collider plane;
	plane.type = Collider::Type::Plane;
	plane.driverIndex = 0;
	plane.center = { 0.15f, -0.4f, -0.08f };
	plane.normal = { 0.0f, 0.0f, 1.0f };
	Collider capsule;
	capsule.type = Collider::Type::Capsule;
	capsule.driverIndex = 0;
	capsule.segmentA = { -0.2f, -0.35f, -0.25f };
	capsule.segmentB = { 0.6f, -0.35f, -0.25f };
	capsule.radius = 0.2f;
	Collider rotatedPlane;
	rotatedPlane.type = Collider::Type::Plane;
	rotatedPlane.driverIndex = 0;
	rotatedPlane.center = { 0.0f, 0.0f, 0.0f };
	rotatedPlane.normal = { 0.0f, 1.0f, 0.0f };
	const ColliderCase cases[] = {
		{ "plane", plane, Transform{} },
		{ "capsule", capsule, Transform{} },
		{ "rotated plane", rotatedPlane, rotatedDriver },
	};

	ClothSettings settings;
	settings.gravity = { 0.0f, -9.81f, 0.0f };
	settings.wind = { 0.0f, 0.0f, -300.0f };
	settings.area = 100.0f;
	settings.mass = 1.0f;
	settings.damping = 0.393f;
	settings.substeps = 8;
	settings.iterations = 1;
	constexpr int kFrames = 20;

	for (const ColliderCase& colliderCase : cases) {
		INFO(colliderCase.name);
		const std::uint32_t columns = 8;
		const std::uint32_t rows = 16;
		ClothSolverMesh cpu = BuildHangingSheet(columns, rows, 0.05f, 1.0f, 0.0f);
		AddBendEdges(cpu, columns, rows, 1e-3f);
		ClothSolverMesh gpu = cpu;
		ClothSolverMesh free = cpu;

		const std::vector<Collider> colliders{ colliderCase.collider };
		const std::vector<Transform> drivers{ colliderCase.driver };
		ClothContactWorld world;
		world.colliders = &colliders;
		world.driverWorld = &drivers;
		world.particleRadius = 0.01f;

		for (int frame = 0; frame < kFrames; ++frame) {
			StepCloth(cpu, settings, kFrameTime, ClothSolveMode::Colored, &world);
			StepCloth(free, settings, kFrameTime, ClothSolveMode::Colored);
		}
		ContactGpuTest::Scene scene;
		scene.colliders = colliders;
		scene.driver = colliderCase.driver;
		const ContactGpuTest::ContactSceneGpu contact = ContactGpuTest::BuildContactScene(LoadKernels().gpu.device.Get(), scene);
		RunSolveFrameOnGpu(gpu, settings, kFrames, contact.contact, 0u, world.particleRadius);

		const float difference = MaxPositionDifference(cpu, gpu);
		const float moved = MaxPositionDifference(cpu, free);
		INFO("largest position difference " << difference << " m, collider moved the sheet " << moved << " m");
		CHECK(moved > 0.02f);
		CHECK(difference < 5e-3f);
		float deepest = 0.0f;
		for (const ClothParticle& particle : gpu.particles) {
			const Contact contact = QueryColliders(colliders, drivers, particle.position, world.particleRadius);
			deepest = std::max(deepest, contact.depth);
		}
		INFO("deepest remaining penetration " << deepest << " m");
		CHECK(deepest < 0.02f);
	}
}

TEST_CASE("GPU cloth kernels ignore zero dtSub and out-of-range endpoints", "[smpphysics][clothxpbd][gpu]")
{
	const ClothKernels& kernels = LoadKernels();
	ClothSolverMesh mesh = BuildHangingSheet(4, 4, 0.1f, 1.0f, 0.0f);
	for (ClothEdge& edge : mesh.edges)
		edge.restLength *= 0.5f;
	ClothGpu::Packed packed = ClothGpu::Pack(mesh);
	for (ClothGpu::Particle& particle : packed.particles)
		particle.velocity[1] = -1.0f;
	const std::vector<ClothGpu::Particle> original = packed.particles;

	ClothGpu::Params params{};
	params.gravity[1] = -9.81f;
	params.dtSub = 0.0f;
	params.dampingFactor = 0.5f;
	params.particleCount = static_cast<std::uint32_t>(packed.particles.size());
	params.edgeCount = static_cast<std::uint32_t>(packed.edges.size());
	params.tetherCount = static_cast<std::uint32_t>(packed.tethers.size());
	params.batchLength = static_cast<std::uint32_t>(packed.batchEdges.size());
	params.batchOffset = packed.batchOffsets.empty() ? 0u : packed.batchOffsets[0];
	params.batchCount = packed.batchCounts.empty() ? 0u : packed.batchCounts[0];

	const auto unchanged = [&](ID3D11ComputeShader* a_kernel, std::uint32_t a_threads) {
		const std::vector<ClothGpu::Particle> result = RunKernelOnce(packed, params, a_kernel, a_threads);
		REQUIRE(result.size() == original.size());
		REQUIRE(std::memcmp(result.data(), original.data(), sizeof(ClothGpu::Particle) * original.size()) == 0);
	};
	unchanged(kernels.predict.Get(), params.particleCount);
	unchanged(kernels.solveBatch.Get(), params.batchCount);
	unchanged(kernels.velocity.Get(), params.particleCount);

	ClothGpu::Packed badEdge;
	badEdge.particles = original;
	badEdge.edges = { { 0, static_cast<std::uint32_t>(original.size()), 0.01f, 0.0f } };
	badEdge.batchEdges = { 0 };
	badEdge.batchOffsets = { 0 };
	badEdge.batchCounts = { 1 };
	ClothGpu::Params badParams = params;
	badParams.dtSub = kFrameTime / 4.0f;
	badParams.edgeCount = 1;
	badParams.batchLength = 1;
	badParams.batchOffset = 0;
	badParams.batchCount = 1;
	const std::vector<ClothGpu::Particle> badEdgeResult = RunKernelOnce(badEdge, badParams, kernels.solveBatch.Get(), 1);
	REQUIRE(std::memcmp(badEdgeResult.data(), original.data(), sizeof(ClothGpu::Particle) * original.size()) == 0);

	ClothGpu::Packed badTether;
	badTether.particles = original;
	badTether.tethers = { { 0, static_cast<std::uint32_t>(original.size()), 0.01f, 0.0f } };
	badTether.batchEdges = { 0 };
	badTether.batchOffsets = { 0 };
	badTether.batchCounts = { 1 };
	ClothGpu::Params badTetherParams = badParams;
	badTetherParams.edgeCount = 0;
	badTetherParams.tetherCount = 1;
	const std::vector<ClothGpu::Particle> badTetherResult = RunKernelOnce(badTether, badTetherParams, kernels.solveTethers.Get(), 1);
	REQUIRE(std::memcmp(badTetherResult.data(), original.data(), sizeof(ClothGpu::Particle) * original.size()) == 0);

	ClothSolverMesh withBadTether = mesh;
	withBadTether.tethers.push_back({ 0, static_cast<std::uint32_t>(withBadTether.particles.size()), 0.0f });
	const ClothGpu::Packed filtered = ClothGpu::Pack(withBadTether);
	const std::vector<bool> fixed = ClothFixedParticles(withBadTether);
	std::size_t movable = 0;
	for (const ClothTether& tether : withBadTether.tethers) {
		if (tether.particle < fixed.size() && tether.anchor < fixed.size() && !(fixed[tether.particle] && fixed[tether.anchor]))
			++movable;
	}
	REQUIRE(filtered.tethers.size() == movable);
	std::uint32_t tetherBatchTotal = 0;
	for (const std::uint32_t count : filtered.tetherBatchCounts)
		tetherBatchTotal += count;
	CHECK(static_cast<std::size_t>(tetherBatchTotal) == filtered.tethers.size());
}

TEST_CASE("The single-dispatch cloth kernel group matches the host group size", "[smpphysics][clothxpbd][gpu]")
{
	const std::filesystem::path path = std::filesystem::path(SMPPHYSICS_FEATURE_SHADER_DIR) / "SmpPhysics" / "ClothXpbdCS.hlsl";
	Util::SetShaderRoot(std::filesystem::path(SMPPHYSICS_SHADER_DIR).wstring());
	Util::SetShaderCacheDir(TestShaderCacheDir());
	const winrt::com_ptr<ID3DBlob> code = Util::CompileShaderBlob(path.c_str(), {}, "cs_5_0", "ClothSolveFrame");
	REQUIRE(code);
	ComPtr<ID3D11ShaderReflection> reflection;
	REQUIRE(D3DReflect(code->GetBufferPointer(), code->GetBufferSize(), IID_PPV_ARGS(reflection.GetAddressOf())) == S_OK);
	UINT sizeX = 0;
	UINT sizeY = 0;
	UINT sizeZ = 0;
	REQUIRE(SUCCEEDED(reflection->GetThreadGroupSize(&sizeX, &sizeY, &sizeZ)));
	CHECK(sizeX == ClothGpu::kClothGroupThreads);
	CHECK(sizeY == 1u);
	CHECK(sizeZ == 1u);
}

TEST_CASE("The single-dispatch cloth kernel ignores zero and negative dtSub", "[smpphysics][clothxpbd][gpu]")
{
	ClothSolverMesh mesh = BuildHangingSheet(4, 4, 0.1f, 1.0f, 0.0f);
	ClothGpu::Packed packed = ClothGpu::Pack(mesh);
	const std::vector<ClothGpu::Particle> original = packed.particles;
	ClothGpu::Params params{};
	params.gravity[1] = -9.81f;
	params.dampingFactor = 0.5f;
	params.particleCount = static_cast<std::uint32_t>(packed.particles.size());
	params.edgeCount = static_cast<std::uint32_t>(packed.edges.size());
	params.tetherCount = static_cast<std::uint32_t>(packed.tethers.size());
	params.batchLength = static_cast<std::uint32_t>(packed.batchEdges.size());
	params.substeps = 2;
	params.iterations = 2;
	params.edgeBatchCount = static_cast<std::uint32_t>(packed.batchCounts.size());
	params.tetherBatchCount = static_cast<std::uint32_t>(packed.tetherBatchCounts.size());
	std::vector<ClothGpu::Batch> batches;
	batches.reserve(params.edgeBatchCount + params.tetherBatchCount);
	for (std::size_t batch = 0; batch < packed.batchCounts.size(); ++batch)
		batches.push_back({ packed.batchOffsets[batch], packed.batchCounts[batch] });
	for (std::size_t batch = 0; batch < packed.tetherBatchCounts.size(); ++batch)
		batches.push_back({ packed.tetherBatchOffsets[batch], packed.tetherBatchCounts[batch] });
	const std::vector<ClothGpu::Pin> pins{ { 0, { 2.0f, 3.0f, 4.0f } } };
	params.pinCount = static_cast<std::uint32_t>(pins.size());

	for (const float dtSub : { 0.0f, -kFrameTime }) {
		params.dtSub = dtSub;
		const std::vector<ClothGpu::Particle> result = RunSolveFrameOnce(packed, params, pins, batches);
		REQUIRE(result.size() == original.size());
		CHECK(std::memcmp(result.data(), original.data(), sizeof(ClothGpu::Particle) * original.size()) == 0);
	}
	params.dtSub = kFrameTime / 4.0f;
	const std::vector<ClothGpu::Particle> moved = RunSolveFrameOnce(packed, params, pins, batches);
	REQUIRE(moved.size() == original.size());
	CHECK(std::memcmp(moved.data(), original.data(), sizeof(ClothGpu::Particle) * original.size()) != 0);
}

TEST_CASE("The single-dispatch GPU cloth solver pushes a sheet out of a collider as the CPU does", "[smpphysics][clothxpbd][gpu]")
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
	settings.gravity = { 0.0f, -9.81f, -10.0f };
	settings.wind = {};
	settings.area = 0.0f;
	settings.mass = 0.0f;
	settings.damping = 0.393f;
	settings.substeps = 16;
	settings.iterations = 1;

	constexpr int kFrames = 30;
	for (int frame = 0; frame < kFrames; ++frame) {
		StepCloth(cpu, settings, kFrameTime, ClothSolveMode::Colored, &world);
		StepCloth(free, settings, kFrameTime, ClothSolveMode::Colored);
	}
	ContactGpuTest::Scene scene;
	scene.colliders = colliders;
	const ContactGpuTest::ContactSceneGpu contact = ContactGpuTest::BuildContactScene(LoadKernels().gpu.device.Get(), scene);
	RunSolveFrameOnGpu(gpu, settings, kFrames, contact.contact, 0u, world.particleRadius);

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
