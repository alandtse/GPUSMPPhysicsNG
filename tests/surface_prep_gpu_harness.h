#pragma once

// Shared SurfacePrepCS.hlsl dispatch for the GPU tests: poses a surface's vertices and writes the driver each posed
// triangle carries, or the full prep with the hierarchy's leaf and refit passes.

#include "rigid_gpu_harness.h"
#include "smp/GpuRigPacking.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <vector>

namespace SmpPhysics::SurfacePrepGpuTest
{
	using RigidGpuTest::CompileKernel;
	using RigidGpuTest::ComPtr;
	using RigidGpuTest::CreateDevice;
	using RigidGpuTest::CreateSrv;
	using RigidGpuTest::CreateStructured;
	using RigidGpuTest::CreateTyped;
	using RigidGpuTest::CreateUav;
	using RigidGpuTest::GpuDevice;
	using RigidGpuTest::GroupCount;
	using RigidGpuTest::ReadBack;

	struct PrepKernels
	{
		GpuDevice gpu;
		ComPtr<ID3D11ComputeShader> bones;
		ComPtr<ID3D11ComputeShader> pose;
		ComPtr<ID3D11ComputeShader> triangles;
		ComPtr<ID3D11ComputeShader> leaves;
		ComPtr<ID3D11ComputeShader> refit;
	};

	inline const PrepKernels& LoadKernels()
	{
		static const PrepKernels built = [] {
			PrepKernels value;
			value.gpu = CreateDevice(D3D_DRIVER_TYPE_WARP);
			const std::filesystem::path path = std::filesystem::path(SMPPHYSICS_FEATURE_SHADER_DIR) / "SmpPhysics" / "SurfacePrepCS.hlsl";
			ID3D11Device* device = value.gpu.device.Get();
			value.bones = CompileKernel(device, "SurfaceBones", path);
			value.pose = CompileKernel(device, "SurfacePose", path);
			value.triangles = CompileKernel(device, "SurfaceTriangles", path);
			value.leaves = CompileKernel(device, "SurfaceLeaves", path);
			value.refit = CompileKernel(device, "SurfaceRefit", path);
			return value;
		}();
		return built;
	}

	/** @brief Poses three corners per triangle and returns each posed triangle's record, drivers at the caller's poses. */
	inline std::vector<GpuRig::SurfaceTriangle> Run(const std::vector<GpuRig::SurfacePrepVertex>& a_vertices,
		const std::vector<GpuRig::SurfacePrepTriangle>& a_triangles, const std::vector<GpuRig::SurfacePrepBone>& a_bones,
		const std::vector<GpuRig::DriverWorld>& a_drivers)
	{
		const PrepKernels& kernels = LoadKernels();
		ID3D11Device* device = kernels.gpu.device.Get();
		ID3D11DeviceContext* context = kernels.gpu.context.Get();

		const std::vector<GpuRig::SurfacePrepBone>& bones = a_bones;
		const std::vector<GpuRig::DriverWorld>& drivers = a_drivers;

		std::array<ComPtr<ID3D11Buffer>, 7> sourceBuffers;
		std::array<std::size_t, 7> sourceCounts{};
		const auto bind = [&](std::size_t slot, const auto& values) {
			sourceBuffers[slot] = CreateTyped(device, values, D3D11_BIND_SHADER_RESOURCE);
			sourceCounts[slot] = values.size();
		};
		bind(0, a_vertices);
		bind(1, bones);
		bind(2, a_triangles);
		bind(6, drivers);
		const std::vector<GpuRig::Float4> posed(a_vertices.size());
		const std::vector<GpuRig::Float4> skinTranslations(bones.size());
		const std::vector<GpuRig::Float4> skinRotations(bones.size());
		const std::vector<GpuRig::SurfaceTriangle> records(a_triangles.size());
		const std::vector<std::uint32_t> unusedNodes(8);

		std::array<ComPtr<ID3D11Buffer>, 5> targetBuffers;
		std::array<std::size_t, 5> targetCounts{ posed.size(), bones.size(), bones.size(), records.size(), 2 };
		targetBuffers[0] = CreateTyped(device, posed, D3D11_BIND_UNORDERED_ACCESS);
		targetBuffers[1] = CreateTyped(device, skinTranslations, D3D11_BIND_UNORDERED_ACCESS);
		targetBuffers[2] = CreateTyped(device, skinRotations, D3D11_BIND_UNORDERED_ACCESS);
		targetBuffers[3] = CreateTyped(device, records, D3D11_BIND_UNORDERED_ACCESS);
		targetBuffers[4] = CreateStructured(device, 32, 2, D3D11_BIND_UNORDERED_ACCESS);

		std::array<ComPtr<ID3D11ShaderResourceView>, 7> sourceViews;
		std::array<ID3D11ShaderResourceView*, 7> sources{};
		for (std::size_t slot = 0; slot < sources.size(); ++slot) {
			if (!sourceBuffers[slot])
				continue;
			sourceViews[slot] = CreateSrv(device, sourceBuffers[slot].Get(), sourceCounts[slot]);
			sources[slot] = sourceViews[slot].Get();
		}
		std::array<ComPtr<ID3D11UnorderedAccessView>, 5> targetViews;
		std::array<ID3D11UnorderedAccessView*, 5> targets{};
		for (std::size_t slot = 0; slot < targets.size(); ++slot) {
			targetViews[slot] = CreateUav(device, targetBuffers[slot].Get(), targetCounts[slot]);
			targets[slot] = targetViews[slot].Get();
		}

		const std::array<std::uint32_t, 8> constants{ static_cast<std::uint32_t>(bones.size()), static_cast<std::uint32_t>(a_vertices.size()),
			static_cast<std::uint32_t>(a_triangles.size()), 0u, 0u, 0u, 0u, 0u };
		D3D11_BUFFER_DESC constantsDesc{};
		constantsDesc.ByteWidth = sizeof(constants);
		constantsDesc.Usage = D3D11_USAGE_IMMUTABLE;
		constantsDesc.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
		D3D11_SUBRESOURCE_DATA constantsData{};
		constantsData.pSysMem = constants.data();
		ComPtr<ID3D11Buffer> constantBuffer;
		REQUIRE(device->CreateBuffer(&constantsDesc, &constantsData, constantBuffer.GetAddressOf()) == S_OK);

		context->CSSetConstantBuffers(0, 1, constantBuffer.GetAddressOf());
		context->CSSetShaderResources(0, static_cast<UINT>(sources.size()), sources.data());
		context->CSSetUnorderedAccessViews(0, static_cast<UINT>(targets.size()), targets.data(), nullptr);
		context->CSSetShader(kernels.bones.Get(), nullptr, 0);
		context->Dispatch(GroupCount(bones.size()), 1, 1);
		context->CSSetShader(kernels.pose.Get(), nullptr, 0);
		context->Dispatch(GroupCount(a_vertices.size()), 1, 1);
		context->CSSetShader(kernels.triangles.Get(), nullptr, 0);
		context->Dispatch(GroupCount(a_triangles.size()), 1, 1);

		std::array<ID3D11UnorderedAccessView*, 5> noTargets{};
		std::array<ID3D11ShaderResourceView*, 7> noSources{};
		context->CSSetUnorderedAccessViews(0, static_cast<UINT>(noTargets.size()), noTargets.data(), nullptr);
		context->CSSetShaderResources(0, static_cast<UINT>(noSources.size()), noSources.data());
		context->CSSetShader(nullptr, nullptr, 0);
		return ReadBack<GpuRig::SurfaceTriangle>(device, context, targetBuffers[3].Get(), a_triangles.size());
	}

	/** @brief Runs the whole prep, hierarchy passes included, and returns one posed triangle record per prep triangle. */
	inline std::vector<GpuRig::SurfaceTriangle> RunSurfacePrep(const GpuRig::SurfacePrepData& a_prep,
		const std::vector<GpuRig::DriverWorld>& a_drivers)
	{
		const PrepKernels& kernels = LoadKernels();
		ID3D11Device* device = kernels.gpu.device.Get();
		ID3D11DeviceContext* context = kernels.gpu.context.Get();

		std::array<ComPtr<ID3D11Buffer>, 7> sourceBuffers;
		std::array<std::size_t, 7> sourceCounts{};
		const auto bind = [&](std::size_t slot, const auto& values) {
			sourceBuffers[slot] = CreateTyped(device, values, D3D11_BIND_SHADER_RESOURCE);
			sourceCounts[slot] = values.size();
		};
		bind(0, a_prep.vertices);
		bind(1, a_prep.bones);
		bind(2, a_prep.triangles);
		bind(3, a_prep.nodes);
		bind(4, a_prep.leaves);
		bind(5, a_prep.refit);
		bind(6, a_drivers);

		const std::vector<GpuRig::Float4> posed(a_prep.vertices.size());
		const std::vector<GpuRig::Float4> skinTranslations(a_prep.bones.size());
		const std::vector<GpuRig::Float4> skinRotations(a_prep.bones.size());
		const std::vector<GpuRig::SurfaceTriangle> records(a_prep.triangles.size());
		const std::vector<BvhNode> nodes(a_prep.nodes.size());

		std::array<ComPtr<ID3D11Buffer>, 5> targetBuffers;
		std::array<std::size_t, 5> targetCounts{ posed.size(), skinTranslations.size(), skinRotations.size(), records.size(), nodes.size() };
		targetBuffers[0] = CreateTyped(device, posed, D3D11_BIND_UNORDERED_ACCESS);
		targetBuffers[1] = CreateTyped(device, skinTranslations, D3D11_BIND_UNORDERED_ACCESS);
		targetBuffers[2] = CreateTyped(device, skinRotations, D3D11_BIND_UNORDERED_ACCESS);
		targetBuffers[3] = CreateTyped(device, records, D3D11_BIND_UNORDERED_ACCESS);
		targetBuffers[4] = CreateTyped(device, nodes, D3D11_BIND_UNORDERED_ACCESS);

		std::array<ComPtr<ID3D11ShaderResourceView>, 7> sourceViews;
		std::array<ID3D11ShaderResourceView*, 7> sources{};
		for (std::size_t slot = 0; slot < sources.size(); ++slot) {
			if (!sourceBuffers[slot])
				continue;
			sourceViews[slot] = CreateSrv(device, sourceBuffers[slot].Get(), sourceCounts[slot]);
			sources[slot] = sourceViews[slot].Get();
		}
		std::array<ComPtr<ID3D11UnorderedAccessView>, 5> targetViews;
		std::array<ID3D11UnorderedAccessView*, 5> targets{};
		for (std::size_t slot = 0; slot < targets.size(); ++slot) {
			targetViews[slot] = CreateUav(device, targetBuffers[slot].Get(), targetCounts[slot]);
			targets[slot] = targetViews[slot].Get();
		}

		struct Constants
		{
			std::uint32_t boneCount, vertexCount, triangleCount, leafCount, refitFirst, refitCount, pad0, pad1;
		};
		const Constants constants{ static_cast<std::uint32_t>(a_prep.bones.size()), static_cast<std::uint32_t>(a_prep.vertices.size()),
			static_cast<std::uint32_t>(a_prep.triangles.size()), static_cast<std::uint32_t>(a_prep.leaves.size()), 0u, 0u, 0u, 0u };
		D3D11_BUFFER_DESC constantsDesc{};
		constantsDesc.ByteWidth = sizeof(Constants);
		constantsDesc.Usage = D3D11_USAGE_DEFAULT;
		constantsDesc.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
		D3D11_SUBRESOURCE_DATA constantsData{};
		constantsData.pSysMem = &constants;
		ComPtr<ID3D11Buffer> constantBuffer;
		REQUIRE(device->CreateBuffer(&constantsDesc, &constantsData, constantBuffer.GetAddressOf()) == S_OK);

		context->CSSetConstantBuffers(0, 1, constantBuffer.GetAddressOf());
		context->CSSetShaderResources(0, static_cast<UINT>(sources.size()), sources.data());
		context->CSSetUnorderedAccessViews(0, static_cast<UINT>(targets.size()), targets.data(), nullptr);
		if (constants.boneCount > 0u) {
			context->CSSetShader(kernels.bones.Get(), nullptr, 0);
			context->Dispatch(GroupCount(constants.boneCount), 1, 1);
		}
		if (constants.vertexCount > 0u) {
			context->CSSetShader(kernels.pose.Get(), nullptr, 0);
			context->Dispatch(GroupCount(constants.vertexCount), 1, 1);
		}
		if (constants.triangleCount > 0u) {
			context->CSSetShader(kernels.triangles.Get(), nullptr, 0);
			context->Dispatch(GroupCount(constants.triangleCount), 1, 1);
		}
		if (constants.leafCount > 0u) {
			context->CSSetShader(kernels.leaves.Get(), nullptr, 0);
			context->Dispatch(GroupCount(constants.leafCount), 1, 1);
		}
		for (std::uint32_t level = 0; level < a_prep.refitLevels; ++level) {
			Constants refitConstants = constants;
			refitConstants.refitFirst = a_prep.refitLevelStart[level];
			refitConstants.refitCount = a_prep.refitLevelStart[level + 1u] - refitConstants.refitFirst;
			if (refitConstants.refitCount == 0u)
				continue;
			context->UpdateSubresource(constantBuffer.Get(), 0, nullptr, &refitConstants, 0, 0);
			context->CSSetShader(kernels.refit.Get(), nullptr, 0);
			context->Dispatch(GroupCount(refitConstants.refitCount), 1, 1);
		}

		std::array<ID3D11UnorderedAccessView*, 5> noTargets{};
		std::array<ID3D11ShaderResourceView*, 7> noSources{};
		context->CSSetUnorderedAccessViews(0, static_cast<UINT>(noTargets.size()), noTargets.data(), nullptr);
		context->CSSetShaderResources(0, static_cast<UINT>(noSources.size()), noSources.data());
		context->CSSetShader(nullptr, nullptr, 0);
		return ReadBack<GpuRig::SurfaceTriangle>(device, context, targetBuffers[3].Get(), a_prep.triangles.size());
	}
}
