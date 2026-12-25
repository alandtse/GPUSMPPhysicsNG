#include "ClothVertexOutput.h"

#include "Globals.h"
#include "GpuPass.h"
#include "SolverBuffers.h"
#include "Utils/D3D.h"
#include "smp/ClothXpbdGpu.h"
#include "smp/GpuViews.h"

#include <cstring>
#include <exception>
#include <utility>

namespace SmpPhysics
{
	namespace
	{
		constexpr const wchar_t* kShaderPath = L"SmpPhysics\\ClothVertexOutCS.hlsl";
		constexpr const char* kVerticesName = "SmpPhysics::ClothVertexOut vertices";
		constexpr const char* kVertexParticleName = "SmpPhysics::ClothVertexOut vertexParticle";
		constexpr const char* kParamsName = "SmpPhysics::ClothVertexOut params";
		constexpr const char* kFrameTriStartName = "SmpPhysics::ClothVertexOut frameTriStart";
		constexpr const char* kFrameTrisName = "SmpPhysics::ClothVertexOut frameTris";
		constexpr const char* kFrameTriangleVerticesName = "SmpPhysics::ClothVertexOut frameTriangleVertices";
		constexpr const char* kFrameVertexInfoName = "SmpPhysics::ClothVertexOut frameVertexInfo";
		constexpr std::uint32_t kSourceCount = 2;
		constexpr std::uint32_t kFrameSourceCount = 6;

		struct ClothVertexOutParams
		{
			std::uint32_t stride{};
			std::uint32_t positionOffset{};
			std::uint32_t vertexCount{};
			std::uint32_t particleCount{};
			std::uint32_t particleOffset{};
			std::uint32_t normalOffset{};
			std::uint32_t tangentOffset{};
			std::uint32_t frameEnabled{};
			float row0[4]{};
			float row1[4]{};
			float row2[4]{};
			float padding[4]{};
		};
		static_assert(sizeof(ClothVertexOutParams) == 96);

		void Unbind(ID3D11DeviceContext* a_context)
		{
			ID3D11ShaderResourceView* noSources[kFrameSourceCount] = {};
			ID3D11UnorderedAccessView* noTargets[1] = {};
			ID3D11Buffer* noConstant = nullptr;
			a_context->CSSetShaderResources(0, kFrameSourceCount, noSources);
			a_context->CSSetUnorderedAccessViews(0, 1, noTargets, nullptr);
			a_context->CSSetConstantBuffers(0, 1, &noConstant);
			a_context->CSSetShader(nullptr, nullptr, 0);
		}

		void BuildFrameBuffers(ClothVertexOutput::Target& a_target, const ClothVertexOutput::FrameInput& a_frames, const ClothFrameLayout& a_layout)
		{
			const std::vector<std::array<std::uint32_t, 3>>& triangles = *a_frames.triangles;
			ClothFrameAdjacency adjacency = BuildClothFrameAdjacency(a_target.vertexCount, triangles);
			std::vector<std::uint32_t> triangleVertices;
			triangleVertices.reserve(triangles.size() * 3u);
			for (const std::array<std::uint32_t, 3>& corners : triangles) {
				triangleVertices.push_back(corners[0]);
				triangleVertices.push_back(corners[1]);
				triangleVertices.push_back(corners[2]);
			}
			a_target.frameTriStart = MakeStatic(adjacency.vertexTriStart, kFrameTriStartName);
			a_target.frameTris = MakeStatic(adjacency.vertexTris, kFrameTrisName);
			a_target.frameTriangleVertices = MakeStatic(triangleVertices, kFrameTriangleVerticesName);
			a_target.frameVertexInfo = MakeStatic(*a_frames.vertices, kFrameVertexInfoName);
			a_target.normalOffset = a_layout.normalOffset;
			a_target.tangentOffset = a_layout.tangentOffset;
			a_target.framesAvailable = true;
		}
	}

	bool ClothVertexOutput::Target::HasFrames() const noexcept
	{
		return framesAvailable && frameTriStart && frameTris && frameTriangleVertices && frameVertexInfo;
	}

	ClothVertexOutput::~ClothVertexOutput() = default;

	void ClothVertexOutput::Fail(const char* a_reason)
	{
		available = false;
		unavailableReason = a_reason;
		logger::warn("{} {}", kLogPrefix, a_reason);
	}

	void ClothVertexOutput::DisableFrames(const char* a_reason)
	{
		if (!framesAvailable)
			return;
		framesAvailable = false;
		framesUnavailableReason = a_reason;
		logger::warn("{} {}", kLogPrefix, a_reason);
	}

	void ClothVertexOutput::InvalidateShaders()
	{
		if (shader)
			shader->Reset();
		if (frameShader)
			frameShader->Reset();
		framesAvailable = true;
		framesUnavailableReason.clear();
	}

	std::vector<Util::ShaderJob> ClothVertexOutput::ShaderJobs()
	{
		return {
			{ kShaderPath, kShaderTarget, "ClothVertexOut" },
			{ kShaderPath, kShaderTarget, "ClothVertexFrames" },
		};
	}

	bool ClothVertexOutput::EnsureShaders()
	{
		if (!available)
			return false;
		if (!globals::d3d::device) {
			Fail("the cloth vertex output needs a Direct3D device; cloth is drawn by the engine");
			return false;
		}
		if (!shader)
			shader = std::make_unique<Util::LazyShader<ID3D11ComputeShader>>();
		const std::vector<std::pair<const char*, const char*>> defines;
		try {
			if (!shader->Get(kShaderPath, defines, kShaderTarget, "ClothVertexOut", "SmpPhysics::ClothVertexOutCS ClothVertexOut")) {
				Fail("the cloth vertex output compute shader did not compile; cloth is drawn by the engine");
				return false;
			}
		} catch (const std::exception& error) {
			Fail("the cloth vertex output compute shader did not compile; cloth is drawn by the engine");
			logger::warn("{} shader error: {}", kLogPrefix, error.what());
			return false;
		}
		return true;
	}

	bool ClothVertexOutput::EnsureFrameShader()
	{
		if (!framesAvailable)
			return false;
		if (!globals::d3d::device) {
			DisableFrames("the cloth vertex frames need a Direct3D device; cloth folds are lit with rest normals");
			return false;
		}
		if (!frameShader)
			frameShader = std::make_unique<Util::LazyShader<ID3D11ComputeShader>>();
		const std::vector<std::pair<const char*, const char*>> defines;
		try {
			if (!frameShader->Get(kShaderPath, defines, kShaderTarget, "ClothVertexFrames", "SmpPhysics::ClothVertexOutCS ClothVertexFrames")) {
				DisableFrames("the cloth vertex frames compute shader did not compile; cloth folds are lit with rest normals");
				return false;
			}
		} catch (const std::exception& error) {
			DisableFrames("the cloth vertex frames compute shader did not compile; cloth folds are lit with rest normals");
			logger::warn("{} shader error: {}", kLogPrefix, error.what());
			return false;
		}
		return true;
	}

	std::unique_ptr<ClothVertexOutput::Target> ClothVertexOutput::CreateTarget(const std::vector<std::uint8_t>& a_vertexBytes, std::uint32_t a_stride,
		std::uint32_t a_positionOffset, const std::vector<std::uint32_t>& a_vertexToParticle, std::string& a_reason, const FrameInput* a_frames)
	{
		if (!globals::d3d::device) {
			a_reason = "no Direct3D device";
			return nullptr;
		}
		if (!EnsureShaders()) {
			a_reason = unavailableReason;
			return nullptr;
		}
		if (a_stride == 0 || a_positionOffset > a_stride || a_stride - a_positionOffset < 12) {
			a_reason = "the cloth vertex layout has no float3 position";
			return nullptr;
		}
		if (a_vertexToParticle.empty() || a_vertexToParticle.size() > 0xFFFFFFFFu) {
			a_reason = "the cloth vertex map is empty or too large";
			return nullptr;
		}
		if (a_vertexToParticle.size() > SIZE_MAX / a_stride || a_vertexBytes.size() < a_vertexToParticle.size() * a_stride) {
			a_reason = "the cloth vertex bytes are shorter than its vertices";
			return nullptr;
		}
		const std::size_t byteWidth = (a_vertexBytes.size() + 3) & ~std::size_t{ 3 };
		if (byteWidth > 0xFFFFFFFFu) {
			a_reason = "the cloth vertex stream is too large";
			return nullptr;
		}
		try {
			std::vector<std::uint8_t> padded(byteWidth, 0);
			std::memcpy(padded.data(), a_vertexBytes.data(), a_vertexBytes.size());

			D3D11_BUFFER_DESC desc{};
			desc.ByteWidth = static_cast<UINT>(byteWidth);
			desc.Usage = D3D11_USAGE_DEFAULT;
			desc.BindFlags = D3D11_BIND_VERTEX_BUFFER | D3D11_BIND_UNORDERED_ACCESS;
			desc.CPUAccessFlags = 0;
			desc.MiscFlags = D3D11_RESOURCE_MISC_BUFFER_ALLOW_RAW_VIEWS;
			const D3D11_SUBRESOURCE_DATA init{ padded.data(), 0, 0 };

			auto target = std::make_unique<Target>();
			target->stride = a_stride;
			target->positionOffset = a_positionOffset;
			target->vertexCount = static_cast<std::uint32_t>(a_vertexToParticle.size());
			DX::ThrowIfFailed(globals::d3d::device->CreateBuffer(&desc, &init, target->vertices.put()));
			Util::SetResourceName(target->vertices.get(), "%s", kVerticesName);

			D3D11_UNORDERED_ACCESS_VIEW_DESC uavDesc{};
			uavDesc.Format = DXGI_FORMAT_R32_TYPELESS;
			uavDesc.ViewDimension = D3D11_UAV_DIMENSION_BUFFER;
			uavDesc.Buffer.NumElements = static_cast<UINT>(byteWidth / sizeof(std::uint32_t));
			uavDesc.Buffer.Flags = D3D11_BUFFER_UAV_FLAG_RAW;
			DX::ThrowIfFailed(globals::d3d::device->CreateUnorderedAccessView(target->vertices.get(), &uavDesc, target->verticesUav.put()));
			Util::SetResourceName(target->verticesUav.get(), "%s UAV", kVerticesName);

			target->vertexParticle = MakeStatic(a_vertexToParticle, kVertexParticleName);
			target->params = std::make_unique<ConstantBuffer>(ConstantBufferDesc<ClothVertexOutParams>(true), kParamsName);

			if (a_frames) {
				ClothFrameLayout layout;
				std::string framesReason;
				bool trianglePastMesh = false;
				if (ReadClothFrameLayout(a_frames->vertexDesc, layout, framesReason)) {
					if (!a_frames->triangles || !a_frames->vertices || a_frames->vertices->size() != target->vertexCount) {
						target->framesReason = "the cloth frame data does not match its vertices";
					} else if (target->vertexCount == 0xFFFFFFFFu) {
						target->framesReason = "the cloth vertex count is too large for frame adjacency";
					} else if (a_frames->triangles->size() > 0xFFFFFFFFu / 3u) {
						target->framesReason = "the cloth frame triangles are too many";
					} else {
						for (const std::array<std::uint32_t, 3>& corners : *a_frames->triangles) {
							if (corners[0] >= target->vertexCount || corners[1] >= target->vertexCount || corners[2] >= target->vertexCount) {
								trianglePastMesh = true;
								break;
							}
						}
						if (layout.stride != a_stride || layout.positionOffset != a_positionOffset)
							target->framesReason = "the cloth frame layout does not match the vertex stream";
						else if (trianglePastMesh)
							target->framesReason = "a cloth frame triangle names a vertex past the cloth mesh";
						else if (!framesAvailable)
							target->framesReason = framesUnavailableReason;
						else if (!EnsureFrameShader())
							target->framesReason = framesUnavailableReason;
						else {
							try {
								BuildFrameBuffers(*target, *a_frames, layout);
							} catch (const std::exception& error) {
								target->framesAvailable = false;
								target->frameTriStart.reset();
								target->frameTris.reset();
								target->frameTriangleVertices.reset();
								target->frameVertexInfo.reset();
								target->framesReason = std::string("the cloth frame buffers could not be created: ") + error.what();
								logger::warn("{} {}", kLogPrefix, target->framesReason);
							}
						}
					}
				} else {
					target->framesReason = std::move(framesReason);
				}
			}
			return target;
		} catch (const std::exception& error) {
			a_reason = std::string("the cloth vertex output buffers could not be created: ") + error.what();
			return nullptr;
		}
	}

	bool ClothVertexOutput::Dispatch(Target& a_target, ID3D11ShaderResourceView* a_particles, std::uint32_t a_particleOffset, std::uint32_t a_particleCount,
		const std::array<float, 12>& a_inverseRows)
	{
		if (!a_particles || !a_target.vertices || !a_target.verticesUav || !a_target.vertexParticle || !a_target.params)
			return false;
		auto* context = globals::d3d::context;
		if (!context || !EnsureShaders())
			return false;
		try {
			ClothVertexOutParams params{};
			params.stride = a_target.stride;
			params.positionOffset = a_target.positionOffset;
			params.vertexCount = a_target.vertexCount;
			params.particleCount = a_particleCount;
			params.particleOffset = a_particleOffset;
			params.normalOffset = a_target.normalOffset;
			params.tangentOffset = a_target.tangentOffset;
			params.frameEnabled = a_target.HasFrames() ? 1u : 0u;
			std::memcpy(params.row0, a_inverseRows.data(), sizeof(params.row0));
			std::memcpy(params.row1, a_inverseRows.data() + 4, sizeof(params.row1));
			std::memcpy(params.row2, a_inverseRows.data() + 8, sizeof(params.row2));
			a_target.params->Update(params);

			ID3D11Buffer* constantBuffer = a_target.params->CB();
			ID3D11UnorderedAccessView* targets[1] = { a_target.verticesUav.get() };

			{
				CS_GPU_PASS("SmpPhysics::ClothVertexOut");
				ID3D11ShaderResourceView* sources[kSourceCount] = { a_particles, a_target.vertexParticle->srv.get() };
				context->CSSetConstantBuffers(0, 1, &constantBuffer);
				context->CSSetShaderResources(0, kSourceCount, sources);
				context->CSSetUnorderedAccessViews(0, 1, targets, nullptr);
				context->CSSetShader(shader->get(), nullptr, 0);
				context->Dispatch(GroupsAtLeastOne(a_target.vertexCount), 1, 1);
			}
			if (a_target.HasFrames()) {
				if (EnsureFrameShader()) {
					try {
						{
							CS_GPU_PASS("SmpPhysics::ClothVertexFrames");
							ID3D11ShaderResourceView* sources[kFrameSourceCount] = { a_particles, a_target.vertexParticle->srv.get(),
								a_target.frameTriStart->srv.get(), a_target.frameTris->srv.get(), a_target.frameTriangleVertices->srv.get(),
								a_target.frameVertexInfo->srv.get() };
							context->CSSetConstantBuffers(0, 1, &constantBuffer);
							context->CSSetShaderResources(0, kFrameSourceCount, sources);
							context->CSSetUnorderedAccessViews(0, 1, targets, nullptr);
							context->CSSetShader(frameShader->get(), nullptr, 0);
							context->Dispatch(GroupsAtLeastOne(a_target.vertexCount), 1, 1);
						}
					} catch (const std::exception& error) {
						DisableFrames("the cloth vertex frames dispatch failed");
						a_target.framesReason = framesUnavailableReason;
						logger::warn("{} cloth vertex frames dispatch error: {}", kLogPrefix, error.what());
					}
				} else if (a_target.framesReason.empty()) {
					a_target.framesReason = framesUnavailableReason;
				}
			}
			Unbind(context);
			return true;
		} catch (const std::exception& error) {
			Unbind(context);
			logger::warn("{} cloth vertex output dispatch failed: {}", kLogPrefix, error.what());
			return false;
		}
	}
}
