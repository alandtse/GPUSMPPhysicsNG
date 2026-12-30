#include "ClothGpuSolver.h"

#include "Globals.h"
#include "GpuPass.h"
#include "SolverBuffers.h"
#include "Utils/D3D.h"
#include "smp/GpuViews.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <exception>
#include <format>
#include <tuple>
#include <utility>

namespace SmpPhysics
{
	namespace
	{
		constexpr const wchar_t* kClothShaderPath = L"SmpPhysics\\ClothXpbdCS.hlsl";
		constexpr const wchar_t* kClothLocalShaderPath = L"SmpPhysics\\ClothXpbdLocalCS.hlsl";
		constexpr std::uint32_t kMaxSubsteps = 16;
		constexpr std::uint32_t kMaxIterations = 32;
		constexpr std::uint32_t kSourceCount = 32;  // t0..t31: the contact views at their registers and the cloth inputs at t24..t29
		constexpr std::uint32_t kTargetCount = 2;   // u0 particles, u1 lambdas
		constexpr std::uint32_t kMaxDispatchGroups = D3D11_CS_DISPATCH_MAX_THREAD_GROUPS_PER_DIMENSION;

		template <typename T>
		void EnsurePool(std::unique_ptr<Buffer>& a_buffer, std::uint32_t& a_capacity, std::uint32_t a_needed, const char* a_name)
		{
			a_needed = std::max(1u, a_needed);
			if (a_buffer && a_capacity >= a_needed)
				return;
			const std::uint32_t capacity = std::max(a_needed, a_capacity * 2u);
			auto buffer = std::make_unique<Buffer>(StructuredBufferDesc<T>(capacity, false, false), nullptr, a_name);
			buffer->CreateSRV(StructuredSrvDesc(capacity));
			a_buffer = std::move(buffer);
			a_capacity = capacity;
		}

		void UnbindSolve(ID3D11DeviceContext* a_context)
		{
			ID3D11ShaderResourceView* noSources[kSourceCount] = {};
			ID3D11UnorderedAccessView* noTargets[kTargetCount] = {};
			ID3D11Buffer* noConstant = nullptr;
			a_context->CSSetShaderResources(0, kSourceCount, noSources);
			a_context->CSSetUnorderedAccessViews(0, kTargetCount, noTargets, nullptr);
			a_context->CSSetConstantBuffers(0, 1, &noConstant);
			a_context->CSSetShader(nullptr, nullptr, 0);
		}
	}

	ClothGpuSolver::~ClothGpuSolver() = default;

	void ClothGpuSolver::Fail(const char* a_reason)
	{
		available = false;
		unavailableReason = a_reason;
		logger::warn("{} {}", kLogPrefix, a_reason);
	}

	void ClothGpuSolver::InvalidateShaders()
	{
		if (solveFrameShader)
			solveFrameShader->Reset();
		if (solveFrameLocalShader)
			solveFrameLocalShader->Reset();
		clothContractChecked = false;
	}

	std::vector<Util::ShaderJob> ClothGpuSolver::ShaderJobs()
	{
		return {
			{ kClothShaderPath, kShaderTarget, "ClothSolveFrame" },
			{ kClothLocalShaderPath, kShaderTarget, "ClothSolveFrame" },
		};
	}

	bool ClothGpuSolver::EnsureShaders()
	{
		if (!available)
			return false;
		if (!globals::d3d::device) {
			Fail("the cloth solver needs a Direct3D device; cloth stays at the engine's pose");
			return false;
		}
		if (!solveFrameShader)
			solveFrameShader = std::make_unique<Util::LazyShader<ID3D11ComputeShader>>();
		if (!solveFrameLocalShader)
			solveFrameLocalShader = std::make_unique<Util::LazyShader<ID3D11ComputeShader>>();
		const std::vector<std::pair<const char*, const char*>> defines;
		try {
			if (!solveFrameShader->Get(kClothShaderPath, defines, kShaderTarget, "ClothSolveFrame", "SmpPhysics::ClothXpbdCS ClothSolveFrame") ||
				!solveFrameLocalShader->Get(kClothLocalShaderPath, defines, kShaderTarget, "ClothSolveFrame", "SmpPhysics::ClothXpbdLocalCS ClothSolveFrame")) {
				Fail("the cloth solver compute shader did not compile; cloth stays at the engine's pose");
				return false;
			}
			if (!clothContractChecked) {
				const std::string mismatch = CheckClothContract(kClothShaderPath, defines);
				if (!mismatch.empty()) {
					Fail(mismatch.c_str());
					return false;
				}
				clothContractChecked = true;
			}
		} catch (const std::exception& error) {
			Fail("the cloth solver compute shader did not compile; cloth stays at the engine's pose");
			logger::warn("{} shader error: {}", kLogPrefix, error.what());
			return false;
		}
		return true;
	}

	std::string ClothGpuSolver::CheckClothContract(const wchar_t* a_path, const std::vector<std::pair<const char*, const char*>>& a_defines)
	{
		const auto blob = Util::CompileShaderBlob(a_path, a_defines, kShaderTarget, "ClothSolveFrame");
		const std::optional<Util::ShaderContract> contract = Util::ReflectShaderContract(blob.get());
		if (!contract)
			return {};
		if (contract->viewCount > kClothSourceCount)
			return std::format("the cloth shader reads {} views where this plugin binds {}; the shader and the plugin are from different builds",
				contract->viewCount, kClothSourceCount);
		for (const auto& [slot, size, records] : { std::tuple{ kClothClaimRecordsRegister, sizeof(ClothGpu::ClothClaimRecord), "claim records" }, std::tuple{ kClothPinsRegister, sizeof(ClothGpu::Pin), "pins" } }) {
			const std::optional<std::uint32_t> stride = Util::StructuredBufferStride(blob.get(), slot);
			if (stride && *stride != size)
				return std::format("the cloth shader reads {}-byte {} where this plugin writes {}; the shader and the plugin are from different builds", *stride, records, size);
		}
		return {};
	}

	bool ClothGpuSolver::AddClaim(std::uint64_t a_token, const ClothSolverMesh& a_mesh, std::string& a_reason)
	{
		if (!available) {
			a_reason = unavailableReason;
			return false;
		}
		if (a_mesh.particles.empty()) {
			a_reason = "the cloth claim has no particles";
			return false;
		}
		const std::size_t particleCount = a_mesh.particles.size();
		for (const ClothEdge& edge : a_mesh.edges) {
			if (edge.a >= particleCount || edge.b >= particleCount) {
				a_reason = "the cloth claim has an edge index past its particles";
				return false;
			}
		}
		for (const ClothTether& tether : a_mesh.tethers) {
			if (tether.particle >= particleCount || tether.anchor >= particleCount) {
				a_reason = "the cloth claim has a tether index past its particles";
				return false;
			}
		}
		if (!EnsureShaders()) {
			a_reason = unavailableReason;
			return false;
		}
		try {
			Claim claim;
			claim.token = a_token;
			claim.packed = ClothGpu::Pack(a_mesh);
			logger::info("{} cloth claim {}: {} of {} edges in {} batches, {} tethers in {} batches, {} of {} particles fixed", kLogPrefix, a_token, claim.packed.edges.size(), a_mesh.edges.size(),
				claim.packed.batchCounts.size(), claim.packed.tethers.size(), claim.packed.tetherBatchCounts.size(),
				static_cast<std::size_t>(std::ranges::count(ClothFixedParticles(a_mesh), true)), a_mesh.particles.size());
			const auto existing = claimIndex.find(a_token);
			if (existing != claimIndex.end()) {
				claims[existing->second] = std::move(claim);
			} else {
				claims.push_back(std::move(claim));
				claimIndex[a_token] = claims.size() - 1u;
			}
			layoutDirty = true;
			rebuildFailureLogged = false;
		} catch (const std::exception& error) {
			logger::warn("{} cloth claim {} packing error: {}", kLogPrefix, a_token, error.what());
			a_reason = "the cloth claim could not be packed";
			return false;
		}
		return true;
	}

	void ClothGpuSolver::RemoveClaim(std::uint64_t a_token)
	{
		const auto found = claimIndex.find(a_token);
		if (found == claimIndex.end())
			return;
		claims.erase(claims.begin() + static_cast<std::ptrdiff_t>(found->second));
		claimIndex.clear();
		for (std::size_t index = 0; index < claims.size(); ++index)
			claimIndex[claims[index].token] = index;
		layoutDirty = true;
		rebuildFailureLogged = false;
	}

	bool ClothGpuSolver::ResetParticles(std::uint64_t a_token, const std::vector<Vec3>& a_positions)
	{
		const auto found = claimIndex.find(a_token);
		if (found == claimIndex.end())
			return false;
		Claim& claim = claims[found->second];
		std::vector<ClothGpu::Particle>& packed = claim.packed.particles;
		ID3D11DeviceContext* context = globals::d3d::context;
		if (!context || a_positions.size() != packed.size() || !std::ranges::all_of(a_positions, IsFiniteVector))
			return false;
		for (std::size_t index = 0; index < packed.size(); ++index) {
			const Vec3& position = a_positions[index];
			const float placed[3]{ position.x, position.y, position.z };
			std::ranges::copy(placed, packed[index].position);
			std::ranges::copy(placed, packed[index].previous);
			std::ranges::fill(packed[index].velocity, 0.0f);
		}
		if (claim.pooled && particles) {
			const D3D11_BOX box = ByteRange(claim.particleOffset * static_cast<std::uint32_t>(sizeof(ClothGpu::Particle)),
				static_cast<std::uint32_t>(packed.size() * sizeof(ClothGpu::Particle)));
			context->UpdateSubresource(particles->resource.get(), 0, &box, packed.data(), 0, 0);
		}
		return true;
	}

	bool ClothGpuSolver::RebuildLayout(ID3D11DeviceContext* a_context)
	{
		struct Carried
		{
			std::uint32_t oldOffset{};
			std::uint32_t newOffset{};
			std::uint32_t count{};
		};
		struct Offsets
		{
			std::uint32_t particleOffset{};
			std::uint32_t edgeOffset{};
			std::uint32_t batchEdgesOffset{};
			std::uint32_t tetherOffset{};
			std::uint32_t batchTableOffset{};
		};
		try {
			std::vector<Carried> carried;
			carried.reserve(claims.size());
			std::vector<Offsets> offsets(claims.size());
			std::vector<ClothGpu::Particle> particleData;
			std::vector<ClothGpu::Edge> edgeData;
			std::vector<std::uint32_t> batchEdgeData;
			std::vector<ClothGpu::Tether> tetherData;
			std::vector<ClothGpu::Batch> batchTableData;
			for (std::size_t index = 0; index < claims.size(); ++index) {
				Claim& claim = claims[index];
				const ClothGpu::Packed& packed = claim.packed;
				Offsets& layout = offsets[index];
				layout.particleOffset = static_cast<std::uint32_t>(particleData.size());
				layout.edgeOffset = static_cast<std::uint32_t>(edgeData.size());
				layout.batchEdgesOffset = static_cast<std::uint32_t>(batchEdgeData.size());
				layout.tetherOffset = static_cast<std::uint32_t>(tetherData.size());
				layout.batchTableOffset = static_cast<std::uint32_t>(batchTableData.size());
				if (claim.pooled && !packed.particles.empty())
					carried.push_back({ claim.particleOffset, layout.particleOffset, static_cast<std::uint32_t>(packed.particles.size()) });
				particleData.insert(particleData.end(), packed.particles.begin(), packed.particles.end());
				edgeData.insert(edgeData.end(), packed.edges.begin(), packed.edges.end());
				batchEdgeData.insert(batchEdgeData.end(), packed.batchEdges.begin(), packed.batchEdges.end());
				tetherData.insert(tetherData.end(), packed.tethers.begin(), packed.tethers.end());
				for (std::size_t batch = 0; batch < packed.batchCounts.size(); ++batch)
					batchTableData.push_back({ packed.batchOffsets[batch], packed.batchCounts[batch] });
				for (std::size_t batch = 0; batch < packed.tetherBatchCounts.size(); ++batch)
					batchTableData.push_back({ packed.tetherBatchOffsets[batch], packed.tetherBatchCounts[batch] });
			}
			auto newParticles = MakeWritable(&particleData, static_cast<std::uint32_t>(particleData.size()), "SmpPhysics::ClothXpbd particles", true);
			auto newLambdas = MakeWritable<float>(nullptr, static_cast<std::uint32_t>(edgeData.size()), "SmpPhysics::ClothXpbd lambdas", false);
			auto newEdges = MakeStatic(edgeData, "SmpPhysics::ClothXpbd edges");
			auto newBatchEdges = MakeStatic(batchEdgeData, "SmpPhysics::ClothXpbd batchEdges");
			auto newTethers = MakeStatic(tetherData, "SmpPhysics::ClothXpbd tethers");
			auto newBatchTable = MakeStatic(batchTableData, "SmpPhysics::ClothXpbd batch table");
			if (particles) {
				for (const Carried& range : carried) {
					if (range.count == 0u)
						continue;
					const D3D11_BOX box = ByteRange(range.oldOffset * static_cast<std::uint32_t>(sizeof(ClothGpu::Particle)),
						range.count * static_cast<std::uint32_t>(sizeof(ClothGpu::Particle)));
					a_context->CopySubresourceRegion(newParticles->resource.get(), 0,
						range.newOffset * static_cast<std::uint32_t>(sizeof(ClothGpu::Particle)), 0, 0, particles->resource.get(), 0, &box);
				}
			}
			particles = std::move(newParticles);
			lambdas = std::move(newLambdas);
			edges = std::move(newEdges);
			batchEdges = std::move(newBatchEdges);
			tethers = std::move(newTethers);
			batchTable = std::move(newBatchTable);
			for (std::size_t index = 0; index < claims.size(); ++index) {
				Claim& claim = claims[index];
				claim.particleOffset = offsets[index].particleOffset;
				claim.edgeOffset = offsets[index].edgeOffset;
				claim.batchEdgesOffset = offsets[index].batchEdgesOffset;
				claim.tetherOffset = offsets[index].tetherOffset;
				claim.batchTableOffset = offsets[index].batchTableOffset;
				claim.pooled = true;
			}
			layoutDirty = false;
			rebuildFailureLogged = false;
		} catch (const std::exception& error) {
			if (!rebuildFailureLogged) {
				rebuildFailureLogged = true;
				logger::warn("{} cloth pool rebuild failed: {}", kLogPrefix, error.what());
			}
			return false;
		}
		return true;
	}

	bool ClothGpuSolver::Dispatch(const std::vector<FrameClaim>& a_frame, const ContactViews& a_views)
	{
		if (!available || claims.empty() || a_frame.empty())
			return false;
		if (claims.size() > kMaxDispatchGroups)
			return false;
		auto* context = globals::d3d::context;
		if (!context || !EnsureShaders())
			return false;
		if (!solveFrameShader->get() || !solveFrameLocalShader->get())
			return false;

		ZoneNamedN(dispatchZone, "SmpPhysics::ClothDispatch", true);
		if (layoutDirty && !RebuildLayout(context))
			return false;

		recordScratch.clear();
		pinScratch.clear();
		if (recordStamp.size() < claims.size())
			recordStamp.resize(claims.size(), 0u);
		if (++dispatchSerial == 0u) {
			std::fill(recordStamp.begin(), recordStamp.end(), 0u);
			dispatchSerial = 1u;
		}
		for (const FrameClaim& frame : a_frame) {
			const auto found = claimIndex.find(frame.token);
			if (found == claimIndex.end())
				continue;
			if (!std::isfinite(frame.deltaTime) || !(frame.deltaTime > 0.0f))
				continue;
			if (recordStamp[found->second] == dispatchSerial)
				continue;
			recordStamp[found->second] = dispatchSerial;
			const Claim& claim = claims[found->second];
			const ClothGpu::Packed& packed = claim.packed;
			ClothGpu::ClothClaimRecord record{};
			record.particleOffset = claim.particleOffset;
			record.particleCount = static_cast<std::uint32_t>(packed.particles.size());
			record.edgeOffset = claim.edgeOffset;
			record.edgeCount = static_cast<std::uint32_t>(packed.edges.size());
			record.batchEdgesOffset = claim.batchEdgesOffset;
			record.batchLength = static_cast<std::uint32_t>(packed.batchEdges.size());
			record.aeroOffset = packed.aeroOffset;
			record.triangleCount = packed.triangleCount;
			record.tetherOffset = claim.tetherOffset;
			record.tetherCount = static_cast<std::uint32_t>(packed.tethers.size());
			record.batchTableOffset = claim.batchTableOffset;
			record.edgeBatchCount = static_cast<std::uint32_t>(packed.batchCounts.size());
			record.tetherBatchCount = static_cast<std::uint32_t>(packed.tetherBatchCounts.size());
			record.pinOffset = static_cast<std::uint32_t>(pinScratch.size());
			if (frame.pins) {
				for (const auto& [index, target] : *frame.pins) {
					if (index >= record.particleCount)
						continue;
					ClothGpu::Pin pin{};
					pin.index = index;
					pin.target[0] = target.x;
					pin.target[1] = target.y;
					pin.target[2] = target.z;
					pinScratch.push_back(pin);
				}
			}
			record.pinCount = static_cast<std::uint32_t>(pinScratch.size()) - record.pinOffset;
			if (frame.swings) {
				for (const ClothSwing& swing : *frame.swings) {
					if (swing.index >= record.particleCount || !(swing.radius > 0.0f))
						continue;
					ClothGpu::Pin pin{};
					pin.index = swing.index;
					pin.target[0] = swing.target.x;
					pin.target[1] = swing.target.y;
					pin.target[2] = swing.target.z;
					pin.radius = swing.radius;
					const Vec3 start = swing.start.value_or(swing.target);
					pin.start[0] = start.x;
					pin.start[1] = start.y;
					pin.start[2] = start.z;
					pinScratch.push_back(pin);
				}
			}
			record.swingCount = static_cast<std::uint32_t>(pinScratch.size()) - record.pinOffset - record.pinCount;
			record.treeSlot = a_views.trees && a_views.treeInputs ? frame.treeSlot : GpuRig::kNoTree;
			record.worldNodeCount = a_views.worldNodeCount;
			record.substeps = std::clamp(frame.settings.substeps, 1u, kMaxSubsteps);
			record.iterations = std::clamp(frame.settings.iterations, 1u, kMaxIterations);
			const float dtSub = frame.deltaTime / static_cast<float>(record.substeps);
			record.gravity[0] = frame.settings.gravity.x;
			record.gravity[1] = frame.settings.gravity.y;
			record.gravity[2] = frame.settings.gravity.z;
			record.gravity[3] = dtSub;
			record.wind[0] = frame.settings.wind.x;
			record.wind[1] = frame.settings.wind.y;
			record.wind[2] = frame.settings.wind.z;
			record.wind[3] = ClothDampingFactor(frame.settings.damping, dtSub);
			record.radius[0] = frame.particleRadius;
			record.radius[1] = a_views.worldPenetration;
			record.radius[2] = std::isfinite(frame.settings.airDrag) ? std::max(frame.settings.airDrag, 0.0f) : 0.0f;
			record.radius[3] = std::isfinite(frame.settings.frameInheritance) ? std::clamp(frame.settings.frameInheritance, 0.0f, 1.0f) : 0.0f;
			record.body[0] = std::isfinite(frame.settings.windTime) ? frame.settings.windTime : 0.0f;
			record.body[1] = std::isfinite(frame.settings.windFactor) ? frame.settings.windFactor : 0.0f;
			record.body[2] = std::isfinite(frame.settings.area) ? frame.settings.area : 0.0f;
			record.body[3] = std::isfinite(frame.settings.mass) ? frame.settings.mass : 0.0f;
			if (std::isfinite(frame.settings.lift.x) && std::isfinite(frame.settings.lift.y) && std::isfinite(frame.settings.lift.z)) {
				record.lift[0] = frame.settings.lift.x;
				record.lift[1] = frame.settings.lift.y;
				record.lift[2] = frame.settings.lift.z;
			}
			const ClothFacing& facing = frame.settings.facing;
			const float gravityLength = Length(frame.settings.gravity);
			if (IsFiniteVector(facing.spine) && IsFiniteVector(facing.rest) && std::isfinite(gravityLength) && gravityLength > 0.0f) {
				record.lift[3] = Dot(facing.spine, Cross(frame.settings.gravity * (-1.0f / gravityLength), facing.rest));
				record.rest[0] = facing.rest.x;
				record.rest[1] = facing.rest.y;
				record.rest[2] = facing.rest.z;
				record.rest[3] = Dot(facing.spine, facing.rest);
			}
			recordScratch.push_back(record);
		}
		if (recordScratch.size() > kMaxDispatchGroups)
			return false;
		if (recordScratch.empty())
			return true;

		try {
			EnsurePool<ClothGpu::Pin>(pins, pinCapacity, static_cast<std::uint32_t>(pinScratch.size()), "SmpPhysics::ClothXpbd pins");
			Util::UpdateBufferSlots(pins->resource.get(), 0u, pinScratch);
			EnsurePool<ClothGpu::ClothClaimRecord>(claimRecords, claimRecordCapacity, static_cast<std::uint32_t>(recordScratch.size()), "SmpPhysics::ClothXpbd claim records");
			Util::UpdateBufferSlots(claimRecords->resource.get(), 0u, recordScratch);

			CS_GPU_PASS("SmpPhysics::ClothXpbd");
			ID3D11ShaderResourceView* sources[kSourceCount] = {};
			sources[1] = a_views.trees;
			sources[2] = a_views.treeInputs;
			sources[6] = a_views.colliders;
			sources[7] = a_views.drivers;
			sources[8] = a_views.surfaces;
			sources[9] = a_views.surfaceTriangles;
			sources[10] = a_views.surfaceNodes;
			sources[18] = a_views.worldTriangles;
			sources[19] = a_views.worldNodes;
			sources[24] = edges->srv.get();
			sources[25] = batchEdges->srv.get();
			sources[26] = tethers->srv.get();
			sources[27] = pins->srv.get();
			sources[28] = batchTable->srv.get();
			sources[kClothClaimRecordsRegister] = claimRecords->srv.get();
			ID3D11UnorderedAccessView* targets[kTargetCount] = { particles->uav.get(), lambdas->uav.get() };
			const bool fitsGroupMemory = std::ranges::all_of(recordScratch, [](const ClothGpu::ClothClaimRecord& a_record) { return a_record.particleCount <= ClothGpu::kClothLocalParticles; });
			context->CSSetShader(fitsGroupMemory ? solveFrameLocalShader->get() : solveFrameShader->get(), nullptr, 0);
			context->CSSetShaderResources(0, kSourceCount, sources);
			context->CSSetUnorderedAccessViews(0, kTargetCount, targets, nullptr);
			context->Dispatch(static_cast<UINT>(recordScratch.size()), 1, 1);
			UnbindSolve(context);
		} catch (const std::exception& error) {
			UnbindSolve(context);
			logger::warn("{} cloth dispatch failed: {}", kLogPrefix, error.what());
			return false;
		}
		return true;
	}

	ClothGpuSolver::ParticleRange ClothGpuSolver::ParticleView(std::uint64_t a_token) const
	{
		const auto found = claimIndex.find(a_token);
		if (found == claimIndex.end())
			return {};
		const Claim& claim = claims[found->second];
		if (!claim.pooled || !particles)
			return {};
		return { particles->srv.get(), claim.particleOffset, static_cast<std::uint32_t>(claim.packed.particles.size()) };
	}

	bool ClothGpuSolver::BeginRead(std::uint64_t a_token, ParticleRead& a_read) const
	{
		a_read.pending = false;
		const auto found = claimIndex.find(a_token);
		if (found == claimIndex.end())
			return false;
		const Claim& claim = claims[found->second];
		ID3D11DeviceContext* context = globals::d3d::context;
		if (!globals::d3d::device || !context || !claim.pooled || !particles)
			return false;
		const std::uint32_t count = static_cast<std::uint32_t>(claim.packed.particles.size());
		const std::uint32_t bytes = count * static_cast<std::uint32_t>(sizeof(ClothGpu::Particle));
		try {
			if (!a_read.staging || a_read.count != count) {
				const Buffer staging(StagingBufferDesc(bytes), nullptr, "SmpPhysics::ClothXpbd readback");
				a_read.staging = staging.resource;
				a_read.count = count;
			}
		} catch (const std::exception& error) {
			logger::warn("{} cloth readback failed: {}", kLogPrefix, error.what());
			return false;
		}
		const D3D11_BOX box = ByteRange(claim.particleOffset * static_cast<std::uint32_t>(sizeof(ClothGpu::Particle)), bytes);
		context->CopySubresourceRegion(a_read.staging.get(), 0, 0, 0, 0, particles->resource.get(), 0, &box);
		a_read.pending = true;
		return true;
	}

	bool ClothGpuSolver::MapRead(ParticleRead& a_read, UINT a_flags, std::vector<ClothGpu::Particle>& a_out)
	{
		ID3D11DeviceContext* context = globals::d3d::context;
		if (!a_read.pending || !context)
			return false;
		std::vector<ClothGpu::Particle> read(a_read.count);
		D3D11_MAPPED_SUBRESOURCE mapped{};
		const HRESULT result = context->Map(a_read.staging.get(), 0, D3D11_MAP_READ, a_flags, &mapped);
		if (result == DXGI_ERROR_WAS_STILL_DRAWING)
			return false;
		a_read.pending = false;
		if (FAILED(result))
			return false;
		std::memcpy(read.data(), mapped.pData, read.size() * sizeof(ClothGpu::Particle));
		context->Unmap(a_read.staging.get(), 0);
		a_out = std::move(read);
		return true;
	}

	bool ClothGpuSolver::FinishRead(ParticleRead& a_read, std::vector<ClothGpu::Particle>& a_out) const
	{
		return MapRead(a_read, D3D11_MAP_FLAG_DO_NOT_WAIT, a_out);
	}

	bool ClothGpuSolver::ReadParticles(std::uint64_t a_token, std::vector<ClothGpu::Particle>& a_out) const
	{
		ParticleRead read;
		return BeginRead(a_token, read) && MapRead(read, 0, a_out);
	}
}
