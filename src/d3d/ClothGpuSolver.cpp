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
#include <utility>

namespace SmpPhysics
{
	namespace
	{
		constexpr const wchar_t* kClothShaderPath = L"SmpPhysics\\ClothXpbdCS.hlsl";
		constexpr std::uint32_t kMaxSubsteps = 16;
		constexpr std::uint32_t kMaxIterations = 32;
		constexpr std::uint32_t kSourceCount = 8;  // t0..t7: edges, batchEdges, tethers, colliders, drivers, pins, batchTable, claimRecords
		constexpr std::uint32_t kTargetCount = 2;  // u0 particles, u1 lambdas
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
	}

	std::vector<Util::ShaderJob> ClothGpuSolver::ShaderJobs()
	{
		return {
			{ kClothShaderPath, kShaderTarget, "ClothSolveFrame" },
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
		const std::vector<std::pair<const char*, const char*>> defines;
		try {
			if (!solveFrameShader->Get(kClothShaderPath, defines, kShaderTarget, "ClothSolveFrame", "SmpPhysics::ClothXpbdCS ClothSolveFrame")) {
				Fail("the cloth solver compute shader did not compile; cloth stays at the engine's pose");
				return false;
			}
		} catch (const std::exception& error) {
			Fail("the cloth solver compute shader did not compile; cloth stays at the engine's pose");
			logger::warn("{} shader error: {}", kLogPrefix, error.what());
			return false;
		}
		return true;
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

	bool ClothGpuSolver::Dispatch(const std::vector<FrameClaim>& a_frame)
	{
		if (!available || claims.empty() || a_frame.empty())
			return false;
		if (claims.size() > kMaxDispatchGroups)
			return false;
		auto* context = globals::d3d::context;
		if (!context || !EnsureShaders())
			return false;
		ID3D11ComputeShader* solveShader = solveFrameShader ? solveFrameShader->get() : nullptr;
		if (!solveShader)
			return false;

		ZoneNamedN(dispatchZone, "SmpPhysics::ClothDispatch", true);
		if (layoutDirty && !RebuildLayout(context))
			return false;

		recordScratch.clear();
		pinScratch.clear();
		colliderScratch.clear();
		driverScratch.clear();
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
			record.colliderOffset = static_cast<std::uint32_t>(colliderScratch.size());
			record.colliderCount = 0u;
			if (frame.colliders && !frame.colliders->empty()) {
				colliderScratch.insert(colliderScratch.end(), frame.colliders->begin(), frame.colliders->end());
				record.colliderCount = static_cast<std::uint32_t>(frame.colliders->size());
			}
			record.driverOffset = static_cast<std::uint32_t>(driverScratch.size());
			record.driverCount = 0u;
			if (frame.drivers && !frame.drivers->empty()) {
				driverScratch.insert(driverScratch.end(), frame.drivers->begin(), frame.drivers->end());
				record.driverCount = static_cast<std::uint32_t>(frame.drivers->size());
			}
			record.substeps = std::clamp(frame.settings.substeps, 1u, kMaxSubsteps);
			record.iterations = std::clamp(frame.settings.iterations, 1u, kMaxIterations);
			const float dtSub = frame.deltaTime / static_cast<float>(record.substeps);
			const float damping = std::isfinite(frame.settings.damping) && frame.settings.damping > 0.0f ? frame.settings.damping : 0.0f;
			record.gravity[0] = frame.settings.gravity.x;
			record.gravity[1] = frame.settings.gravity.y;
			record.gravity[2] = frame.settings.gravity.z;
			record.gravity[3] = dtSub;
			record.wind[0] = frame.settings.wind.x;
			record.wind[1] = frame.settings.wind.y;
			record.wind[2] = frame.settings.wind.z;
			record.wind[3] = std::exp(-damping * dtSub);
			record.radius[0] = frame.particleRadius;
			recordScratch.push_back(record);
		}
		if (recordScratch.size() > kMaxDispatchGroups)
			return false;
		if (recordScratch.empty())
			return true;

		try {
			const std::uint32_t previousColliderCapacity = colliderCapacity;
			EnsurePool<GpuRig::ColliderPacked>(colliders, colliderCapacity, static_cast<std::uint32_t>(colliderScratch.size()), "SmpPhysics::ClothXpbd colliders");
			if (colliderCapacity != previousColliderCapacity)
				lastColliders.clear();
			if (!GpuRig::SameColliders(lastColliders, colliderScratch)) {
				if (!colliderScratch.empty())
					Util::UpdateBufferSlots(colliders->resource.get(), 0u, colliderScratch);
				lastColliders = colliderScratch;
			}
			const std::uint32_t previousDriverCapacity = driverCapacity;
			EnsurePool<GpuRig::DriverWorld>(drivers, driverCapacity, static_cast<std::uint32_t>(driverScratch.size()), "SmpPhysics::ClothXpbd drivers");
			if (driverCapacity != previousDriverCapacity)
				lastDrivers.clear();
			const bool driversChanged = lastDrivers.size() != driverScratch.size() ||
			                            (!driverScratch.empty() && std::memcmp(lastDrivers.data(), driverScratch.data(), driverScratch.size() * sizeof(GpuRig::DriverWorld)) != 0);
			if (driversChanged) {
				if (!driverScratch.empty())
					Util::UpdateBufferSlots(drivers->resource.get(), 0u, driverScratch);
				lastDrivers = driverScratch;
			}
			EnsurePool<ClothGpu::Pin>(pins, pinCapacity, static_cast<std::uint32_t>(pinScratch.size()), "SmpPhysics::ClothXpbd pins");
			Util::UpdateBufferSlots(pins->resource.get(), 0u, pinScratch);
			EnsurePool<ClothGpu::ClothClaimRecord>(claimRecords, claimRecordCapacity, static_cast<std::uint32_t>(recordScratch.size()), "SmpPhysics::ClothXpbd claim records");
			Util::UpdateBufferSlots(claimRecords->resource.get(), 0u, recordScratch);

			CS_GPU_PASS("SmpPhysics::ClothXpbd");
			ID3D11ShaderResourceView* sources[kSourceCount] = { edges->srv.get(), batchEdges->srv.get(), tethers->srv.get(), colliders->srv.get(),
				drivers->srv.get(), pins->srv.get(), batchTable->srv.get(), claimRecords->srv.get() };
			ID3D11UnorderedAccessView* targets[kTargetCount] = { particles->uav.get(), lambdas->uav.get() };
			context->CSSetShader(solveShader, nullptr, 0);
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

	bool ClothGpuSolver::ReadParticles(std::uint64_t a_token, std::vector<ClothGpu::Particle>& a_out) const
	{
		const auto found = claimIndex.find(a_token);
		if (found == claimIndex.end())
			return false;
		const Claim& claim = claims[found->second];
		ID3D11Device* device = globals::d3d::device;
		ID3D11DeviceContext* context = globals::d3d::context;
		if (!device || !context || !claim.pooled || !particles)
			return false;
		const std::size_t count = claim.packed.particles.size();
		const std::uint32_t bytes = static_cast<std::uint32_t>(count * sizeof(ClothGpu::Particle));
		try {
			const Buffer staging(StagingBufferDesc(bytes), nullptr, "SmpPhysics::ClothXpbd readback");
			const D3D11_BOX box = ByteRange(claim.particleOffset * static_cast<std::uint32_t>(sizeof(ClothGpu::Particle)), bytes);
			context->CopySubresourceRegion(staging.resource.get(), 0, 0, 0, 0, particles->resource.get(), 0, &box);
			D3D11_MAPPED_SUBRESOURCE mapped{};
			if (FAILED(context->Map(staging.resource.get(), 0, D3D11_MAP_READ, 0, &mapped)))
				return false;
			std::vector<ClothGpu::Particle> read(count);
			std::memcpy(read.data(), mapped.pData, bytes);
			context->Unmap(staging.resource.get(), 0);
			a_out = std::move(read);
			return true;
		} catch (const std::exception& error) {
			logger::warn("{} cloth readback failed: {}", kLogPrefix, error.what());
			return false;
		}
	}
}
