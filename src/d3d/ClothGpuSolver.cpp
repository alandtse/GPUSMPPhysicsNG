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
		constexpr std::uint32_t kSourceCount = 5;  // t0..t4: edges, batchEdges, tethers, colliders, drivers
		constexpr std::uint32_t kTargetCount = 2;  // u0 particles, u1 lambdas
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
		for (auto* shader : { &predictShader, &resetLambdaShader, &solveBatchShader, &solveTethersShader, &velocityShader, &contactsShader }) {
			if (*shader)
				(*shader)->Reset();
		}
	}

	std::vector<Util::ShaderJob> ClothGpuSolver::ShaderJobs()
	{
		return {
			{ kClothShaderPath, kShaderTarget, "ClothPredict" },
			{ kClothShaderPath, kShaderTarget, "ClothResetLambda" },
			{ kClothShaderPath, kShaderTarget, "ClothSolveBatch" },
			{ kClothShaderPath, kShaderTarget, "ClothSolveTethers" },
			{ kClothShaderPath, kShaderTarget, "ClothVelocity" },
			{ kClothShaderPath, kShaderTarget, "ClothContacts" },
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
		const auto make = [](std::unique_ptr<Util::LazyShader<ID3D11ComputeShader>>& a_shader) {
			if (!a_shader)
				a_shader = std::make_unique<Util::LazyShader<ID3D11ComputeShader>>();
		};
		make(predictShader);
		make(resetLambdaShader);
		make(solveBatchShader);
		make(solveTethersShader);
		make(velocityShader);
		make(contactsShader);
		const std::vector<std::pair<const char*, const char*>> defines;
		try {
			if (!predictShader->Get(kClothShaderPath, defines, kShaderTarget, "ClothPredict", "SmpPhysics::ClothXpbdCS ClothPredict") ||
				!resetLambdaShader->Get(kClothShaderPath, defines, kShaderTarget, "ClothResetLambda", "SmpPhysics::ClothXpbdCS ClothResetLambda") ||
				!solveBatchShader->Get(kClothShaderPath, defines, kShaderTarget, "ClothSolveBatch", "SmpPhysics::ClothXpbdCS ClothSolveBatch") ||
				!solveTethersShader->Get(kClothShaderPath, defines, kShaderTarget, "ClothSolveTethers", "SmpPhysics::ClothXpbdCS ClothSolveTethers") ||
				!velocityShader->Get(kClothShaderPath, defines, kShaderTarget, "ClothVelocity", "SmpPhysics::ClothXpbdCS ClothVelocity") ||
				!contactsShader->Get(kClothShaderPath, defines, kShaderTarget, "ClothContacts", "SmpPhysics::ClothXpbdCS ClothContacts")) {
				Fail("the cloth solver compute shaders did not compile; cloth stays at the engine's pose");
				return false;
			}
		} catch (const std::exception& error) {
			Fail("the cloth solver compute shaders did not compile; cloth stays at the engine's pose");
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
			claim.particles = MakeWritable(&claim.packed.particles, static_cast<std::uint32_t>(claim.packed.particles.size()), "SmpPhysics::ClothXpbd particles", true);
			claim.lambdas = MakeWritable<float>(nullptr, static_cast<std::uint32_t>(claim.packed.edges.size()), "SmpPhysics::ClothXpbd lambdas", false);
			claim.edges = MakeStatic(claim.packed.edges, "SmpPhysics::ClothXpbd edges");
			claim.batchEdges = MakeStatic(claim.packed.batchEdges, "SmpPhysics::ClothXpbd batchEdges");
			claim.tethers = MakeStatic(claim.packed.tethers, "SmpPhysics::ClothXpbd tethers");
			claim.colliders = MakeStatic(std::vector<GpuRig::ColliderPacked>{}, "SmpPhysics::ClothXpbd colliders");
			claim.drivers = MakeStatic(std::vector<GpuRig::DriverWorld>{}, "SmpPhysics::ClothXpbd drivers");
			claim.constants = std::make_unique<ConstantBuffer>(ConstantBufferDesc<ClothGpu::Params>(true), "SmpPhysics::ClothXpbd params");
			const auto existing = claimIndex.find(a_token);
			if (existing != claimIndex.end()) {
				claims[existing->second] = std::move(claim);
			} else {
				claimIndex[a_token] = claims.size();
				claims.push_back(std::move(claim));
			}
		} catch (const std::exception& error) {
			logger::warn("{} cloth claim {} buffer error: {}", kLogPrefix, a_token, error.what());
			a_reason = "the cloth claim's buffers could not be allocated";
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
	}

	void ClothGpuSolver::SyncColliders(Claim& a_claim, const std::vector<GpuRig::ColliderPacked>& a_records)
	{
		if (!a_claim.colliders || a_claim.colliderRecords.size() != a_records.size()) {
			a_claim.colliders = MakeStatic(a_records, "SmpPhysics::ClothXpbd colliders");
			a_claim.colliderRecords = a_records;
			return;
		}
		if (!GpuRig::SameColliders(a_claim.colliderRecords, a_records)) {
			Util::UpdateBufferSlots(a_claim.colliders->resource.get(), 0u, a_records);
			a_claim.colliderRecords = a_records;
		}
	}

	void ClothGpuSolver::SyncDrivers(Claim& a_claim, const std::vector<GpuRig::DriverWorld>& a_records)
	{
		if (!a_claim.drivers || a_claim.driverRecords.size() != a_records.size()) {
			a_claim.drivers = MakeStatic(a_records, "SmpPhysics::ClothXpbd drivers");
			a_claim.driverRecords = a_records;
			return;
		}
		if (std::memcmp(a_claim.driverRecords.data(), a_records.data(), a_records.size() * sizeof(GpuRig::DriverWorld)) != 0) {
			Util::UpdateBufferSlots(a_claim.drivers->resource.get(), 0u, a_records);
			a_claim.driverRecords = a_records;
		}
	}

	bool ClothGpuSolver::Dispatch(const std::vector<FrameClaim>& a_frame)
	{
		if (!available || claims.empty() || a_frame.empty())
			return false;
		auto* context = globals::d3d::context;
		if (!context || !EnsureShaders())
			return false;

		ZoneNamedN(dispatchZone, "SmpPhysics::ClothDispatch", true);
		try {
			for (const FrameClaim& frame : a_frame) {
				const auto found = claimIndex.find(frame.token);
				if (found == claimIndex.end())
					continue;
				if (!std::isfinite(frame.deltaTime) || !(frame.deltaTime > 0.0f))
					continue;
				Claim& claim = claims[found->second];
				if (frame.colliders && !frame.colliders->empty())
					SyncColliders(claim, *frame.colliders);
				if (frame.drivers && !frame.drivers->empty())
					SyncDrivers(claim, *frame.drivers);

				const std::uint32_t substeps = std::clamp(frame.settings.substeps, 1u, kMaxSubsteps);
				const std::uint32_t iterations = std::clamp(frame.settings.iterations, 1u, kMaxIterations);
				const std::uint32_t particleCount = static_cast<std::uint32_t>(claim.packed.particles.size());
				const std::uint32_t edgeCount = static_cast<std::uint32_t>(claim.packed.edges.size());
				const float dtSub = frame.deltaTime / static_cast<float>(substeps);
				const float damping = std::isfinite(frame.settings.damping) && frame.settings.damping > 0.0f ? frame.settings.damping : 0.0f;

				ClothGpu::Params params{};
				params.gravity[0] = frame.settings.gravity.x;
				params.gravity[1] = frame.settings.gravity.y;
				params.gravity[2] = frame.settings.gravity.z;
				params.wind[0] = frame.settings.wind.x;
				params.wind[1] = frame.settings.wind.y;
				params.wind[2] = frame.settings.wind.z;
				params.dtSub = dtSub;
				params.dampingFactor = std::exp(-damping * dtSub);
				params.particleCount = particleCount;
				params.edgeCount = edgeCount;
				params.batchOffset = 0u;
				params.batchCount = 0u;
				params.tetherCount = static_cast<std::uint32_t>(claim.packed.tethers.size());
				params.colliderCount = frame.colliders ? static_cast<std::uint32_t>(frame.colliders->size()) : 0u;
				params.driverCount = frame.drivers ? static_cast<std::uint32_t>(frame.drivers->size()) : 0u;
				params.particleRadius = frame.particleRadius;
				params.batchLength = static_cast<std::uint32_t>(claim.packed.batchEdges.size());

				ID3D11Buffer* constantBuffer = claim.constants->CB();
				ID3D11ShaderResourceView* sources[kSourceCount] = { claim.edges->srv.get(), claim.batchEdges->srv.get(), claim.tethers->srv.get(),
					claim.colliders->srv.get(), claim.drivers->srv.get() };
				ID3D11UnorderedAccessView* targets[kTargetCount] = { claim.particles->uav.get(), claim.lambdas->uav.get() };

				CS_GPU_PASS("SmpPhysics::ClothXpbd");
				context->CSSetConstantBuffers(0, 1, &constantBuffer);
				context->CSSetShaderResources(0, kSourceCount, sources);
				context->CSSetUnorderedAccessViews(0, kTargetCount, targets, nullptr);
				if (frame.pins) {
					for (const auto& [index, target] : *frame.pins) {
						if (index >= particleCount)
							continue;
						const ClothGpu::Particle& source = claim.packed.particles[index];
						ClothGpu::Particle record{};
						record.position[0] = target.x;
						record.position[1] = target.y;
						record.position[2] = target.z;
						record.inverseMass = source.inverseMass;
						record.previous[0] = target.x;
						record.previous[1] = target.y;
						record.previous[2] = target.z;
						record.windFactor = source.windFactor;
						const D3D11_BOX box = ByteRange(index * static_cast<std::uint32_t>(sizeof(ClothGpu::Particle)),
							static_cast<std::uint32_t>(sizeof(ClothGpu::Particle)));
						context->UpdateSubresource(claim.particles->resource.get(), 0, &box, &record, 0, 0);
					}
				}
				for (std::uint32_t substep = 0; substep < substeps; ++substep) {
					params.batchOffset = 0u;
					params.batchCount = 0u;
					claim.constants->Update(params);
					context->CSSetShader(predictShader->get(), nullptr, 0);
					context->Dispatch(GroupsAtLeastOne(particleCount), 1, 1);
					context->CSSetShader(resetLambdaShader->get(), nullptr, 0);
					context->Dispatch(GroupsAtLeastOne(edgeCount), 1, 1);
					for (std::uint32_t iteration = 0; iteration < iterations; ++iteration) {
						for (std::size_t batch = 0; batch < claim.packed.batchCounts.size(); ++batch) {
							params.batchOffset = claim.packed.batchOffsets[batch];
							params.batchCount = claim.packed.batchCounts[batch];
							claim.constants->Update(params);
							context->CSSetShader(solveBatchShader->get(), nullptr, 0);
							context->Dispatch(GroupsAtLeastOne(params.batchCount), 1, 1);
						}
						for (std::size_t batch = 0; batch < claim.packed.tetherBatchCounts.size(); ++batch) {
							params.batchOffset = claim.packed.tetherBatchOffsets[batch];
							params.batchCount = claim.packed.tetherBatchCounts[batch];
							claim.constants->Update(params);
							context->CSSetShader(solveTethersShader->get(), nullptr, 0);
							context->Dispatch(GroupsAtLeastOne(params.batchCount), 1, 1);
						}
						if (params.colliderCount > 0u) {
							context->CSSetShader(contactsShader->get(), nullptr, 0);
							context->Dispatch(GroupsAtLeastOne(particleCount), 1, 1);
						}
					}
					context->CSSetShader(velocityShader->get(), nullptr, 0);
					context->Dispatch(GroupsAtLeastOne(particleCount), 1, 1);
				}
				ID3D11ShaderResourceView* noSources[kSourceCount] = {};
				ID3D11UnorderedAccessView* noTargets[kTargetCount] = {};
				ID3D11Buffer* noConstant = nullptr;
				context->CSSetShaderResources(0, kSourceCount, noSources);
				context->CSSetUnorderedAccessViews(0, kTargetCount, noTargets, nullptr);
				context->CSSetConstantBuffers(0, 1, &noConstant);
				context->CSSetShader(nullptr, nullptr, 0);
			}
		} catch (const std::exception& error) {
			logger::warn("{} cloth dispatch failed: {}", kLogPrefix, error.what());
			return false;
		}
		return true;
	}

	ID3D11ShaderResourceView* ClothGpuSolver::ParticleView(std::uint64_t a_token) const
	{
		const auto found = claimIndex.find(a_token);
		if (found == claimIndex.end())
			return nullptr;
		const Claim& claim = claims[found->second];
		return claim.particles ? claim.particles->srv.get() : nullptr;
	}

	bool ClothGpuSolver::ReadParticles(std::uint64_t a_token, std::vector<ClothGpu::Particle>& a_out) const
	{
		const auto found = claimIndex.find(a_token);
		if (found == claimIndex.end())
			return false;
		const Claim& claim = claims[found->second];
		ID3D11Device* device = globals::d3d::device;
		ID3D11DeviceContext* context = globals::d3d::context;
		if (!device || !context || !claim.particles)
			return false;
		const std::size_t count = claim.packed.particles.size();
		const std::uint32_t bytes = static_cast<std::uint32_t>(count * sizeof(ClothGpu::Particle));
		try {
			const Buffer staging(StagingBufferDesc(bytes), nullptr, "SmpPhysics::ClothXpbd readback");
			context->CopyResource(staging.resource.get(), claim.particles->resource.get());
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
