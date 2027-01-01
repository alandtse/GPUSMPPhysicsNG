#include "GpuSolver.h"

#include "ClothGpuSolver.h"
#include "ClothVertexOutput.h"
#include "DeviceRemoval.h"
#include "Globals.h"
#include "GpuPass.h"
#include "SolverBuffers.h"
#include "Utils/D3D.h"
#include "d3d/ContextLock.h"
#include "smp/GpuViews.h"
#include "smp/RigidRigBuilder.h"
#include "smp/WorldPool.h"

#include <algorithm>
#include <bit>
#include <cstring>
#include <exception>
#include <thread>
#include <utility>

namespace SmpPhysics
{
	namespace
	{
		constexpr const wchar_t* kShaderPath = L"SmpPhysics\\ContactCS.hlsl";
		constexpr const wchar_t* kSurfacePrepPath = L"SmpPhysics\\SurfacePrepCS.hlsl";
		constexpr std::uint32_t kInitialBlocks = 4;
		constexpr int kAllocationPasses = 2;  ///< Search the free blocks, then once more after growing the pool.

		std::uint32_t Groups(std::uint32_t a_threads) noexcept
		{
			return SmpPhysics::DispatchGroups(a_threads, kThreadsPerGroup);
		}

		constexpr std::uint32_t kMinimumSurfaceCapacity = 64;
		constexpr std::uint32_t kStepTargetCount = 8;
		constexpr std::uint32_t kSurfacePrepViewCount = 7;    ///< t0..t6: the prep records and the drivers.
		constexpr std::uint32_t kSurfacePrepTargetCount = 5;  ///< u0..u4: scratch, then the contact pass's inputs.
		constexpr std::size_t kMaxSurfaceThreads = 4;
		/** @brief How far a surface vertex may sit from where its cached pose put it before the surface is rebuilt, in Skyrim units. */
		constexpr float kSurfaceReuseDrift = 0.05f;
		/** @brief The vertex distance from a driver that a rotation of it is charged at, in Skyrim units; the head and torso proxies fit within it. */
		constexpr float kSurfaceReuseRadius = 80.0f;

		/** @brief The most any vertex skinned to a_drivers can have moved between the two lists. */
		float SurfaceDrift(const std::vector<int>& a_drivers, const std::vector<Transform>& a_from, const std::vector<Transform>& a_to) noexcept
		{
			float drift = 0.0f;
			for (const int driver : a_drivers) {
				const Transform& from = a_from[static_cast<std::size_t>(driver)];
				const Transform& to = a_to[static_cast<std::size_t>(driver)];
				const float sign = from.rotation.w * to.rotation.w + from.rotation.x * to.rotation.x +
				                               from.rotation.y * to.rotation.y + from.rotation.z * to.rotation.z <
				                           0.0f ?
				                       -1.0f :
				                       1.0f;
				const float dw = from.rotation.w - sign * to.rotation.w;
				const float dx = from.rotation.x - sign * to.rotation.x;
				const float dy = from.rotation.y - sign * to.rotation.y;
				const float dz = from.rotation.z - sign * to.rotation.z;
				const float angle = 2.0f * std::sqrt(dw * dw + dx * dx + dy * dy + dz * dz);
				drift = std::max(drift, Length(to.translation - from.translation) + kSurfaceReuseRadius * angle);
			}
			return drift;
		}

		/** @brief The element count a buffer is recreated with when a_needed no longer fits a_capacity: at least double, so growth is rare. */
		constexpr std::uint32_t GrownCapacity(std::uint32_t a_needed, std::uint32_t a_capacity) noexcept
		{
			return std::max(a_needed, a_capacity * 2u);
		}

		/**
		 * @brief Rewrites a_data into a structured buffer, growing it first when it does not fit.
		 * @param a_resident Keeps the buffer in GPU memory rather than CPU-writable. A list every thread of a pass reads each step belongs
		 *        there: read from a CPU-writable buffer, the contact passes took four fifths of the frame.
		 * @param a_firstChanged With a_resident, the first element of a_data that differs from what the buffer holds; a buffer that had to grow is empty and takes all of it.
		 * @return false when the buffer could not be mapped.
		 */
		template <typename T>
		bool UploadDynamic(std::unique_ptr<Buffer>& a_buffer, winrt::com_ptr<ID3D11ShaderResourceView>& a_srv,
			std::uint32_t& a_capacity, const std::vector<T>& a_data, const char* a_name, bool a_resident = false, std::uint32_t a_firstChanged = 0u)
		{
			const std::uint32_t needed = std::max<std::uint32_t>(1u, static_cast<std::uint32_t>(a_data.size()));
			bool grown = false;
			if (!a_buffer || needed > a_capacity) {
				grown = true;
				try {
					const std::uint32_t capacity = std::max(GrownCapacity(needed, a_capacity), kMinimumSurfaceCapacity);
					auto buffer = std::make_unique<Buffer>(StructuredBufferDesc<T>(capacity, false, !a_resident), nullptr, a_name);
					buffer->CreateSRV(StructuredSrvDesc(capacity));
					a_capacity = capacity;
					a_srv = buffer->srv;
					a_buffer = std::move(buffer);
				} catch (const std::exception& error) {
					logger::warn("{} {} allocation failed: {}", kLogPrefix, a_name, error.what());
					return false;
				}
			}
			if (a_data.empty())
				return true;
			if (a_resident) {
				if (grown || a_firstChanged == 0u) {
					Util::UpdateBufferSlots(a_buffer->resource.get(), 0u, a_data);
				} else if (a_firstChanged < a_data.size()) {
					const std::vector<T> tail(a_data.begin() + a_firstChanged, a_data.end());
					Util::UpdateBufferSlots(a_buffer->resource.get(), a_firstChanged, tail);
				}
				return true;
			}
			return UploadDiscard(globals::d3d::context, a_buffer->resource.get(), a_data.data(), a_data.size() * sizeof(T));
		}

		/** @brief The rigid-body setup of a rig: SMP's world, the kinematic body each dynamic body hangs from, and its rest pose relative to it. */
		RigidGpuSolver::ClaimSetup BuildRigidSetup(std::uint64_t a_token, std::uint32_t a_boneOffset, const SmpRig& a_rig,
			const std::vector<Transform>& a_restWorld, const SolverParams& a_params)
		{
			ZoneScopedN("SmpPhysics::BuildRigidSetup");
			RigidGpuSolver::ClaimSetup setup;
			setup.token = a_token;
			setup.boneOffset = a_boneOffset;
			const std::vector<Transform> bodyRest = BodyFrames(a_rig, a_restWorld, a_params.bodyScale);
			setup.world = BuildRigidWorld(a_rig, bodyRest, a_params.bodyScale, a_params);
			setup.nodeFromBody = NodeFromBody(a_rig, a_params.bodyScale);
			const std::size_t bones = a_rig.bones.size();
			std::vector<int> parent(bones, -1);
			for (const RigJoint& joint : a_rig.joints)
				parent[static_cast<std::size_t>(joint.child)] = joint.parent;
			setup.parentBody = parent;
			setup.rootBody.assign(bones, -1);
			setup.restRelative.assign(bones, Transform{});
			for (std::size_t bone = 0; bone < bones; ++bone) {
				if (a_rig.bones[bone].kinematic)
					continue;
				int root = static_cast<int>(bone);
				for (std::size_t hops = 0; hops < bones && root >= 0 && !a_rig.bones[static_cast<std::size_t>(root)].kinematic; ++hops)
					root = parent[static_cast<std::size_t>(root)];
				if (root < 0 || !a_rig.bones[static_cast<std::size_t>(root)].kinematic)
					continue;
				setup.rootBody[bone] = root;
				setup.restRelative[bone] = bodyRest[static_cast<std::size_t>(root)].Inverse() * bodyRest[bone];
			}
			return setup;
		}
	}

	GpuSolver::~GpuSolver() = default;

	void GpuSolver::Fail(const char* a_reason)
	{
		if (!available)
			return;
		available = false;
		unavailableReason = a_reason;
		logger::warn("{} {}", kLogPrefix, a_reason);
	}

	bool GpuSolver::CheckDeviceRemoved()
	{
		if (!globals::d3d::device)
			return false;
		const HRESULT reason = globals::d3d::device->GetDeviceRemovedReason();
		if (reason == S_OK)
			return false;
		if (available) {
			logger::error("{} The Direct3D device was removed ({} 0x{:08X}) with {} claims, {} spheres, {} bone slots and frame {}; claims go back to hdtSMP64",
				kLogPrefix, DeviceRemovedName(reason), static_cast<std::uint32_t>(reason), claims.size(), sphereCount, slotCapacity, frameCounter);
			Fail("the Direct3D device was removed");
		}
		return true;
	}

	void GpuSolver::InvalidateShaders()
	{
		if (contactCullShader)
			contactCullShader->Reset();
		if (contactSphereShader)
			contactSphereShader->Reset();
		if (contactReduceShader)
			contactReduceShader->Reset();
		if (clothVertexShader)
			clothVertexShader->Reset();
		if (clothTriangleShader)
			clothTriangleShader->Reset();
		if (clothFoldShader)
			clothFoldShader->Reset();
		if (surfaceBonesShader)
			surfaceBonesShader->Reset();
		if (surfacePoseShader)
			surfacePoseShader->Reset();
		if (surfaceTrianglesShader)
			surfaceTrianglesShader->Reset();
		if (surfaceLeavesShader)
			surfaceLeavesShader->Reset();
		if (surfaceRefitShader)
			surfaceRefitShader->Reset();
		rigidSolver.InvalidateShaders();
		contactContractChecked = false;
		surfacePrepActive = false;
		surfacePrepDirty = true;
	}

	std::vector<Util::ShaderJob> GpuSolver::ShaderJobs()
	{
		auto jobs = RigidGpuSolver::ShaderJobs();
		const std::vector<Util::ShaderJob> clothJobs = ClothGpuSolver::ShaderJobs();
		jobs.insert(jobs.end(), clothJobs.begin(), clothJobs.end());
		const std::vector<Util::ShaderJob> clothOutJobs = ClothVertexOutput::ShaderJobs();
		jobs.insert(jobs.end(), clothOutJobs.begin(), clothOutJobs.end());
		for (const char* entry : { "ContactCull", "ContactSpheres", "ContactReduce", "ClothVertices", "ClothTriangles" })
			jobs.push_back({ kShaderPath, kShaderTarget, entry });
		for (const char* entry : { "SurfaceBones", "SurfacePose", "SurfaceTriangles", "SurfaceLeaves", "SurfaceRefit" })
			jobs.push_back({ kSurfacePrepPath, kShaderTarget, entry });
		return jobs;
	}

	std::string GpuSolver::CheckContactContract(const wchar_t* a_path, const std::vector<std::pair<const char*, const char*>>& a_defines)
	{
		const auto blob = Util::CompileShaderBlob(a_path, a_defines, kShaderTarget, "ContactCull");
		const std::optional<Util::ShaderContract> contract = Util::ReflectShaderContract(blob.get());
		if (!contract)
			return {};
		return Util::ShaderContractMismatch(*contract, static_cast<std::uint32_t>(sizeof(GpuSolverConstants)), kStepViewCount);
	}

	bool GpuSolver::EnsureShaders()
	{
		ZoneScopedN("SmpPhysics::EnsureShaders");
		if (!available)
			return false;
		if (!globals::d3d::device) {
			Fail("the GPU solver backend needs a Direct3D device; claimed hair stays at the engine's pose");
			return false;
		}
		if (!contactCullShader)
			contactCullShader = std::make_unique<Util::LazyShader<ID3D11ComputeShader>>();
		if (!contactSphereShader)
			contactSphereShader = std::make_unique<Util::LazyShader<ID3D11ComputeShader>>();
		if (!contactReduceShader)
			contactReduceShader = std::make_unique<Util::LazyShader<ID3D11ComputeShader>>();
		if (!clothVertexShader)
			clothVertexShader = std::make_unique<Util::LazyShader<ID3D11ComputeShader>>();
		if (!clothTriangleShader)
			clothTriangleShader = std::make_unique<Util::LazyShader<ID3D11ComputeShader>>();
		if (!clothFoldShader)
			clothFoldShader = std::make_unique<Util::LazyShader<ID3D11ComputeShader>>();
		if (!surfaceBonesShader)
			surfaceBonesShader = std::make_unique<Util::LazyShader<ID3D11ComputeShader>>();
		if (!surfacePoseShader)
			surfacePoseShader = std::make_unique<Util::LazyShader<ID3D11ComputeShader>>();
		if (!surfaceTrianglesShader)
			surfaceTrianglesShader = std::make_unique<Util::LazyShader<ID3D11ComputeShader>>();
		if (!surfaceLeavesShader)
			surfaceLeavesShader = std::make_unique<Util::LazyShader<ID3D11ComputeShader>>();
		if (!surfaceRefitShader)
			surfaceRefitShader = std::make_unique<Util::LazyShader<ID3D11ComputeShader>>();
		const std::vector<std::pair<const char*, const char*>> defines;
		try {
			if (!contactCullShader->Get(kShaderPath, defines, kShaderTarget, "ContactCull", "SmpPhysics::ContactCS ContactCull") ||
				!contactSphereShader->Get(kShaderPath, defines, kShaderTarget, "ContactSpheres", "SmpPhysics::ContactCS ContactSpheres") ||
				!contactReduceShader->Get(kShaderPath, defines, kShaderTarget, "ContactReduce", "SmpPhysics::ContactCS ContactReduce") ||
				!clothVertexShader->Get(kShaderPath, defines, kShaderTarget, "ClothVertices", "SmpPhysics::ContactCS ClothVertices") ||
				!clothTriangleShader->Get(kShaderPath, defines, kShaderTarget, "ClothTriangles", "SmpPhysics::ContactCS ClothTriangles") ||
				!clothFoldShader->Get(kShaderPath, defines, kShaderTarget, "ClothFold", "SmpPhysics::ContactCS ClothFold")) {
				Fail("the GPU solver compute shader did not compile; claimed hair stays at the engine's pose");
				return false;
			}
			if (!contactContractChecked) {
				const std::string mismatch = CheckContactContract(kShaderPath, defines);
				if (!mismatch.empty()) {
					Fail(mismatch.c_str());
					return false;
				}
				contactContractChecked = true;
			}
		} catch (const std::exception& error) {
			Fail("the GPU solver compute shader did not compile; claimed hair stays at the engine's pose");
			logger::warn("{} shader error: {}", kLogPrefix, error.what());
			return false;
		}
		EnsureSurfacePrepShaders();
		return true;
	}

	bool GpuSolver::EnsureSurfacePrepShaders()
	{
		if (!available || !surfaceBonesShader || !surfacePoseShader || !surfaceTrianglesShader || !surfaceLeavesShader || !surfaceRefitShader)
			return false;
		const std::vector<std::pair<const char*, const char*>> defines;
		try {
			return surfaceBonesShader->Get(kSurfacePrepPath, defines, kShaderTarget, "SurfaceBones", "SmpPhysics::SurfacePrepCS SurfaceBones") &&
			       surfacePoseShader->Get(kSurfacePrepPath, defines, kShaderTarget, "SurfacePose", "SmpPhysics::SurfacePrepCS SurfacePose") &&
			       surfaceTrianglesShader->Get(kSurfacePrepPath, defines, kShaderTarget, "SurfaceTriangles", "SmpPhysics::SurfacePrepCS SurfaceTriangles") &&
			       surfaceLeavesShader->Get(kSurfacePrepPath, defines, kShaderTarget, "SurfaceLeaves", "SmpPhysics::SurfacePrepCS SurfaceLeaves") &&
			       surfaceRefitShader->Get(kSurfacePrepPath, defines, kShaderTarget, "SurfaceRefit", "SmpPhysics::SurfacePrepCS SurfaceRefit");
		} catch (const std::exception& error) {
			logger::warn("{} surface prep shader error: {}", kLogPrefix, error.what());
			return false;
		}
	}

	bool GpuSolver::CreateBuffers(std::uint32_t a_slots, std::uint32_t a_previousSlots)
	{
		try {
			return CreateBuffersUnchecked(a_slots, a_previousSlots);
		} catch (const std::exception& error) {
			logger::warn("{} buffer allocation failed: {}", kLogPrefix, error.what());
			return false;
		}
	}

	bool GpuSolver::CreateBuffersUnchecked(std::uint32_t a_slots, std::uint32_t a_previousSlots)
	{
		ZoneScopedN("SmpPhysics::CreateBuffers");
		auto* device = globals::d3d::device;
		auto* context = globals::d3d::context;
		if (!device || !context || a_slots == 0u)
			return false;

		winrt::com_ptr<ID3D11Buffer> previousWorlds;
		winrt::com_ptr<ID3D11Buffer> previousOutputs;
		if (a_previousSlots > 0u && worlds && outputs) {
			previousWorlds = worlds->resource;
			previousOutputs = outputs->resource;
		}

		trees = nullptr;
		spheres = nullptr;
		colliders = nullptr;
		inputs = nullptr;
		drivers = nullptr;
		driverDeltas = nullptr;
		worlds = nullptr;
		outputs = nullptr;
		boneTrees = nullptr;
		boneCloth = nullptr;
		boneClothSrv = nullptr;
		contacts = nullptr;
		boneTreesSrv = nullptr;
		contactsSrv = nullptr;
		contactsUav = nullptr;
		boneCullUav = nullptr;
		sphereHitsUav = nullptr;
		sphereHits = nullptr;
		sphereHitCapacity = 0u;
		treesSrv = nullptr;
		spheresSrv = nullptr;
		collidersSrv = nullptr;
		inputsSrv = nullptr;
		driversSrv = nullptr;
		driverDeltasSrv = nullptr;
		worldsSrv = nullptr;
		worldsUav = nullptr;
		outputsUav = nullptr;

		trees = std::make_unique<Buffer>(StructuredBufferDesc<GpuRig::TreeStatic>(a_slots, false, false), nullptr, "SmpPhysics::PoolTrees");
		trees->CreateSRV(StructuredSrvDesc(a_slots));
		treesSrv = trees->srv;
		spheres = std::make_unique<Buffer>(StructuredBufferDesc<GpuRig::BoneSpheres>(a_slots, false, false), nullptr, "SmpPhysics::PoolSpheres");
		spheres->CreateSRV(StructuredSrvDesc(a_slots));
		spheresSrv = spheres->srv;
		colliders = std::make_unique<Buffer>(StructuredBufferDesc<GpuRig::ColliderPacked>(a_slots, false, false), nullptr, "SmpPhysics::PoolColliders");
		colliders->CreateSRV(StructuredSrvDesc(a_slots));
		collidersSrv = colliders->srv;
		inputs = std::make_unique<Buffer>(StructuredBufferDesc<GpuRig::TreeInput>(a_slots, false, true), nullptr, "SmpPhysics::PoolInputs");
		inputs->CreateSRV(StructuredSrvDesc(a_slots));
		inputsSrv = inputs->srv;
		drivers = std::make_unique<Buffer>(StructuredBufferDesc<GpuRig::DriverWorld>(a_slots, false, true), nullptr, "SmpPhysics::PoolDrivers");
		drivers->CreateSRV(StructuredSrvDesc(a_slots));
		driversSrv = drivers->srv;
		driverDeltas = std::make_unique<Buffer>(StructuredBufferDesc<GpuRig::DriverDelta>(a_slots, false, true), nullptr, "SmpPhysics::PoolDriverDeltas");
		driverDeltas->CreateSRV(StructuredSrvDesc(a_slots));
		driverDeltasSrv = driverDeltas->srv;
		worlds = std::make_unique<Buffer>(StructuredBufferDesc<GpuRig::BoneWorld>(a_slots, true, false), nullptr, "SmpPhysics::PoolWorlds");
		worlds->CreateUAV(StructuredUavDesc(a_slots));
		worlds->CreateSRV(StructuredSrvDesc(a_slots));
		worldsUav = worlds->uav;
		worldsSrv = worlds->srv;
		outputs = std::make_unique<Buffer>(StructuredBufferDesc<GpuRig::BoneOutput>(a_slots, true, false), nullptr, "SmpPhysics::PoolOutputs");
		outputs->CreateUAV(StructuredUavDesc(a_slots));
		outputsUav = outputs->uav;
		boneTrees = std::make_unique<Buffer>(StructuredBufferDesc<std::uint32_t>(a_slots, false, false), nullptr, "SmpPhysics::PoolBoneTrees");
		boneTrees->CreateSRV(StructuredSrvDesc(a_slots));
		boneTreesSrv = boneTrees->srv;
		boneCloth = std::make_unique<Buffer>(StructuredBufferDesc<GpuRig::BoneCloth>(a_slots, false, false), nullptr, "SmpPhysics::PoolBoneCloth");
		boneCloth->CreateSRV(StructuredSrvDesc(a_slots));
		boneClothSrv = boneCloth->srv;
		// The contact pass writes this through the UAV and the rigid solver reads it through the SRV, never both at once.
		const std::vector<GpuRig::BoneContact> noContacts(a_slots * kContactLanes);
		D3D11_SUBRESOURCE_DATA noContactsData{ noContacts.data(), 0, 0 };
		contacts = std::make_unique<Buffer>(StructuredBufferDesc<GpuRig::BoneContact>(a_slots * kContactLanes, true, false), &noContactsData, "SmpPhysics::PoolContacts");
		contacts->CreateUAV(StructuredUavDesc(a_slots * kContactLanes));
		contacts->CreateSRV(StructuredSrvDesc(a_slots * kContactLanes));
		contactsUav = contacts->uav;
		contactsSrv = contacts->srv;
		boneCull = std::make_unique<Buffer>(StructuredBufferDesc<std::array<std::uint32_t, 4>>(a_slots, true, false), nullptr, "SmpPhysics::PoolBoneCull");
		boneCull->CreateUAV(StructuredUavDesc(a_slots));
		boneCullUav = boneCull->uav;

		const std::uint32_t outputBytes = a_slots * static_cast<std::uint32_t>(sizeof(GpuRig::BoneOutput));
		for (std::size_t index = 0; index < readbacks.size(); ++index) {
			readbacks[index] = {};
			const Buffer staging(StagingBufferDesc(outputBytes), nullptr, nullptr);
			readbacks[index].buffer = staging.resource;
			Util::SetResourceName(readbacks[index].buffer.get(), "SmpPhysics::PoolReadback%u", static_cast<unsigned>(index));
		}

		if (!constants)
			constants = std::make_unique<ConstantBuffer>(ConstantBufferDesc<GpuSolverConstants>(true), "SmpPhysics::PoolConstants");

		if (previousWorlds) {
			const D3D11_BOX worldBox = ByteRange(0u, a_previousSlots * static_cast<std::uint32_t>(sizeof(GpuRig::BoneWorld)));
			context->CopySubresourceRegion(worlds->resource.get(), 0, 0, 0, 0, previousWorlds.get(), 0, &worldBox);
			const D3D11_BOX outputBox = ByteRange(0u, a_previousSlots * static_cast<std::uint32_t>(sizeof(GpuRig::BoneOutput)));
			context->CopySubresourceRegion(outputs->resource.get(), 0, 0, 0, 0, previousOutputs.get(), 0, &outputBox);
		}
		return true;
	}

	void GpuSolver::PlanCapacity(std::uint32_t a_slots)
	{
		const std::uint32_t blocks = (a_slots + kBlockSlots - 1u) / kBlockSlots;
		if (blocks > freeBlocks.size())
			freeBlocks.resize(blocks, true);
	}

	std::optional<std::uint32_t> GpuSolver::AllocateSlots(std::uint32_t a_needed)
	{
		const std::uint32_t neededBlocks = (a_needed + kBlockSlots - 1u) / kBlockSlots;
		for (int attempt = 0; attempt < kAllocationPasses; ++attempt) {
			std::uint32_t run = 0;
			for (std::uint32_t block = 0; block < freeBlocks.size(); ++block) {
				run = freeBlocks[block] ? run + 1u : 0u;
				if (run == neededBlocks) {
					const std::uint32_t first = block + 1u - neededBlocks;
					for (std::uint32_t index = first; index <= block; ++index)
						freeBlocks[index] = false;
					return first * kBlockSlots;
				}
			}
			if (attempt + 1 == kAllocationPasses)
				break;
			const std::uint32_t grown = std::max({ static_cast<std::uint32_t>(freeBlocks.size()) * 2u,
				static_cast<std::uint32_t>(freeBlocks.size()) + neededBlocks, kInitialBlocks });
			if (!CreateBuffers(grown * kBlockSlots, slotCapacity)) {
				Fail("the GPU solver buffers could not be created; claimed hair stays at the engine's pose");
				return std::nullopt;
			}
			slotCapacity = grown * kBlockSlots;
			PlanCapacity(slotCapacity);
			staticsDirty = true;
		}
		return std::nullopt;
	}

	void GpuSolver::ClearContacts(std::uint32_t a_offset, std::uint32_t a_count)
	{
		auto* context = globals::d3d::context;
		if (!contacts || !context || a_count == 0)
			return;
		constexpr UINT recordSize = static_cast<UINT>(sizeof(GpuRig::BoneContact));
		const std::vector<GpuRig::BoneContact> noContacts(a_count * kContactLanes);
		const D3D11_BOX range{ a_offset * kContactLanes * recordSize, 0, 0, (a_offset + a_count) * kContactLanes * recordSize, 1, 1 };
		context->UpdateSubresource(contacts->resource.get(), 0, &range, noContacts.data(), 0, 0);
	}

	void GpuSolver::ReleaseSlots(std::uint32_t a_offset, std::uint32_t a_count)
	{
		const std::uint32_t first = a_offset / kBlockSlots;
		const std::uint32_t count = (a_count + kBlockSlots - 1u) / kBlockSlots;
		for (std::uint32_t index = first; index < first + count && index < freeBlocks.size(); ++index)
			freeBlocks[index] = true;
	}

	bool GpuSolver::AddClaim(std::uint64_t a_token, const SmpRig& a_rig, const std::vector<Transform>& a_restWorld,
		const SolverParams& a_params, const GpuRig::CollisionData& a_collision, const std::vector<SkinnedSurface>& a_surfaces,
		const std::vector<float>& a_windAreas, std::string& a_reason, bool& a_retryable)
	{
		ZoneScopedN("SmpPhysics::GpuAddClaim");
		a_retryable = false;
		if (!available) {
			a_reason = unavailableReason;
			return false;
		}
		if (claimIndex.contains(a_token))
			return true;
		// Writes the contact and surface-prep buffers on its own, outside the submit path's guard.
		const ContextLock::Guard guard;
		if (!guard.Admitted()) {
			a_reason = "another mod is submitting on the renderer's context";
			a_retryable = true;
			return false;
		}
		if (!Util::GetShaderPrewarmStatus().running && !EnsureShaders()) {
			a_reason = unavailableReason;
			return false;
		}

		SmpRig chainRig = a_rig;
		ApplySpringLimits(chainRig, kSmpPhysicsTick, kMinimumSpringDampingRatio);
		GpuRig::RigData rigData;
		{
			ZoneScopedN("SmpPhysics::BuildRigData");
			rigData = GpuRig::BuildRigData(chainRig, a_restWorld, a_windAreas);
		}
		const std::uint32_t boneCount = static_cast<std::uint32_t>(rigData.bones.size());
		if (boneCount == 0u || boneCount != a_rig.bones.size()) {
			a_reason = "the rig could not be packed for the GPU backend";
			return false;
		}
		GpuRig::SetCollision(rigData, a_collision);
		if (rigData.collision.spheres.size() > boneCount) {
			a_reason = "the rig has more collision sphere lists than bones";
			return false;
		}

		const std::uint32_t needed = GpuRig::SlotSpan(rigData);
		for (const GpuRig::TreeStatic& tree : rigData.trees) {
			if (tree.range.y > GpuRig::kMaxTreeBones) {
				a_reason = "a chain has more bones than the compute solver serves";
				return false;
			}
		}
		if (needed > kMaximumClaimSlots) {
			a_reason = "the rig needs " + std::to_string(needed) + " solver slots, past the " +
			           std::to_string(kMaximumClaimSlots) + " this backend serves";
			return false;
		}

		if (freeBlocks.empty()) {
			if (!CreateBuffers(kInitialBlocks * kBlockSlots, 0u)) {
				Fail("the GPU solver buffers could not be created; claimed hair stays at the engine's pose");
				a_reason = unavailableReason;
				return false;
			}
			slotCapacity = kInitialBlocks * kBlockSlots;
			PlanCapacity(slotCapacity);
			staticsDirty = true;
		}

		const std::optional<std::uint32_t> offset = AllocateSlots(needed);
		if (!offset) {
			a_reason = available ? "the GPU solver has no free slot range for this rig" : unavailableReason;
			return false;
		}

		GpuRig::ShiftToSlotBase(rigData, *offset);

		Claim claim;
		claim.token = a_token;
		claim.boneOffset = *offset;
		claim.boneCount = boneCount;
		claim.slotSpan = needed;
		claim.colliderOffset = *offset + boneCount;
		claim.driverOffset = claim.colliderOffset + static_cast<std::uint32_t>(rigData.collision.colliders.size());
		claim.driverCount = rigData.collision.driverCount;
		claim.rig = std::move(rigData);
		claim.surfaces = a_surfaces;
		for (const SkinnedSurface& surface : claim.surfaces) {
			for (const int driver : surface.boneDriver) {
				if (driver >= 0 && static_cast<std::uint32_t>(driver) < claim.driverCount &&
					std::find(claim.surfaceDrivers.begin(), claim.surfaceDrivers.end(), driver) == claim.surfaceDrivers.end())
					claim.surfaceDrivers.push_back(driver);
			}
		}
		claim.surfaceCache.resize(claim.surfaces.size());
		claim.surfaceBvhs.resize(claim.surfaces.size());
		claim.inputs.assign(claim.rig.trees.size(), GpuRig::TreeInput{});

		claimIndex.emplace(a_token, claims.size());
		claims.push_back(std::move(claim));
		treeHighWater = std::max(treeHighWater, *offset + static_cast<std::uint32_t>(claims.back().rig.trees.size()));
		boneHighWater = std::max(boneHighWater, *offset + boneCount);
		driverHighWater = std::max(driverHighWater, claims.back().driverOffset + claims.back().driverCount);
		if (!staticsDirty)
			pendingStaticClaims.push_back(claims.size() - 1u);
		surfacePrepDirty = true;

		ClearContacts(*offset, boneCount);

		RigidGpuSolver::ClaimSetup rigidSetup = BuildRigidSetup(a_token, *offset, a_rig, a_restWorld, a_params);
		rigidSetup.wind.reserve(claims.back().rig.bones.size());
		for (const GpuRig::BoneStatic& bone : claims.back().rig.bones) {
			Vec3 axis{ bone.wind.x, bone.wind.y, bone.wind.z };
			if (rigidSetup.wind.size() < rigidSetup.nodeFromBody.size())
				axis = rigidSetup.nodeFromBody[rigidSetup.wind.size()].rotation.Rotate(axis);
			rigidSetup.wind.push_back({ axis, bone.wind.w, std::bit_cast<float>(bone.topology.z) });
		}
		if (!rigidSolver.AddClaim(std::move(rigidSetup), a_reason)) {
			RemoveClaim(a_token);
			return false;
		}

		UploadStatics();
		return true;
	}

	std::optional<std::uint32_t> GpuSolver::BoneOffset(std::uint64_t a_token) const
	{
		const auto found = claimIndex.find(a_token);
		if (found == claimIndex.end())
			return std::nullopt;
		return claims[found->second].boneOffset;
	}

	bool GpuSolver::PoseReady(std::uint64_t a_token) const
	{
		const auto found = claimIndex.find(a_token);
		return found != claimIndex.end() && claims[found->second].firstFrame != 0u;
	}

	bool GpuSolver::SubmittedThisFrame(std::uint64_t a_token) const
	{
		const auto found = claimIndex.find(a_token);
		return found != claimIndex.end() && claims[found->second].lastSubmittedFrame != 0u && claims[found->second].lastSubmittedFrame == frameCounter;
	}

	ContactViews GpuSolver::ClothContactViews() const
	{
		return { treesSrv.get(), inputsSrv.get(), collidersSrv.get(), driversSrv.get(),
			surfacePrepActive ? surfacePrepMetasSrv.get() : surfaceMetasSrv.get(),
			surfacePrepActive ? gpuSurfaceTrianglesSrv.get() : surfaceTrianglesSrv.get(),
			surfacePrepActive ? gpuSurfaceNodesSrv.get() : surfaceNodesSrv.get(),
			worldTrianglesSrv.get(), worldNodesSrv.get(), worldNodeCount, kWorldPenetration, groundSrv.get() };
	}

	std::uint32_t GpuSolver::ClothTreeSlot(std::uint64_t a_token) const
	{
		const auto found = claimIndex.find(a_token);
		if (found == claimIndex.end())
			return kNoTree;
		const Claim& claim = claims[found->second];
		return claim.rig.trees.empty() ? kNoTree : claim.boneOffset;
	}

	std::vector<std::uint32_t> GpuSolver::BoneTreeSlots(std::uint64_t a_token) const
	{
		const auto found = claimIndex.find(a_token);
		if (found == claimIndex.end())
			return {};
		const Claim& claim = claims[found->second];
		return GpuRig::BoneTreeSlots(claim.rig, claim.boneOffset, claim.boneCount);
	}

	void GpuSolver::SetWorldPool(std::shared_ptr<const WorldPool> a_pool)
	{
		if (a_pool == worldPool)
			return;
		worldPool = std::move(a_pool);
		worldPoolDirty = true;
	}

	void GpuSolver::RemoveClaim(std::uint64_t a_token)
	{
		const auto found = claimIndex.find(a_token);
		if (found == claimIndex.end())
			return;

		rigidSolver.RemoveClaim(a_token);
		ReleaseSlots(claims[found->second].boneOffset, claims[found->second].slotSpan);
		claims.erase(claims.begin() + static_cast<std::ptrdiff_t>(found->second));

		claimIndex.clear();
		for (std::size_t index = 0; index < claims.size(); ++index)
			claimIndex.emplace(claims[index].token, index);

		treeHighWater = 0u;
		boneHighWater = 0u;
		driverHighWater = 0u;
		for (const Claim& claim : claims) {
			treeHighWater = std::max(treeHighWater, claim.boneOffset + static_cast<std::uint32_t>(claim.rig.trees.size()));
			boneHighWater = std::max(boneHighWater, claim.boneOffset + claim.boneCount);
			driverHighWater = std::max(driverHighWater, claim.driverOffset + claim.driverCount);
		}
		staticsDirty = true;
		pendingStaticClaims.clear();
		surfacePrepDirty = true;
		surfacePrepPackedClaims = 0u;
		surfacePrepUploaded = {};
	}

	void GpuSolver::UploadStatics()
	{
		if (!trees)
			return;
		auto* context = globals::d3d::context;
		const auto clothBase = [this] {
			return GpuRig::ClothBase{ static_cast<std::uint32_t>(clothVertexShadow.size()), static_cast<std::uint32_t>(clothTriangleShadow.size()),
				static_cast<std::uint32_t>(clothBoneListShadow.size()) };
		};
		const auto appendCloth = [this](const GpuRig::ClaimStatics& a_packed) {
			clothVertexShadow.insert(clothVertexShadow.end(), a_packed.clothVertices.begin(), a_packed.clothVertices.end());
			clothTriangleShadow.insert(clothTriangleShadow.end(), a_packed.clothTriangles.begin(), a_packed.clothTriangles.end());
			clothBoneListShadow.insert(clothBoneListShadow.end(), a_packed.clothBoneList.begin(), a_packed.clothBoneList.end());
		};
		std::uint32_t sphereFirst = 0u;
		GpuRig::ClothBase clothFirst{};
		if (staticsDirty) {
			ZoneScopedN("SmpPhysics::UploadStatics");
			std::vector<GpuRig::TreeStatic> treeData(slotCapacity);
			std::vector<GpuRig::BoneSpheres> sphereData(slotCapacity);
			std::vector<GpuRig::ColliderPacked> colliderData(slotCapacity);
			std::vector<std::uint32_t> boneTreeData(slotCapacity, kNoTree);
			std::vector<GpuRig::BoneCloth> boneClothData(slotCapacity);
			sphereListShadow.clear();
			clothVertexShadow.clear();
			clothTriangleShadow.clear();
			clothBoneListShadow.clear();
			for (Claim& claim : claims) {
				claim.sphereBase = static_cast<std::uint32_t>(sphereListShadow.size());
				const GpuRig::ClaimStatics packed = GpuRig::PackClaimStatics(claim.rig, claim.boneOffset, claim.boneCount, claim.sphereBase, clothBase());
				std::ranges::copy(packed.trees, treeData.begin() + claim.boneOffset);
				std::ranges::copy(packed.spheres, sphereData.begin() + claim.boneOffset);
				std::ranges::copy(packed.boneTrees, boneTreeData.begin() + claim.boneOffset);
				std::ranges::copy(packed.boneCloth, boneClothData.begin() + claim.boneOffset);
				std::ranges::copy(packed.colliders, colliderData.begin() + claim.colliderOffset);
				claim.uploadedExternals.clear();
				sphereListShadow.insert(sphereListShadow.end(), packed.sphereList.begin(), packed.sphereList.end());
				appendCloth(packed);
			}
			context->UpdateSubresource(boneCloth->resource.get(), 0, nullptr, boneClothData.data(), 0, 0);
			context->UpdateSubresource(trees->resource.get(), 0, nullptr, treeData.data(), 0, 0);
			context->UpdateSubresource(spheres->resource.get(), 0, nullptr, sphereData.data(), 0, 0);
			context->UpdateSubresource(colliders->resource.get(), 0, nullptr, colliderData.data(), 0, 0);
			context->UpdateSubresource(boneTrees->resource.get(), 0, nullptr, boneTreeData.data(), 0, 0);
			pendingStaticClaims.clear();
			staticsDirty = false;
		} else if (!pendingStaticClaims.empty()) {
			ZoneScopedN("SmpPhysics::AppendStatics");
			sphereFirst = static_cast<std::uint32_t>(sphereListShadow.size());
			clothFirst = clothBase();
			for (const std::size_t index : pendingStaticClaims) {
				Claim& claim = claims[index];
				claim.sphereBase = static_cast<std::uint32_t>(sphereListShadow.size());
				const GpuRig::ClaimStatics packed = GpuRig::PackClaimStatics(claim.rig, claim.boneOffset, claim.boneCount, claim.sphereBase, clothBase());
				Util::UpdateBufferSlots(trees->resource.get(), claim.boneOffset, packed.trees);
				Util::UpdateBufferSlots(spheres->resource.get(), claim.boneOffset, packed.spheres);
				Util::UpdateBufferSlots(boneTrees->resource.get(), claim.boneOffset, packed.boneTrees);
				Util::UpdateBufferSlots(boneCloth->resource.get(), claim.boneOffset, packed.boneCloth);
				Util::UpdateBufferSlots(colliders->resource.get(), claim.colliderOffset, packed.colliders);
				claim.uploadedExternals.clear();
				sphereListShadow.insert(sphereListShadow.end(), packed.sphereList.begin(), packed.sphereList.end());
				appendCloth(packed);
			}
			pendingStaticClaims.clear();
		} else {
			return;
		}
		if (!UploadDynamic(sphereList, sphereListSrv, sphereListCapacity, sphereListShadow, "SmpPhysics::PoolSphereList", true, sphereFirst)) {
			Fail("the GPU solver sphere list could not be uploaded; claimed hair stays at the engine's pose");
			return;
		}
		sphereCount = static_cast<std::uint32_t>(sphereListShadow.size());
		if (!sphereHits || sphereHitCapacity < sphereListCapacity) {
			try {
				auto hits = std::make_unique<Buffer>(StructuredBufferDesc<GpuRig::SphereHit>(sphereListCapacity, true, false), nullptr, "SmpPhysics::PoolSphereHits");
				hits->CreateUAV(StructuredUavDesc(sphereListCapacity));
				sphereHits = std::move(hits);
				sphereHitsUav = sphereHits->uav;
				sphereHitCapacity = sphereListCapacity;
			} catch (const std::exception&) {
				Fail("the GPU solver sphere hit buffer could not be created; claimed hair stays at the engine's pose");
			}
		}
		UploadClothStatics(clothFirst);
	}

	void GpuSolver::UploadWorldPool()
	{
		if (!worldPoolDirty)
			return;
		if (!worldPool) {
			worldTriangleCount = 0u;
			worldNodeCount = 0u;
			worldPoolDirty = false;
			return;
		}
		if (!UploadDynamic(worldTriangles, worldTrianglesSrv, worldTriangleCapacity, worldPool->triangles, "SmpPhysics::WorldTriangles", true) ||
			!UploadDynamic(worldNodes, worldNodesSrv, worldNodeCapacity, worldPool->nodes, "SmpPhysics::WorldNodes", true)) {
			worldTriangleCount = 0u;
			worldNodeCount = 0u;
			worldPoolDirty = false;
			if (!worldPoolWarned) {
				worldPoolWarned = true;
				logger::warn("{} the world triangle pool could not be uploaded; world contact stays off", kLogPrefix);
			}
			return;
		}
		worldTriangleCount = static_cast<std::uint32_t>(worldPool->triangles.size());
		worldNodeCount = static_cast<std::uint32_t>(worldPool->nodes.size());
		worldPoolDirty = false;
		worldPoolWarned = false;
	}

	void GpuSolver::UploadClothStatics(const GpuRig::ClothBase& a_firstChanged)
	{
		clothVertexCount = 0u;
		clothTriangleCount = 0u;
		if (clothTriangleShadow.empty())
			return;
		if (!UploadDynamic(clothVertexList, clothVertexListSrv, clothVertexCapacity, clothVertexShadow, "SmpPhysics::PoolClothVertices", true, a_firstChanged.vertex) ||
			!UploadDynamic(clothTriangleList, clothTriangleListSrv, clothTriangleCapacity, clothTriangleShadow, "SmpPhysics::PoolClothTriangles", true, a_firstChanged.triangle) ||
			!UploadDynamic(clothBoneList, clothBoneListSrv, clothBoneListCapacity, clothBoneListShadow, "SmpPhysics::PoolClothBoneList", true, a_firstChanged.boneList)) {
			Fail("the GPU solver cloth triangle lists could not be uploaded; claimed hair stays at the engine's pose");
			return;
		}
		try {
			if (!clothPosed || clothPosedCapacity < clothVertexCapacity) {
				auto posed = std::make_unique<Buffer>(StructuredBufferDesc<GpuRig::Float4>(clothVertexCapacity, true, false), nullptr, "SmpPhysics::PoolClothPosed");
				posed->CreateUAV(StructuredUavDesc(clothVertexCapacity));
				clothPosed = std::move(posed);
				clothPosedUav = clothPosed->uav;
				clothPosedCapacity = clothVertexCapacity;
			}
			if (!clothHits || clothHitCapacity < clothTriangleCapacity) {
				auto hits = std::make_unique<Buffer>(StructuredBufferDesc<GpuRig::SphereHit>(clothTriangleCapacity * kClothTriangleHits, true, false), nullptr, "SmpPhysics::PoolClothHits");
				hits->CreateUAV(StructuredUavDesc(clothTriangleCapacity * kClothTriangleHits));
				auto counts = std::make_unique<Buffer>(StructuredBufferDesc<std::uint32_t>(clothTriangleCapacity, true, false), nullptr, "SmpPhysics::PoolClothHitCounts");
				counts->CreateUAV(StructuredUavDesc(clothTriangleCapacity));
				clothHits = std::move(hits);
				clothHitCounts = std::move(counts);
				clothHitsUav = clothHits->uav;
				clothHitCountsUav = clothHitCounts->uav;
				clothHitCapacity = clothTriangleCapacity;
			}
			const std::uint32_t foldSlots = (clothBoneListCapacity / GpuRig::kClothFoldChunk + 1u) * kContactLanes;
			if (!clothFolds || clothFoldCapacity < foldSlots) {
				auto folds = std::make_unique<Buffer>(StructuredBufferDesc<GpuRig::ClothFold>(foldSlots, true, false), nullptr, "SmpPhysics::PoolClothFolds");
				folds->CreateUAV(StructuredUavDesc(foldSlots));
				clothFolds = std::move(folds);
				clothFoldsUav = clothFolds->uav;
				clothFoldCapacity = foldSlots;
			}
		} catch (const std::exception&) {
			Fail("the GPU solver cloth contact buffers could not be created; claimed hair stays at the engine's pose");
			return;
		}
		clothVertexCount = static_cast<std::uint32_t>(clothVertexShadow.size());
		clothTriangleCount = static_cast<std::uint32_t>(clothTriangleShadow.size());
	}

	GpuSolver::SurfacePrepInfo GpuSolver::SurfacePrep() const noexcept
	{
		return { surfacePrepActive,
			static_cast<std::uint32_t>(surfacePrep.metas.size()),
			static_cast<std::uint32_t>(surfacePrep.vertices.size()),
			static_cast<std::uint32_t>(surfacePrep.triangles.size()),
			static_cast<std::uint32_t>(surfacePrep.nodes.size()),
			surfacePrep.refitLevels };
	}

	GpuSolver::SurfacePrepCheckResult GpuSolver::LastSurfacePrepCheck() const
	{
		const std::lock_guard lock(surfacePrepCheckMutex);
		return surfacePrepCheckResult;
	}

	void GpuSolver::RunSurfacePrepCheck()
	{
		SurfacePrepCheckResult result;
		const auto store = [this](SurfacePrepCheckResult a_result) {
			const std::lock_guard lock(surfacePrepCheckMutex);
			surfacePrepCheckResult = std::move(a_result);
		};
		if (!surfacePrepActive || !drivers || !gpuSurfaceTriangles || !gpuSurfaceNodes) {
			result.reason = "the GPU collision-surface path is not active; collision surfaces are produced on the CPU";
			store(std::move(result));
			return;
		}
		if (frameCounter == 0u) {
			result.reason = "no frame has been submitted yet; submit one with the GPU backend active";
			store(std::move(result));
			return;
		}
		auto* device = globals::d3d::device;
		auto* context = globals::d3d::context;
		if (!device || !context) {
			result.reason = "the D3D11 device or context is unavailable";
			store(std::move(result));
			return;
		}
		// This copies and maps on the immediate context, so it may run only on the thread that holds the renderer lock.
		if (!ContextLock::HeldByCurrentThread()) {
			result.reason = "the surface check needs the renderer lock, so it runs on the thread that submits the frame";
			store(std::move(result));
			return;
		}

		const auto read = [device, context](ID3D11Buffer* a_source, std::uint32_t a_bytes, const char* a_name, void* a_destination) {
			if (a_bytes == 0u)
				return true;
			winrt::com_ptr<ID3D11Buffer> staging;
			const D3D11_BUFFER_DESC stagingDesc = StagingBufferDesc(a_bytes);
			if (FAILED(device->CreateBuffer(&stagingDesc, nullptr, staging.put())))
				return false;
			Util::SetResourceName(staging.get(), "%s", a_name);
			const D3D11_BOX box = ByteRange(0u, a_bytes);
			context->CopySubresourceRegion(staging.get(), 0, 0, 0, 0, a_source, 0, &box);
			D3D11_MAPPED_SUBRESOURCE mapped{};
			if (FAILED(context->Map(staging.get(), 0, D3D11_MAP_READ, 0, &mapped)))
				return false;
			std::memcpy(a_destination, mapped.pData, a_bytes);
			context->Unmap(staging.get(), 0);
			return true;
		};

		// The staging copy must see every dispatch of the frame it compares.
		context->Flush();

		const std::uint32_t triangleCount = static_cast<std::uint32_t>(surfacePrep.triangles.size());
		const std::uint32_t nodeCount = static_cast<std::uint32_t>(surfacePrep.nodes.size());
		std::vector<GpuRig::DriverWorld> driverRecords(driverHighWater);
		std::vector<GpuRig::SurfaceTriangle> actualTriangles(triangleCount);
		std::vector<BvhNode> actualNodes(nodeCount);
		if (!read(drivers->resource.get(), driverHighWater * static_cast<std::uint32_t>(sizeof(GpuRig::DriverWorld)),
				"SmpPhysics::SurfacePrepCheckStagingDrivers", driverRecords.data()) ||
			!read(gpuSurfaceTriangles->resource.get(), triangleCount * static_cast<std::uint32_t>(sizeof(GpuRig::SurfaceTriangle)),
				"SmpPhysics::SurfacePrepCheckStagingTriangles", actualTriangles.data()) ||
			!read(gpuSurfaceNodes->resource.get(), nodeCount * static_cast<std::uint32_t>(sizeof(BvhNode)),
				"SmpPhysics::SurfacePrepCheckStagingNodes", actualNodes.data())) {
			result.reason = "a surface prep buffer could not be copied back for reading";
			store(std::move(result));
			return;
		}

		std::vector<Transform> driverWorlds(driverHighWater);
		for (std::uint32_t slot = 0; slot < driverHighWater; ++slot) {
			const GpuRig::DriverWorld& packed = driverRecords[slot];
			driverWorlds[slot] = { Quat{ packed.rotation.x, packed.rotation.y, packed.rotation.z, packed.rotation.w },
				Vec3{ packed.translation.x, packed.translation.y, packed.translation.z } };
		}

		std::vector<GpuRig::SurfaceTriangle> expectedTriangles;
		std::vector<BvhNode> expectedNodes;
		GpuRig::ReferenceSurfacePrep(surfacePrep, driverWorlds, expectedTriangles, expectedNodes);
		const GpuRig::SurfacePrepComparison comparison = GpuRig::CompareSurfacePrep(expectedTriangles, expectedNodes,
			actualTriangles.data(), actualNodes.data(), triangleCount, nodeCount);

		result.ran = true;
		result.triangles = comparison.triangles;
		result.nodes = comparison.nodes;
		result.maxTriangleError = comparison.maxTriangleError;
		result.maxNormalError = comparison.maxNormalError;
		result.triangleMismatches = comparison.triangleMismatches;
		result.maxNodeError = comparison.maxNodeError;
		result.nodeMismatches = comparison.nodeMismatches;
		result.topologyMismatches = comparison.topologyMismatches;
		store(std::move(result));
	}

	void GpuSolver::DisableSurfacePrep(const char* a_reason)
	{
		surfacePrepActive = false;
		if (surfacePrepWarned)
			return;
		surfacePrepWarned = true;
		logger::warn("{} {}", kLogPrefix, a_reason);
	}

	void GpuSolver::RebuildSurfacePrep()
	{
		surfacePrepDirty = false;
		surfacePrepActive = false;
		const auto discard = [this] {
			surfacePrep.Clear();
			surfacePrepPackedClaims = 0u;
			surfacePrepUploaded = {};
		};
		if (surfacePrepPackedClaims > claims.size())
			discard();
		if (surfacePrepPackedClaims == 0u)
			discard();
		if (!EnsureSurfacePrepShaders()) {
			discard();
			DisableSurfacePrep("the surface prep compute shader did not compile; collision surfaces stay on the CPU path");
			return;
		}
		bool skipped = false;
		for (std::size_t index = surfacePrepPackedClaims; index < claims.size(); ++index) {
			Claim& claim = claims[index];
			claim.surfaceFirst = static_cast<std::uint32_t>(surfacePrep.metas.size());
			claim.surfaceCount = 0u;
			if (!claim.surfaceTopologyReady) {
				skipped = true;
				continue;
			}
			for (std::size_t surface = 0; surface < claim.surfaces.size(); ++surface) {
				TriangleBvh& bvh = claim.surfaceBvhs[surface];
				if (!bvh.Ready())
					continue;
				if (!GpuRig::AppendSurfacePrep(surfacePrep, claim.surfaces[surface], bvh, claim.driverOffset, claim.driverCount, claim.boneOffset)) {
					discard();
					DisableSurfacePrep("a collision surface hierarchy could not be packed for the GPU; collision surfaces stay on the CPU path");
					return;
				}
			}
			claim.surfaceCount = static_cast<std::uint32_t>(surfacePrep.metas.size()) - claim.surfaceFirst;
			surfacePrepPackedClaims = index + 1u;
		}
		GpuRig::FinalizeSurfacePrep(surfacePrep);
		if (!CreateSurfacePrepBuffers()) {
			discard();
			DisableSurfacePrep("the surface prep buffers could not be created; collision surfaces stay on the CPU path");
			return;
		}
		if (skipped)
			surfacePrepPackedClaims = 0u;
		surfacePrepActive = true;
		surfacePrepWarned = false;
	}

	bool GpuSolver::CreateSurfacePrepBuffers()
	{
		ZoneScopedN("SmpPhysics::SurfacePrepBuffers");
		auto* context = globals::d3d::context;
		if (!globals::d3d::device || !context)
			return false;

		// A structured buffer needs at least one element; a count of zero is still a valid, never-read resource.
		const auto count = [](const auto& a_data) noexcept {
			return std::max<std::uint32_t>(1u, static_cast<std::uint32_t>(a_data.size()));
		};
		const SurfacePrepSizes needed{ count(surfacePrep.vertices), count(surfacePrep.bones), count(surfacePrep.triangles),
			count(surfacePrep.nodes), count(surfacePrep.leaves), count(surfacePrep.refit), count(surfacePrep.metas) };
		const bool grow = !surfacePrepVertices || needed.vertices > surfacePrepCapacity.vertices || needed.bones > surfacePrepCapacity.bones ||
		                  needed.triangles > surfacePrepCapacity.triangles || needed.nodes > surfacePrepCapacity.nodes ||
		                  needed.leaves > surfacePrepCapacity.leaves || needed.refit > surfacePrepCapacity.refit ||
		                  needed.metas > surfacePrepCapacity.metas;
		if (grow) {
			surfacePrepCapacity = { GrownCapacity(needed.vertices, surfacePrepCapacity.vertices), GrownCapacity(needed.bones, surfacePrepCapacity.bones),
				GrownCapacity(needed.triangles, surfacePrepCapacity.triangles), GrownCapacity(needed.nodes, surfacePrepCapacity.nodes),
				GrownCapacity(needed.leaves, surfacePrepCapacity.leaves), GrownCapacity(needed.refit, surfacePrepCapacity.refit),
				GrownCapacity(needed.metas, surfacePrepCapacity.metas) };
			surfacePrepUploaded = {};
		}
		const std::uint32_t vertexCount = surfacePrepCapacity.vertices;
		const std::uint32_t boneCount = surfacePrepCapacity.bones;
		const std::uint32_t triangleCount = surfacePrepCapacity.triangles;
		const std::uint32_t nodeCount = surfacePrepCapacity.nodes;
		const std::uint32_t leafCount = surfacePrepCapacity.leaves;
		const std::uint32_t refitCount = surfacePrepCapacity.refit;
		const std::uint32_t metaCount = surfacePrepCapacity.metas;
		if (grow)
			try {
				surfacePrepVertices = std::make_unique<Buffer>(StructuredBufferDesc<GpuRig::SurfacePrepVertex>(vertexCount, false, false), nullptr, "SmpPhysics::SurfacePrepVertices");
				surfacePrepVertices->CreateSRV(StructuredSrvDesc(vertexCount));
				surfacePrepVerticesSrv = surfacePrepVertices->srv;
				surfacePrepBones = std::make_unique<Buffer>(StructuredBufferDesc<GpuRig::SurfacePrepBone>(boneCount, false, false), nullptr, "SmpPhysics::SurfacePrepBones");
				surfacePrepBones->CreateSRV(StructuredSrvDesc(boneCount));
				surfacePrepBonesSrv = surfacePrepBones->srv;
				surfacePrepTriangles = std::make_unique<Buffer>(StructuredBufferDesc<GpuRig::SurfacePrepTriangle>(triangleCount, false, false), nullptr, "SmpPhysics::SurfacePrepTriangles");
				surfacePrepTriangles->CreateSRV(StructuredSrvDesc(triangleCount));
				surfacePrepTrianglesSrv = surfacePrepTriangles->srv;
				surfacePrepCredits = std::make_unique<Buffer>(StructuredBufferDesc<GpuRig::SurfaceFaceCredit>(triangleCount, false, false), nullptr, "SmpPhysics::SurfacePrepCredits");
				surfacePrepCredits->CreateSRV(StructuredSrvDesc(triangleCount));
				surfacePrepCreditsSrv = surfacePrepCredits->srv;
				surfacePrepNodes = std::make_unique<Buffer>(StructuredBufferDesc<GpuRig::SurfacePrepNode>(nodeCount, false, false), nullptr, "SmpPhysics::SurfacePrepNodes");
				surfacePrepNodes->CreateSRV(StructuredSrvDesc(nodeCount));
				surfacePrepNodesSrv = surfacePrepNodes->srv;
				surfacePrepLeaves = std::make_unique<Buffer>(StructuredBufferDesc<GpuRig::SurfacePrepLeaf>(leafCount, false, false), nullptr, "SmpPhysics::SurfacePrepLeaves");
				surfacePrepLeaves->CreateSRV(StructuredSrvDesc(leafCount));
				surfacePrepLeavesSrv = surfacePrepLeaves->srv;
				surfacePrepRefit = std::make_unique<Buffer>(StructuredBufferDesc<GpuRig::SurfacePrepRefit>(refitCount, false, false), nullptr, "SmpPhysics::SurfacePrepRefit");
				surfacePrepRefit->CreateSRV(StructuredSrvDesc(refitCount));
				surfacePrepRefitSrv = surfacePrepRefit->srv;
				surfacePrepMetas = std::make_unique<Buffer>(StructuredBufferDesc<GpuRig::SurfaceMeta>(metaCount, false, false), nullptr, "SmpPhysics::SurfacePrepMetas");
				surfacePrepMetas->CreateSRV(StructuredSrvDesc(metaCount));
				surfacePrepMetasSrv = surfacePrepMetas->srv;
				posedVertices = std::make_unique<Buffer>(StructuredBufferDesc<GpuRig::Float4>(vertexCount, true, false), nullptr, "SmpPhysics::SurfacePrepPosedVertices");
				posedVertices->CreateUAV(StructuredUavDesc(vertexCount));
				posedVerticesUav = posedVertices->uav;
				skinTranslations = std::make_unique<Buffer>(StructuredBufferDesc<GpuRig::Float4>(boneCount, true, false), nullptr, "SmpPhysics::SurfacePrepSkinTranslations");
				skinTranslations->CreateUAV(StructuredUavDesc(boneCount));
				skinTranslationsUav = skinTranslations->uav;
				skinRotations = std::make_unique<Buffer>(StructuredBufferDesc<GpuRig::Float4>(boneCount, true, false), nullptr, "SmpPhysics::SurfacePrepSkinRotations");
				skinRotations->CreateUAV(StructuredUavDesc(boneCount));
				skinRotationsUav = skinRotations->uav;
				gpuSurfaceTriangles = std::make_unique<Buffer>(StructuredBufferDesc<GpuRig::SurfaceTriangle>(triangleCount, true, false), nullptr, "SmpPhysics::GpuSurfaceTriangles");
				gpuSurfaceTriangles->CreateUAV(StructuredUavDesc(triangleCount));
				gpuSurfaceTriangles->CreateSRV(StructuredSrvDesc(triangleCount));
				gpuSurfaceTrianglesUav = gpuSurfaceTriangles->uav;
				gpuSurfaceTrianglesSrv = gpuSurfaceTriangles->srv;
				gpuSurfaceNodes = std::make_unique<Buffer>(StructuredBufferDesc<BvhNode>(nodeCount, true, false), nullptr, "SmpPhysics::GpuSurfaceNodes");
				gpuSurfaceNodes->CreateUAV(StructuredUavDesc(nodeCount));
				gpuSurfaceNodes->CreateSRV(StructuredSrvDesc(nodeCount));
				gpuSurfaceNodesUav = gpuSurfaceNodes->uav;
				gpuSurfaceNodesSrv = gpuSurfaceNodes->srv;
				if (!surfacePrepConstants)
					surfacePrepConstants = std::make_unique<ConstantBuffer>(ConstantBufferDesc<GpuSurfacePrepConstants>(true), "SmpPhysics::SurfacePrepConstants");
			} catch (const std::exception&) {
				surfacePrepVertices.reset();
				surfacePrepCapacity = {};
				surfacePrepUploaded = {};
				return false;
			}

		const auto upload = [](const Buffer& a_buffer, const auto& a_data, std::uint32_t a_first) {
			if (a_first == 0u) {
				Util::UpdateBufferSlots(a_buffer.resource.get(), 0u, a_data);
			} else if (a_first < a_data.size()) {
				const std::remove_cvref_t<decltype(a_data)> tail(a_data.begin() + a_first, a_data.end());
				Util::UpdateBufferSlots(a_buffer.resource.get(), a_first, tail);
			}
		};
		upload(*surfacePrepVertices, surfacePrep.vertices, surfacePrepUploaded.vertices);
		upload(*surfacePrepBones, surfacePrep.bones, surfacePrepUploaded.bones);
		upload(*surfacePrepTriangles, surfacePrep.triangles, surfacePrepUploaded.triangles);
		upload(*surfacePrepCredits, surfacePrep.credits, surfacePrepUploaded.triangles);
		upload(*surfacePrepNodes, surfacePrep.nodes, surfacePrepUploaded.nodes);
		upload(*surfacePrepLeaves, surfacePrep.leaves, surfacePrepUploaded.leaves);
		upload(*surfacePrepRefit, surfacePrep.refit, 0u);
		upload(*surfacePrepMetas, surfacePrep.metas, surfacePrepUploaded.metas);
		surfacePrepUploaded = { static_cast<std::uint32_t>(surfacePrep.vertices.size()), static_cast<std::uint32_t>(surfacePrep.bones.size()),
			static_cast<std::uint32_t>(surfacePrep.triangles.size()), static_cast<std::uint32_t>(surfacePrep.nodes.size()),
			static_cast<std::uint32_t>(surfacePrep.leaves.size()), 0u, static_cast<std::uint32_t>(surfacePrep.metas.size()) };
		return true;
	}

	void GpuSolver::PrepareFrameSurfaces(const std::vector<FrameClaim>& a_claims)
	{
		surfaceFrame.Clear();
		{
			ZoneScopedN("SmpPhysics::SurfacePrep");
			for (const FrameClaim& frameClaim : a_claims) {
				const auto found = claimIndex.find(frameClaim.token);
				if (found == claimIndex.end() || !frameClaim.driverWorld)
					continue;
				Claim& claim = claims[found->second];
				if (claim.surfaceTopologyReady || frameClaim.driverWorld->size() != claim.driverCount)
					continue;
				ZoneScopedN("SmpPhysics::SurfaceBvhBuild");
				for (std::size_t surface = 0; surface < claim.surfaces.size(); ++surface) {
					const std::vector<Vec3> posed = PoseSurface(claim.surfaces[surface], *frameClaim.driverWorld);
					claim.surfaceBvhs[surface].Build(posed, claim.surfaces[surface].indices);
				}
				claim.surfaceTopologyReady = true;
				surfacePrepDirty = true;
			}
			if (surfacePrepDirty) {
				ZoneScopedN("SmpPhysics::RebuildSurfacePrep");
				RebuildSurfacePrep();
			}
		}
		if (!surfacePrepActive) {
			ZoneScopedN("SmpPhysics::AppendSurfaces");
			if (!surfacePool) {
				const std::size_t cores = std::max<std::size_t>(std::thread::hardware_concurrency() / 2, 1);
				surfacePool = std::make_unique<BS::thread_pool<>>(std::min(cores, kMaxSurfaceThreads));
			}
			for (std::size_t index = 0; index < a_claims.size(); ++index) {
				const FrameClaim& frameClaim = a_claims[index];
				const auto found = claimIndex.find(frameClaim.token);
				if (found == claimIndex.end() || !frameClaim.kinematicWorld || !frameClaim.driverWorld)
					continue;
				Claim& claim = claims[found->second];
				if (frameClaim.kinematicWorld->size() != claim.boneCount || frameClaim.driverWorld->size() != claim.driverCount)
					continue;
				const bool reusable = claim.cachedDrivers.size() == frameClaim.driverWorld->size() &&
				                      SurfaceDrift(claim.surfaceDrivers, claim.cachedDrivers, *frameClaim.driverWorld) < kSurfaceReuseDrift;
				if (reusable)
					continue;
				claim.cachedDrivers = *frameClaim.driverWorld;
				for (std::size_t surface = 0; surface < claim.surfaces.size(); ++surface) {
					claim.surfaceCache[surface].Clear();
					surfacePool->detach_task([&part = claim.surfaceCache[surface], &claim, &frameClaim, surface] {
						GpuRig::AppendSurface(part, claim.surfaces[surface], *frameClaim.driverWorld, claim.surfaceBvhs[surface]);
					});
				}
			}
			surfacePool->wait();
		}
	}

	bool GpuSolver::PackFrameClaims(const std::vector<FrameClaim>& a_claims, FramePack& a_pack)
	{
		ZoneScopedN("SmpPhysics::PackFrameClaims");
		auto* context = globals::d3d::context;
		a_pack.treeInputs.assign(treeHighWater, GpuRig::TreeInput{});
		a_pack.driverWorlds.assign(driverHighWater, GpuRig::DriverWorld{});
		a_pack.startedClaims.clear();
		a_pack.packedClaims.clear();
		a_pack.freshDrivers.clear();
		a_pack.rigidClaims.clear();
		a_pack.ground.clear();
		bool submitted = false;
		for (std::size_t claimSlot = 0; claimSlot < a_claims.size(); ++claimSlot) {
			const FrameClaim& frameClaim = a_claims[claimSlot];
			const auto found = claimIndex.find(frameClaim.token);
			if (found == claimIndex.end() || !frameClaim.kinematicWorld)
				continue;
			Claim& claim = claims[found->second];
			const std::vector<Transform>& kinematic = *frameClaim.kinematicWorld;
			if (kinematic.size() != claim.boneCount)
				continue;

			std::uint32_t firstSurface = claim.surfaceFirst;
			std::uint32_t surfaceCount = claim.surfaceCount;
			if (!surfacePrepActive) {
				firstSurface = static_cast<std::uint32_t>(surfaceFrame.metas.size());
				if (frameClaim.driverWorld && frameClaim.driverWorld->size() == claim.driverCount) {
					for (const GpuRig::SurfaceFrame& part : claim.surfaceCache) {
						std::uint32_t partFirst = 0;
						GpuRig::MergeSurfaceFrame(surfaceFrame, part, partFirst);
					}
				}
				surfaceCount = static_cast<std::uint32_t>(surfaceFrame.metas.size()) - firstSurface;
			}
			const std::uint32_t ground = frameClaim.ground ? GpuRig::AppendGround(a_pack.ground, *frameClaim.ground) : 0u;
			for (std::size_t tree = 0; tree < claim.rig.trees.size(); ++tree) {
				claim.inputs[tree] = GpuRig::MakeTreeInput(firstSurface, surfaceCount, frameClaim.rigidContacts, claim.boneCount, ground);
				a_pack.treeInputs[claim.boneOffset + static_cast<std::uint32_t>(tree)] = claim.inputs[tree];
			}
			const bool supplied = frameClaim.driverWorld && frameClaim.driverWorld->size() == claim.driverCount;
			a_pack.packedClaims.push_back(found->second);
			if (!frameClaim.hasPreviousInput || frameClaim.resetRequested || !claim.steppedDriversValid)
				a_pack.freshDrivers.emplace_back(claim.driverOffset, claim.driverCount);
			else if (frameClaim.freshDrivers) {
				for (const std::uint32_t driver : *frameClaim.freshDrivers) {
					if (driver < claim.driverCount)
						a_pack.freshDrivers.emplace_back(claim.driverOffset + driver, 1u);
				}
			}
			for (std::uint32_t index = 0; index < claim.driverCount; ++index) {
				const Transform driver = supplied ? (*frameClaim.driverWorld)[index] : Transform{};
				a_pack.driverWorlds[claim.driverOffset + index] = GpuRig::PackDriverWorld(driver);
			}
			const std::size_t staticColliders = claim.rig.collision.colliders.size();
			if (frameClaim.externalColliders && frameClaim.externalColliders->size() == kExternalColliderSlots &&
				staticColliders >= kExternalColliderSlots) {
				ZoneScopedN("SmpPhysics::ExternalColliders");
				std::vector<GpuRig::ColliderPacked> externals = *frameClaim.externalColliders;
				for (GpuRig::ColliderPacked& external : externals) {
					if (external.kind.y != GpuRig::kInvalidDriverSlot)
						external.kind.y += claim.driverOffset;
				}
				if (!GpuRig::SameColliders(claim.uploadedExternals, externals)) {
					const UINT first = static_cast<UINT>((claim.colliderOffset + staticColliders - kExternalColliderSlots) * sizeof(GpuRig::ColliderPacked));
					const D3D11_BOX region{ first, 0, 0, first + static_cast<UINT>(externals.size() * sizeof(GpuRig::ColliderPacked)), 1, 1 };
					context->UpdateSubresource(colliders->resource.get(), 0, &region, externals.data(), 0, 0);
					claim.uploadedExternals = std::move(externals);
				}
			}
			RigidGpuSolver::FrameClaim& rigid = a_pack.rigidClaims.emplace_back();
			rigid.token = frameClaim.token;
			rigid.kinematicWorld = frameClaim.kinematicWorld;
			rigid.hasPreviousInput = frameClaim.hasPreviousInput;
			rigid.resetRequested = frameClaim.resetRequested;
			rigid.deltaTime = frameClaim.deltaTime;
			rigid.wind = frameClaim.wind;
			rigid.windTime = frameClaim.windTime;
			rigid.windFactor = frameClaim.windFactor;
			for (const Grab& grab : frameClaim.grabs)
				rigid.pins.push_back({ grab.bone, grab.local, grab.target, grab.stiffness });
			if (claim.firstFrame == 0u) {
				claim.firstFrame = frameCounter + 1u;
				a_pack.startedClaims.push_back(found->second);
			}
			submitted = true;
		}
		return submitted;
	}

	void GpuSolver::UndoFramePack(const FramePack& a_pack)
	{
		for (const std::size_t index : a_pack.startedClaims)
			claims[index].firstFrame = 0u;
	}

	bool GpuSolver::UploadFramePack(const FramePack& a_pack)
	{
		auto* context = globals::d3d::context;
		{
			ZoneScopedN("SmpPhysics::UploadFrame");
			if (!surfacePrepActive) {
				if (!UploadDynamic(surfaceMetas, surfaceMetasSrv, surfaceMetaCapacity, surfaceFrame.metas, "SmpPhysics::PoolSurfaces") ||
					!UploadDynamic(surfaceTriangles, surfaceTrianglesSrv, surfaceTriangleCapacity, surfaceFrame.triangles, "SmpPhysics::PoolSurfaceTriangles") ||
					!UploadDynamic(surfaceNodes, surfaceNodesSrv, surfaceNodeCapacity, surfaceFrame.nodes, "SmpPhysics::PoolSurfaceNodes")) {
					return false;
				}
			}

			if (!UploadDiscard(context, inputs->resource.get(), a_pack.treeInputs.data(), a_pack.treeInputs.size() * sizeof(GpuRig::TreeInput)))
				return false;

			if (!a_pack.ground.empty() && !UploadDynamic(ground, groundSrv, groundCapacity, a_pack.ground, "SmpPhysics::GroundHeights", true))
				return false;

			if (!a_pack.driverWorlds.empty() && !UploadDiscard(context, drivers->resource.get(), a_pack.driverWorlds.data(), a_pack.driverWorlds.size() * sizeof(GpuRig::DriverWorld)))
				return false;
		}
		return true;
	}

	void GpuSolver::DispatchSurfacePrep()
	{
		auto* context = globals::d3d::context;
		if (surfacePrepActive) {
			GpuSurfacePrepConstants prep;
			prep.boneCount = static_cast<std::uint32_t>(surfacePrep.bones.size());
			prep.vertexCount = static_cast<std::uint32_t>(surfacePrep.vertices.size());
			prep.triangleCount = static_cast<std::uint32_t>(surfacePrep.triangles.size());
			prep.leafCount = static_cast<std::uint32_t>(surfacePrep.leaves.size());
			surfacePrepConstants->Update(prep);
			ID3D11Buffer* prepConstantView = surfacePrepConstants->CB();
			ID3D11ShaderResourceView* prepViews[kSurfacePrepViewCount] = { surfacePrepVerticesSrv.get(), surfacePrepBonesSrv.get(),
				surfacePrepTrianglesSrv.get(), surfacePrepNodesSrv.get(), surfacePrepLeavesSrv.get(), surfacePrepRefitSrv.get(), driversSrv.get() };
			ID3D11UnorderedAccessView* prepTargets[kSurfacePrepTargetCount] = { posedVerticesUav.get(), skinTranslationsUav.get(),
				skinRotationsUav.get(), gpuSurfaceTrianglesUav.get(), gpuSurfaceNodesUav.get() };
			CS_GPU_PASS("SmpPhysics::SurfacePrep");
			context->CSSetConstantBuffers(0, 1, &prepConstantView);
			context->CSSetShaderResources(0, kSurfacePrepViewCount, prepViews);
			context->CSSetUnorderedAccessViews(0, kSurfacePrepTargetCount, prepTargets, nullptr);
			if (prep.boneCount > 0u) {
				CS_GPU_PASS("SmpPhysics::SP_Bones");
				context->CSSetShader(surfaceBonesShader->get(), nullptr, 0);
				context->Dispatch(Groups(prep.boneCount), 1, 1);
			}
			if (prep.vertexCount > 0u) {
				CS_GPU_PASS("SmpPhysics::SP_Pose");
				context->CSSetShader(surfacePoseShader->get(), nullptr, 0);
				context->Dispatch(Groups(prep.vertexCount), 1, 1);
			}
			if (prep.triangleCount > 0u) {
				CS_GPU_PASS("SmpPhysics::SP_Triangles");
				context->CSSetShader(surfaceTrianglesShader->get(), nullptr, 0);
				context->Dispatch(Groups(prep.triangleCount), 1, 1);
			}
			if (prep.leafCount > 0u) {
				CS_GPU_PASS("SmpPhysics::SP_Leaves");
				context->CSSetShader(surfaceLeavesShader->get(), nullptr, 0);
				context->Dispatch(Groups(prep.leafCount), 1, 1);
			}
			for (std::uint32_t level = 0; level < surfacePrep.refitLevels; ++level) {
				prep.refitFirst = surfacePrep.refitLevelStart[level];
				prep.refitCount = surfacePrep.refitLevelStart[level + 1u] - prep.refitFirst;
				if (prep.refitCount == 0u)
					continue;
				CS_GPU_PASS("SmpPhysics::SP_Refit");
				surfacePrepConstants->Update(prep);
				context->CSSetShader(surfaceRefitShader->get(), nullptr, 0);
				context->Dispatch(Groups(prep.refitCount), 1, 1);
			}
			ID3D11ShaderResourceView* noPrepViews[kSurfacePrepViewCount] = {};
			ID3D11UnorderedAccessView* noPrepTargets[kSurfacePrepTargetCount] = {};
			context->CSSetShaderResources(0, kSurfacePrepViewCount, noPrepViews);
			context->CSSetUnorderedAccessViews(0, kSurfacePrepTargetCount, noPrepTargets, nullptr);
		}
		if (surfacePrepCheckRequested.exchange(false))
			RunSurfacePrepCheck();
	}

	void GpuSolver::DispatchContacts(const GpuSolverConstants& a_values)
	{
		auto* context = globals::d3d::context;
		const bool cloth = a_values.clothTriangleCount > 0u;
		ID3D11ShaderResourceView* views[kStepViewCount] = { cloth ? clothVertexListSrv.get() : nullptr, treesSrv.get(), inputsSrv.get(), cloth ? clothTriangleListSrv.get() : nullptr,
			cloth ? boneClothSrv.get() : nullptr, spheresSrv.get(), collidersSrv.get(), driversSrv.get(),
			surfacePrepActive ? surfacePrepMetasSrv.get() : surfaceMetasSrv.get(),
			surfacePrepActive ? gpuSurfaceTrianglesSrv.get() : surfaceTrianglesSrv.get(),
			surfacePrepActive ? gpuSurfaceNodesSrv.get() : surfaceNodesSrv.get(),
			cloth ? clothBoneListSrv.get() : nullptr, sphereListSrv.get(), boneTreesSrv.get(), driverDeltasSrv.get(),
			surfacePrepActive ? surfacePrepVerticesSrv.get() : nullptr, surfacePrepActive ? surfacePrepBonesSrv.get() : nullptr,
			surfacePrepActive ? surfacePrepTrianglesSrv.get() : nullptr, worldTrianglesSrv.get(), worldNodesSrv.get(),
			surfacePrepActive ? surfacePrepCreditsSrv.get() : nullptr, groundSrv.get() };
		ID3D11UnorderedAccessView* contactTargets[kStepTargetCount] = { cloth ? clothPosedUav.get() : nullptr, worldsUav.get(), cloth ? clothHitsUav.get() : nullptr, contactsUav.get(),
			cloth ? clothHitCountsUav.get() : nullptr, sphereHitsUav.get(), boneCullUav.get(), cloth ? clothFoldsUav.get() : nullptr };
		ID3D11Buffer* constantView = constants->CB();
		CS_GPU_PASS("SmpPhysics::ContactPasses");
		context->CSSetConstantBuffers(0, 1, &constantView);
		context->CSSetShaderResources(0, kStepViewCount, views);
		context->CSSetUnorderedAccessViews(0, kStepTargetCount, contactTargets, nullptr);
		{
			CS_GPU_PASS("SmpPhysics::ContactCull");
			context->CSSetShader(contactCullShader->get(), nullptr, 0);
			context->Dispatch(Groups(a_values.boneCount), 1, 1);
		}
		if (cloth) {
			{
				CS_GPU_PASS("SmpPhysics::ClothVertices");
				context->CSSetShader(clothVertexShader->get(), nullptr, 0);
				context->Dispatch(Groups(a_values.clothVertexCount), 1, 1);
			}
			{
				CS_GPU_PASS("SmpPhysics::ClothTriangles");
				context->CSSetShader(clothTriangleShader->get(), nullptr, 0);
				context->Dispatch(Groups(a_values.clothTriangleCount), 1, 1);
			}
			CS_GPU_PASS("SmpPhysics::ClothFold");
			context->CSSetShader(clothFoldShader->get(), nullptr, 0);
			context->Dispatch(Groups(static_cast<std::uint32_t>(clothBoneListShadow.size()) / GpuRig::kClothFoldChunk), 1, 1);
		}
		{
			CS_GPU_PASS("SmpPhysics::ContactSpheres");
			context->CSSetShader(contactSphereShader->get(), nullptr, 0);
			context->Dispatch(Groups(a_values.sphereCount), 1, 1);
		}
		{
			CS_GPU_PASS("SmpPhysics::ContactReduce");
			context->CSSetShader(contactReduceShader->get(), nullptr, 0);
			context->Dispatch(Groups(a_values.boneCount), 1, 1);
		}
	}

	bool GpuSolver::SubmitFrame(const std::vector<FrameClaim>& a_claims)
	{
		ZoneScopedN("GpuSolver::SubmitFrame");
		lastSkip = StepSkip::None;
		try {
			return SubmitFrameUnchecked(a_claims);
		} catch (const std::exception& error) {
			const std::string reason = std::format("a GPU frame could not be recorded ({}); claimed hair stays at the engine's pose", error.what());
			Fail(reason.c_str());
			return false;
		}
	}

	bool GpuSolver::SubmitFrameUnchecked(const std::vector<FrameClaim>& a_claims)
	{
		// While the startup compile runs, claims keep the engine pose (PoseReady stays false) instead of the game waiting for it.
		// The shaders are rebuilt here after a shader cache clear, so claims already running do not dispatch nothing.
		if (!available || !trees || claims.empty() || Util::GetShaderPrewarmStatus().running || !EnsureShaders())
			return false;
		auto* context = globals::d3d::context;
		if (!context)
			return false;
		// Nothing is recorded before this point, so a refused frame leaves every claim at the engine's pose.
		const ContextLock::Guard guard;
		if (!guard.Admitted()) {
			lastSkip = StepSkip::RendererBusy;
			return false;
		}

		UploadStatics();
		UploadWorldPool();

		ZoneScopedN("SmpPhysics::SubmitFrame");
		PrepareFrameSurfaces(a_claims);
		FramePack& pack = framePack;
		if (!PackFrameClaims(a_claims, pack)) {
			lastSkip = StepSkip::NothingPacked;
			return false;
		}
		if (!UploadFramePack(pack)) {
			UndoFramePack(pack);
			lastSkip = StepSkip::UploadRefused;
			return false;
		}

		ZoneNamedN(recordZone, "SmpPhysics::RecordDispatches", true);
		++frameCounter;
		GpuSolverConstants values;
		values.boneCount = boneHighWater;
		values.sphereCount = sphereCount;
		values.clothVertexCount = clothVertexCount;
		values.clothTriangleCount = clothTriangleCount;
		values.worldNodeCount = worldNodeCount;
		values.worldPenetration = kWorldPenetration;
		constants->Update(values);

		Readback* slot = nullptr;
		for (Readback& readback : readbacks) {
			if (!readback.pending && !readback.hasResult) {
				slot = &readback;
				break;
			}
		}

		const bool takeContacts = !pack.rigidClaims.empty() && std::ranges::any_of(a_claims, [](const FrameClaim& a_claim) { return a_claim.rigidContacts; });
		if (!takeContacts)
			DispatchSurfacePrep();
		if (!pack.rigidClaims.empty()) {
			const std::vector<GpuRig::DriverWorld>& start = steppedDrivers.size() == pack.driverWorlds.size() ? steppedDrivers : pack.driverWorlds;
			std::vector<GpuRig::DriverWorld>& from = blendFrom;
			from.assign(start.begin(), start.end());
			for (const auto& [offset, count] : pack.freshDrivers)
				std::copy_n(pack.driverWorlds.begin() + offset, count, from.begin() + offset);
			liveDrivers.clear();
			for (const std::size_t index : pack.packedClaims)
				liveDrivers.emplace_back(claims[index].driverOffset, claims[index].driverCount);
			std::vector<GpuRig::DriverWorld>& blended = blendOut;
			blended.assign(pack.driverWorlds.begin(), pack.driverWorlds.end());
			std::vector<GpuRig::DriverDelta>& deltas = deltaScratch;
			deltas.assign(pack.driverWorlds.size(), GpuRig::DriverDelta{});
			bool deltasUploaded = false;
			const auto contactPass = [this, &values, &pack, &from, &blended, &deltas, &deltasUploaded](std::uint32_t, float a_fraction, float a_total) {
				if (!pack.driverWorlds.empty()) {
					ZoneScopedN("SmpPhysics::BlendDrivers");
					GpuRig::BlendDriverRanges(from, pack.driverWorlds, liveDrivers, a_fraction, blended);
					(void)UploadDiscard(globals::d3d::context, drivers->resource.get(), blended.data(), blended.size() * sizeof(GpuRig::DriverWorld));
				}
				if (!deltas.empty() && !deltasUploaded) {
					ZoneScopedN("SmpPhysics::DriverDeltas");
					GpuRig::FillDriverDeltas(from, pack.driverWorlds, liveDrivers, a_total, deltas);
					(void)UploadDiscard(globals::d3d::context, driverDeltas->resource.get(), deltas.data(), deltas.size() * sizeof(GpuRig::DriverDelta));
					deltasUploaded = true;
				}
				DispatchSurfacePrep();
				DispatchContacts(values);
			};
			const bool stepped = rigidSolver.Dispatch(pack.rigidClaims, worldsUav.get(), outputsUav.get(), takeContacts ? contactsSrv.get() : nullptr, contactPass);
			if (!rigidSolver.Available()) {
				UndoFramePack(pack);
				Fail("the rigid solver became unavailable; claimed hair stays at the engine's pose");
				return false;
			}
			if (rigidSolver.UploadRefused())
				lastSkip = StepSkip::UploadRefused;
			if (stepped) {
				if (takeContacts && !pack.driverWorlds.empty())
					(void)UploadDiscard(globals::d3d::context, drivers->resource.get(), pack.driverWorlds.data(), pack.driverWorlds.size() * sizeof(GpuRig::DriverWorld));
				steppedDrivers.swap(pack.driverWorlds);
				for (Claim& claim : claims)
					claim.steppedDriversValid = false;
				for (const std::size_t index : pack.packedClaims)
					claims[index].steppedDriversValid = true;
			} else if (takeContacts) {
				DispatchSurfacePrep();
			}
		}

		if (!contactStagingPending && !cullStagingPending && contactStatsRequested.exchange(false)) {
			if (!contactStaging || contactStagingSlots != slotCapacity) {
				const Buffer staging(StagingBufferDesc(slotCapacity * kContactLanes * static_cast<std::uint32_t>(sizeof(GpuRig::BoneContact))), nullptr, "SmpPhysics::PoolContactReadback");
				contactStaging = staging.resource;
				contactStagingSlots = slotCapacity;
				cullStaging = nullptr;
				sphereRangeStaging = nullptr;
			}
			context->CopyResource(contactStaging.get(), contacts->resource.get());
			contactStagingPending = true;
			if (!cullStaging || !sphereRangeStaging) {
				const Buffer cull(StagingBufferDesc(slotCapacity * static_cast<std::uint32_t>(sizeof(std::array<std::uint32_t, 4>))), nullptr, "SmpPhysics::PoolBoneCullReadback");
				const Buffer ranges(StagingBufferDesc(slotCapacity * static_cast<std::uint32_t>(sizeof(GpuRig::BoneSpheres))), nullptr, "SmpPhysics::PoolSphereRangeReadback");
				cullStaging = cull.resource;
				sphereRangeStaging = ranges.resource;
			}
			context->CopyResource(cullStaging.get(), boneCull->resource.get());
			context->CopyResource(sphereRangeStaging.get(), spheres->resource.get());
			cullStagingPending = true;
		}

		if (slot) {
			context->CopyResource(slot->buffer.get(), outputs->resource.get());
			slot->pending = true;
			slot->hasResult = false;
			slot->result.clear();
			slot->serial = ++nextSerial;
			slot->frame = frameCounter;
		}

		UnbindCompute<kStepViewCount, kStepTargetCount>(context);
		for (const std::size_t index : pack.packedClaims)
			claims[index].lastSubmittedFrame = frameCounter;
		if (flushAfterSubmit)
			context->Flush();
		return true;
	}

	GpuRig::CullSummary GpuSolver::CullStats() const
	{
		const std::scoped_lock lock(contactStatsMutex);
		return cullStats;
	}

	std::vector<GpuSolver::ContactStat> GpuSolver::ContactStats() const
	{
		const std::scoped_lock lock(contactStatsMutex);
		return contactStats;
	}

	bool GpuSolver::Poll(std::vector<ClaimResult>& a_results)
	{
		ZoneScopedN("GpuSolver::Poll");
		a_results.clear();
		if (!available || !outputs || claims.empty())
			return false;
		auto* context = globals::d3d::context;
		if (!context)
			return false;
		// The readbacks map on the same context, so a refused frame leaves its snapshots pending.
		const ContextLock::Guard guard;
		if (!guard.Admitted())
			return false;
		// A blocking Map would wait for the GPU while the renderer lock is held, so a lock installs the non-blocking read.
		const bool wait = waitForReadback && !ContextLock::Configured();

		if (cullStagingPending) {
			D3D11_MAPPED_SUBRESOURCE cullMapped{};
			D3D11_MAPPED_SUBRESOURCE rangeMapped{};
			if (context->Map(cullStaging.get(), 0, D3D11_MAP_READ, D3D11_MAP_FLAG_DO_NOT_WAIT, &cullMapped) == S_OK) {
				if (context->Map(sphereRangeStaging.get(), 0, D3D11_MAP_READ, D3D11_MAP_FLAG_DO_NOT_WAIT, &rangeMapped) == S_OK) {
					const std::size_t slots = std::min<std::size_t>(boneHighWater, contactStagingSlots);
					const GpuRig::CullSummary summary = GpuRig::SummariseCull(
						{ static_cast<const std::array<std::uint32_t, 4>*>(cullMapped.pData), slots }, { static_cast<const GpuRig::BoneSpheres*>(rangeMapped.pData), slots });
					context->Unmap(sphereRangeStaging.get(), 0);
					cullStagingPending = false;
					const std::scoped_lock lock(contactStatsMutex);
					cullStats = summary;
				}
				context->Unmap(cullStaging.get(), 0);
			}
		}

		if (contactStagingPending) {
			D3D11_MAPPED_SUBRESOURCE mapped{};
			if (context->Map(contactStaging.get(), 0, D3D11_MAP_READ, D3D11_MAP_FLAG_DO_NOT_WAIT, &mapped) == S_OK) {
				const auto* data = static_cast<const GpuRig::BoneContact*>(mapped.pData);
				std::vector<ContactStat> stats;
				for (const Claim& claim : claims) {
					ContactStat stat;
					stat.token = claim.token;
					for (std::uint32_t bone = 0; bone < claim.boneCount && claim.boneOffset + bone < contactStagingSlots; ++bone) {
						bool touching = false;
						for (std::uint32_t lane = 0; lane < kContactLanes; ++lane) {
							const GpuRig::BoneContact& contact = data[(claim.boneOffset + bone) * kContactLanes + lane];
							const float depth = contact.depth;
							if (!(depth > 0.0f))
								continue;
							touching = true;
							stat.bones.push_back(bone);
							stat.contacts.push_back(contact);
							stat.meanDepth += depth;
							stat.maxDepth = std::max(stat.maxDepth, depth);
						}
						if (touching)
							++stat.touching;
					}
					if (!stat.contacts.empty())
						stat.meanDepth /= static_cast<float>(stat.contacts.size());
					stats.push_back(stat);
				}
				context->Unmap(contactStaging.get(), 0);
				contactStagingPending = false;
				const std::scoped_lock lock(contactStatsMutex);
				contactStats = std::move(stats);
			}
		}

		for (Readback& readback : readbacks) {
			if (!readback.pending)
				continue;
			D3D11_MAPPED_SUBRESOURCE mapped{};
			const HRESULT result = context->Map(readback.buffer.get(), 0, D3D11_MAP_READ, wait ? 0 : D3D11_MAP_FLAG_DO_NOT_WAIT, &mapped);
			if (result == DXGI_ERROR_WAS_STILL_DRAWING)
				continue;
			if (FAILED(result)) {
				readback.pending = false;
				Fail("the GPU solver readback failed; claimed hair stays at the engine's pose");
				return false;
			}
			const auto* data = static_cast<const GpuRig::BoneOutput*>(mapped.pData);
			readback.result.clear();
			readback.result.reserve(claims.size());
			for (const Claim& claim : claims) {
				// A snapshot taken before the claim's first dispatch holds whatever its slots held then.
				if (claim.firstFrame == 0u || claim.firstFrame > readback.frame)
					continue;
				ClaimResult claimResult;
				claimResult.token = claim.token;
				claimResult.frame = readback.frame;
				claimResult.bones.assign(claim.boneCount, Transform{});
				for (const std::uint32_t bone : claim.rig.order) {
					const GpuRig::BoneOutput& output = data[bone];
					Transform& transform = claimResult.bones[bone - claim.boneOffset];
					transform.rotation = { output.rotation.x, output.rotation.y, output.rotation.z, output.rotation.w };
					transform.translation = { output.translation.x, output.translation.y, output.translation.z };
					claimResult.failed = claimResult.failed || output.status.x != 0u;
				}
				readback.result.push_back(std::move(claimResult));
			}
			context->Unmap(readback.buffer.get(), 0);
			readback.pending = false;
			readback.hasResult = true;
		}

		Readback* newest = nullptr;
		for (Readback& readback : readbacks) {
			if (readback.hasResult && (!newest || readback.serial > newest->serial))
				newest = &readback;
		}
		if (!newest)
			return false;

		for (Readback& readback : readbacks) {
			if (&readback != newest) {
				readback.hasResult = false;
				readback.result.clear();
			}
		}

		if (frameCounter > newest->frame && frameCounter - newest->frame > kMaximumResultAge) {
			newest->hasResult = false;
			newest->result.clear();
			return false;
		}

		a_results = std::move(newest->result);
		newest->hasResult = false;
		newest->result.clear();
		return true;
	}
}
