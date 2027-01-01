#pragma once

// Shared scene, kernel loader and dispatch for the GPU contact tests: the contact passes over a scene of any bone count
// and tree layout, returning every bone's contact lanes.

#include "d3d/ClothGpuSolver.h"
#include "rigid_gpu_harness.h"
#include "smp/ClothTriangles.h"
#include "smp/Collision.h"
#include "smp/GpuRigPacking.h"
#include "smp/SolverCommon.h"
#include "smp/WorldPool.h"
#include "surface_prep_gpu_harness.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <optional>
#include <utility>
#include <vector>

namespace SmpPhysics::ContactGpuTest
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

	inline constexpr float kContactSkin{ SmpPhysics::kContactSkin };
	inline constexpr float kSentinelDepth{ 123.0f };

	/** @brief The tree of each bone of a four-bone scene whose bones 0 and 1 form tree 0 and bones 2 and 3 tree 1. */
	inline constexpr std::array<std::uint32_t, 4> kFallbackBoneTrees{ 0u, 0u, 1u, 1u };

	struct ContactKernels
	{
		GpuDevice gpu;
		ComPtr<ID3D11ComputeShader> cull;
		ComPtr<ID3D11ComputeShader> spheres;
		ComPtr<ID3D11ComputeShader> reduce;
		ComPtr<ID3D11ComputeShader> clothVertices;
		ComPtr<ID3D11ComputeShader> clothTriangles;
		ComPtr<ID3D11ComputeShader> clothFold;
	};

	inline const ContactKernels& LoadKernels()
	{
		static const ContactKernels built = [] {
			ContactKernels value;
			value.gpu = CreateDevice(D3D_DRIVER_TYPE_WARP);
			const std::filesystem::path path = std::filesystem::path(SMPPHYSICS_FEATURE_SHADER_DIR) / "SmpPhysics" / "ContactCS.hlsl";
			ID3D11Device* device = value.gpu.device.Get();
			value.cull = CompileKernel(device, "ContactCull", path);
			value.spheres = CompileKernel(device, "ContactSpheres", path);
			value.reduce = CompileKernel(device, "ContactReduce", path);
			value.clothVertices = CompileKernel(device, "ClothVertices", path);
			value.clothTriangles = CompileKernel(device, "ClothTriangles", path);
			value.clothFold = CompileKernel(device, "ClothFold", path);
			return value;
		}();
		return built;
	}

	/** @brief The claim the passes run over; every bone keeps its own sphere list and world position. */
	struct Scene
	{
		std::vector<Collider> colliders;
		std::vector<std::vector<BoneSphere>> spheres;
		std::vector<Transform> boneWorld;
		Transform driver;
		std::vector<SkinnedSurface> surfaces;
		float contactSkin{ kContactSkin };
		std::uint32_t driverCount{ 1 };                    ///< every driver sits at driver
		ClothTriangleSet cloth;                            ///< empty runs the passes a claim without cloth triangles gets
		bool bodyBones{};                                  ///< bind the surfaces' vertices, bones and faces, so a hit is credited to every bone of its body vertex
		bool surfacePrepKeys{};                            ///< run SurfacePrep so each posed face carries the driver keys it really has, rather than faceKeys' stand-ins
		std::vector<std::vector<std::uint32_t>> faceKeys;  ///< per surface and source face, the driver slot plus one the GPU surface pass writes into the posed face; a missing entry is 0
		std::vector<std::uint32_t> boneTrees;              ///< the tree of each bone; empty uses kFallbackBoneTrees
		std::vector<Vec3> world;                           ///< world triangles as BuildWorldPool takes them, three consecutive points each
		std::optional<GroundHeights> ground;               ///< what the plane colliders stand for; empty leaves them planes
	};

	struct PassOptions
	{
		std::vector<bool> takesContacts;  ///< empty: every tree takes contacts
		std::vector<GpuRig::DriverDelta> driverDeltas;
	};

	/** @brief A scene's contact query buffers and views, kept alive while the cloth solver dispatches over them. */
	struct ContactSceneGpu
	{
		std::array<ComPtr<ID3D11Buffer>, 10> buffers;
		std::array<ComPtr<ID3D11ShaderResourceView>, 10> views;
		ContactViews contact;
	};

	/** @brief Packs a scene's trees, colliders, drivers, surfaces and world for the cloth contact query on a_device. */
	inline ContactSceneGpu BuildContactScene(ID3D11Device* a_device, const Scene& a_scene, std::uint32_t a_treeSlot = 0u)
	{
		ContactSceneGpu built;
		const std::size_t treeCount = std::max<std::size_t>(1u, static_cast<std::size_t>(a_treeSlot) + 1u);
		GpuRig::CollisionData collision = GpuRig::PackCollision(a_scene.spheres, a_scene.colliders, a_scene.driverCount);
		const WorldPool worldPool = BuildWorldPool(a_scene.world);
		std::vector<GpuRig::TreeStatic> trees(treeCount);
		for (GpuRig::TreeStatic& tree : trees)
			tree.contact = { 0u, static_cast<std::uint32_t>(collision.colliders.size()), 0u, a_scene.driverCount };
		std::vector<GpuRig::TreeInput> inputs(treeCount);
		std::vector<float> ground;
		const std::uint32_t groundIndex = a_scene.ground ? GpuRig::AppendGround(ground, *a_scene.ground) : 0u;
		for (GpuRig::TreeInput& input : inputs) {
			input.contact.z = a_scene.contactSkin;
			input.contact.w = static_cast<float>(groundIndex);
		}
		const std::vector<GpuRig::DriverWorld> drivers(a_scene.driverCount, GpuRig::PackDriverWorld(a_scene.driver));
		GpuRig::SurfaceFrame surfaceFrame;
		std::uint32_t firstMeta = 0;
		std::uint32_t metaCount = 0;
		if (!a_scene.surfaces.empty())
			GpuRig::AppendSurfaces(surfaceFrame, a_scene.surfaces, { a_scene.driver }, firstMeta, metaCount);
		for (GpuRig::TreeInput& input : inputs) {
			input.surface.x = firstMeta;
			input.surface.y = metaCount;
			input.surface.z = 1u;
		}
		const auto bind = [&](std::size_t a_slot, auto& a_values) {
			built.buffers[a_slot] = CreateTyped(a_device, a_values, D3D11_BIND_SHADER_RESOURCE);
			built.views[a_slot] = CreateSrv(a_device, built.buffers[a_slot].Get(), a_values.size());
		};
		bind(0, trees);
		bind(1, inputs);
		bind(2, collision.colliders);
		bind(3, drivers);
		bind(4, surfaceFrame.metas);
		bind(5, surfaceFrame.triangles);
		bind(6, surfaceFrame.nodes);
		bind(7, worldPool.triangles);
		bind(8, worldPool.nodes);
		bind(9, ground);
		built.contact.trees = built.views[0].Get();
		built.contact.treeInputs = built.views[1].Get();
		built.contact.colliders = built.views[2].Get();
		built.contact.drivers = built.views[3].Get();
		built.contact.surfaces = built.views[4].Get();
		built.contact.surfaceTriangles = built.views[5].Get();
		built.contact.surfaceNodes = built.views[6].Get();
		built.contact.worldTriangles = built.views[7].Get();
		built.contact.worldNodes = built.views[8].Get();
		built.contact.ground = built.views[9].Get();
		built.contact.worldNodeCount = static_cast<std::uint32_t>(worldPool.nodes.size());
		built.contact.worldPenetration = kWorldPenetration;
		return built;
	}

	inline GpuRig::BoneContact Sentinel()
	{
		GpuRig::BoneContact value;
		value.depth = kSentinelDepth;
		return value;
	}

	/** @brief Dispatches the contact passes over a scene, the two cloth passes among them when it has cloth triangles, and returns every bone's contact lanes, kContactLanes per bone; a skipped bone keeps the sentinel in each. @param a_cull Receives each bone's cull record as four uints, so a test can read the world flag it writes. */
	inline std::vector<GpuRig::BoneContact> RunLanes(const Scene& a_scene, const PassOptions& a_options, std::vector<std::uint32_t>* a_cull = nullptr)
	{
		const ContactKernels& kernels = LoadKernels();
		ID3D11Device* device = kernels.gpu.device.Get();
		ID3D11DeviceContext* context = kernels.gpu.context.Get();

		const std::size_t boneCount = a_scene.boneWorld.size();
		std::vector<std::uint32_t> boneTrees = a_scene.boneTrees;
		if (boneTrees.empty())
			boneTrees.assign(kFallbackBoneTrees.begin(), kFallbackBoneTrees.end());
		std::size_t treeCount = 1;
		for (const std::uint32_t tree : boneTrees)
			treeCount = std::max(treeCount, static_cast<std::size_t>(tree) + 1);

		GpuRig::CollisionData collision = GpuRig::PackCollision(a_scene.spheres, a_scene.colliders, a_scene.driverCount);
		GpuRig::PackClothTriangles(collision, a_scene.cloth);
		const WorldPool worldPool = BuildWorldPool(a_scene.world);
		const bool cloth = !collision.clothTriangles.empty();
		std::vector<GpuRig::SphereRecord> sphereList = collision.sphereList;
		std::size_t cursor = 0;
		for (std::size_t bone = 0; bone < boneCount; ++bone)
			for (std::size_t index = 0; index < a_scene.spheres[bone].size(); ++index)
				sphereList[cursor++].exempt.y = static_cast<std::uint32_t>(bone);

		std::vector<GpuRig::TreeStatic> trees(treeCount);
		for (GpuRig::TreeStatic& tree : trees)
			tree.contact = { 0u, static_cast<std::uint32_t>(collision.colliders.size()), 0u, a_scene.driverCount };

		std::vector<GpuRig::TreeInput> inputs(treeCount);
		std::vector<float> ground;
		const std::uint32_t groundIndex = a_scene.ground ? GpuRig::AppendGround(ground, *a_scene.ground) : 0u;
		for (GpuRig::TreeInput& input : inputs) {
			input.contact.z = a_scene.contactSkin;
			input.contact.w = static_cast<float>(groundIndex);
		}
		for (std::size_t tree = 0; tree < treeCount; ++tree) {
			const bool takes = a_options.takesContacts.empty() || (tree < a_options.takesContacts.size() && a_options.takesContacts[tree]);
			inputs[tree].surface.z = takes ? 1u : 0u;
		}

		std::vector<GpuRig::BoneWorld> worlds(boneCount);
		for (std::size_t bone = 0; bone < boneCount; ++bone) {
			const Vec3& translation = a_scene.boneWorld[bone].translation;
			worlds[bone].rotation = { 1.0f, 0.0f, 0.0f, 0.0f };
			worlds[bone].translation = { translation.x, translation.y, translation.z, 0.0f };
		}
		const std::vector<GpuRig::DriverWorld> drivers(a_scene.driverCount, { { 1.0f, 0.0f, 0.0f, 0.0f }, { a_scene.driver.translation.x, a_scene.driver.translation.y, a_scene.driver.translation.z, 0.0f } });
		GpuRig::SurfaceFrame surfaceFrame;
		std::uint32_t firstMeta = 0;
		std::uint32_t metaCount = 0;
		if (!a_scene.surfaces.empty())
			GpuRig::AppendSurfaces(surfaceFrame, a_scene.surfaces, { a_scene.driver }, firstMeta, metaCount);
		for (GpuRig::TreeInput& input : inputs) {
			input.surface.x = firstMeta;
			input.surface.y = metaCount;
		}
		if (a_scene.surfacePrepKeys && !a_scene.surfaces.empty()) {
			const std::vector<Transform> prepDriverWorld(a_scene.driverCount, a_scene.driver);
			GpuRig::SurfacePrepData prep;
			std::vector<std::uint32_t> metaOf(a_scene.surfaces.size(), 0xFFFFFFFFu);
			for (std::size_t surface = 0; surface < a_scene.surfaces.size(); ++surface) {
				TriangleBvh bvh;
				bvh.Build(PoseSurface(a_scene.surfaces[surface], prepDriverWorld), a_scene.surfaces[surface].indices);
				if (GpuRig::AppendSurfacePrep(prep, a_scene.surfaces[surface], bvh, 0u, a_scene.driverCount))
					metaOf[surface] = static_cast<std::uint32_t>(prep.metas.size() - 1);
			}
			GpuRig::FinalizeSurfacePrep(prep);
			const std::vector<GpuRig::SurfaceTriangle> posed = SurfacePrepGpuTest::RunSurfacePrep(prep, drivers);
			for (std::size_t surface = 0; surface < metaOf.size() && surface < surfaceFrame.metas.size(); ++surface) {
				if (metaOf[surface] == 0xFFFFFFFFu)
					continue;
				const GpuRig::SurfaceMeta& prepMeta = prep.metas[metaOf[surface]];
				const GpuRig::SurfaceMeta& meta = surfaceFrame.metas[surface];
				std::vector<std::uint32_t> recordOf(a_scene.surfaces[surface].indices.size() / 3, 0xFFFFFFFFu);
				for (std::uint32_t slot = 0; slot < prepMeta.dimensions.w; ++slot) {
					const std::uint32_t source = std::bit_cast<std::uint32_t>(posed[prepMeta.base.x + slot].a.w);
					if (source < recordOf.size())
						recordOf[source] = prepMeta.base.x + slot;
				}
				for (std::uint32_t slot = 0; slot < meta.dimensions.w; ++slot) {
					GpuRig::SurfaceTriangle& face = surfaceFrame.triangles[meta.base.x + slot];
					const std::uint32_t source = std::bit_cast<std::uint32_t>(face.a.w);
					if (source >= recordOf.size() || recordOf[source] == 0xFFFFFFFFu)
						continue;
					face.b.w = posed[recordOf[source]].b.w;
					face.c.w = posed[recordOf[source]].c.w;
				}
			}
		}
		for (std::size_t surface = 0; !a_scene.surfacePrepKeys && surface < a_scene.faceKeys.size() && surface < surfaceFrame.metas.size(); ++surface) {
			const GpuRig::SurfaceMeta& meta = surfaceFrame.metas[surface];
			for (std::uint32_t slot = 0; slot < meta.dimensions.w; ++slot) {
				GpuRig::SurfaceTriangle& face = surfaceFrame.triangles[meta.base.x + slot];
				const std::uint32_t source = std::bit_cast<std::uint32_t>(face.a.w);
				if (source < a_scene.faceKeys[surface].size())
					face.b.w = std::bit_cast<float>(a_scene.faceKeys[surface][source]);
			}
		}
		const std::vector<GpuRig::BoneContact> contacts(boneCount * kContactLanes, Sentinel());
		const std::vector<float> hits(sphereList.size() * 12);
		const std::vector<std::uint32_t> cull(boneCount * 4);
		const std::vector<std::uint32_t> unused(4);

		std::array<ComPtr<ID3D11Buffer>, 8> targetBuffers;
		targetBuffers[1] = CreateTyped(device, worlds, D3D11_BIND_UNORDERED_ACCESS);
		targetBuffers[3] = CreateTyped(device, contacts, D3D11_BIND_UNORDERED_ACCESS);
		targetBuffers[5] = CreateStructured(device, sizeof(GpuRig::SphereHit), sphereList.size(), D3D11_BIND_UNORDERED_ACCESS);
		targetBuffers[6] = CreateStructured(device, 16, boneCount, D3D11_BIND_UNORDERED_ACCESS);
		const std::size_t clothHitCount = collision.clothTriangles.size() * kClothTriangleHits;
		const std::size_t clothFoldChunks = collision.clothBoneList.size() / GpuRig::kClothFoldChunk;
		const std::size_t clothFoldCount = std::max<std::size_t>(clothFoldChunks, 1) * kContactLanes;
		if (cloth) {
			targetBuffers[0] = CreateStructured(device, sizeof(GpuRig::Float4), collision.clothVertices.size(), D3D11_BIND_UNORDERED_ACCESS);
			targetBuffers[2] = CreateStructured(device, sizeof(GpuRig::SphereHit), clothHitCount, D3D11_BIND_UNORDERED_ACCESS);
			targetBuffers[4] = CreateStructured(device, sizeof(std::uint32_t), collision.clothTriangles.size(), D3D11_BIND_UNORDERED_ACCESS);
			targetBuffers[7] = CreateStructured(device, sizeof(GpuRig::ClothFold), clothFoldCount, D3D11_BIND_UNORDERED_ACCESS);
		}
		const std::array<std::size_t, 8> targetCounts{ collision.clothVertices.size(), boneCount, clothHitCount, boneCount * kContactLanes, collision.clothTriangles.size(), sphereList.size(), boneCount, clothFoldCount };
		std::array<ID3D11UnorderedAccessView*, 8> targets{};
		std::array<ComPtr<ID3D11UnorderedAccessView>, 8> targetViews;
		for (std::size_t slot = 0; slot < targets.size(); ++slot) {
			if (!targetBuffers[slot])
				continue;
			targetViews[slot] = CreateUav(device, targetBuffers[slot].Get(), targetCounts[slot]);
			targets[slot] = targetViews[slot].Get();
		}

		std::array<ComPtr<ID3D11Buffer>, 22> sourceBuffers;
		std::array<std::size_t, 22> sourceCounts{};
		const auto bind = [&](std::size_t slot, auto& values) {
			sourceBuffers[slot] = CreateTyped(device, values, D3D11_BIND_SHADER_RESOURCE);
			sourceCounts[slot] = values.size();
		};
		if (cloth) {
			bind(0, collision.clothVertices);
			bind(3, collision.clothTriangles);
			bind(4, collision.boneCloth);
			bind(11, collision.clothBoneList);
		}
		bind(1, trees);
		bind(2, inputs);
		bind(5, collision.spheres);
		bind(6, collision.colliders);
		bind(7, drivers);
		bind(8, surfaceFrame.metas);
		bind(9, surfaceFrame.triangles);
		bind(10, surfaceFrame.nodes);
		bind(12, sphereList);
		bind(13, boneTrees);
		if (!a_options.driverDeltas.empty())
			bind(14, a_options.driverDeltas);
		bind(18, worldPool.triangles);
		bind(19, worldPool.nodes);
		if (!ground.empty())
			bind(21, ground);
		std::vector<GpuRig::SurfacePrepVertex> bodyVertices;
		std::vector<GpuRig::SurfacePrepBone> bodyBones;
		std::vector<GpuRig::Uint4> bodyFaces(surfaceFrame.triangles.size(), { GpuRig::kInvalidDriverSlot, GpuRig::kInvalidDriverSlot, GpuRig::kInvalidDriverSlot, 0u });
		for (std::size_t surface = 0; a_scene.bodyBones && surface < a_scene.surfaces.size() && surface < surfaceFrame.metas.size(); ++surface) {
			const SkinnedSurface& body = a_scene.surfaces[surface];
			const auto vertexBase = static_cast<std::uint32_t>(bodyVertices.size());
			const auto boneBase = static_cast<std::uint32_t>(bodyBones.size());
			for (const SkinnedVertex& vertex : body.vertices) {
				GpuRig::SurfacePrepVertex packed;
				packed.position = { vertex.position.x, vertex.position.y, vertex.position.z, 0.0f };
				const auto slotOf = [&](std::size_t a_slot) { return vertex.bone[a_slot] >= 0 ? boneBase + static_cast<std::uint32_t>(vertex.bone[a_slot]) : GpuRig::kInvalidDriverSlot; };
				packed.bones = { slotOf(0), slotOf(1), slotOf(2), slotOf(3) };
				packed.weights = { vertex.weight[0], vertex.weight[1], vertex.weight[2], vertex.weight[3] };
				bodyVertices.push_back(packed);
			}
			for (std::size_t bone = 0; bone < body.boneDriver.size(); ++bone) {
				GpuRig::SurfacePrepBone packed;
				packed.driver = { body.boneDriver[bone] >= 0 ? static_cast<std::uint32_t>(body.boneDriver[bone]) : GpuRig::kInvalidDriverSlot,
					std::bit_cast<std::uint32_t>(bone < body.boneThreshold.size() ? body.boneThreshold[bone] : 0.0f),
					bone < body.boneRigBone.size() && body.boneRigBone[bone] >= 0 ? static_cast<std::uint32_t>(body.boneRigBone[bone]) + 1u : 0u, 0u };
				bodyBones.push_back(packed);
			}
			const GpuRig::SurfaceMeta& meta = surfaceFrame.metas[surface];
			for (std::uint32_t slot = 0; slot < meta.dimensions.w; ++slot) {
				const std::size_t source = std::bit_cast<std::uint32_t>(surfaceFrame.triangles[meta.base.x + slot].a.w);
				if (source * 3 + 2 < body.indices.size())
					bodyFaces[meta.base.x + slot] = { vertexBase + body.indices[source * 3], vertexBase + body.indices[source * 3 + 1], vertexBase + body.indices[source * 3 + 2], 0u };
			}
		}
		if (a_scene.bodyBones && !bodyVertices.empty() && !bodyBones.empty() && !bodyFaces.empty()) {
			bind(15, bodyVertices);
			bind(16, bodyBones);
			bind(17, bodyFaces);
		}
		std::array<ComPtr<ID3D11ShaderResourceView>, 22> sourceViews;
		std::array<ID3D11ShaderResourceView*, 22> sources{};
		for (std::size_t slot = 0; slot < sources.size(); ++slot) {
			if (!sourceBuffers[slot])
				continue;
			sourceViews[slot] = CreateSrv(device, sourceBuffers[slot].Get(), sourceCounts[slot]);
			sources[slot] = sourceViews[slot].Get();
		}

		struct Constants
		{
			std::uint32_t boneCount, sphereCount, clothVertexCount, clothTriangleCount;
			std::uint32_t worldNodeCount;
			float worldPenetration;
			std::uint32_t padding[2];
		};
		const Constants constants{ static_cast<std::uint32_t>(boneCount), static_cast<std::uint32_t>(sphereList.size()),
			static_cast<std::uint32_t>(collision.clothVertices.size()), static_cast<std::uint32_t>(collision.clothTriangles.size()),
			static_cast<std::uint32_t>(worldPool.nodes.size()), kWorldPenetration };
		D3D11_BUFFER_DESC constantsDesc{};
		constantsDesc.ByteWidth = sizeof(Constants);
		constantsDesc.Usage = D3D11_USAGE_IMMUTABLE;
		constantsDesc.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
		D3D11_SUBRESOURCE_DATA constantsData{};
		constantsData.pSysMem = &constants;
		ComPtr<ID3D11Buffer> constantBuffer;
		REQUIRE(device->CreateBuffer(&constantsDesc, &constantsData, constantBuffer.GetAddressOf()) == S_OK);

		context->CSSetConstantBuffers(0, 1, constantBuffer.GetAddressOf());
		context->CSSetShaderResources(0, static_cast<UINT>(sources.size()), sources.data());
		context->CSSetUnorderedAccessViews(0, static_cast<UINT>(targets.size()), targets.data(), nullptr);
		context->CSSetShader(kernels.cull.Get(), nullptr, 0);
		context->Dispatch(GroupCount(boneCount), 1, 1);
		if (cloth) {
			context->CSSetShader(kernels.clothVertices.Get(), nullptr, 0);
			context->Dispatch(GroupCount(collision.clothVertices.size()), 1, 1);
			context->CSSetShader(kernels.clothTriangles.Get(), nullptr, 0);
			context->Dispatch(GroupCount(collision.clothTriangles.size()), 1, 1);
			context->CSSetShader(kernels.clothFold.Get(), nullptr, 0);
			context->Dispatch(GroupCount(clothFoldChunks), 1, 1);
		}
		context->CSSetShader(kernels.spheres.Get(), nullptr, 0);
		context->Dispatch(GroupCount(sphereList.size()), 1, 1);
		context->CSSetShader(kernels.reduce.Get(), nullptr, 0);
		context->Dispatch(GroupCount(boneCount), 1, 1);

		std::array<ID3D11UnorderedAccessView*, 8> noTargets{};
		std::array<ID3D11ShaderResourceView*, 22> noSources{};
		context->CSSetUnorderedAccessViews(0, static_cast<UINT>(noTargets.size()), noTargets.data(), nullptr);
		context->CSSetShaderResources(0, static_cast<UINT>(noSources.size()), noSources.data());
		context->CSSetShader(nullptr, nullptr, 0);
		std::vector<GpuRig::BoneContact> merged = ReadBack<GpuRig::BoneContact>(device, context, targetBuffers[3].Get(), boneCount * kContactLanes);
		if (a_cull)
			*a_cull = ReadBack<std::uint32_t>(device, context, targetBuffers[6].Get(), boneCount * 4);
		return merged;
	}
}
