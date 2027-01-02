#include "engine/ClothClaims.h"

#include "Features/SmpPhysics.h"
#include "Utils/ActorUtils.h"
#include "Utils/D3D.h"
#include "Utils/StringUtils.h"
#include "d3d/ContextLock.h"
#include "engine/CardSkinBuild.h"
#include "engine/ClothDraw.h"
#include "engine/GpuSkinning.h"
#include "smp/CardVertices.h"
#include "smp/ClothContacts.h"
#include "smp/ClothMeshBuild.h"
#include "smp/ClothNormals.h"
#include "smp/GpuViews.h"
#include "smp/SkinPalette.h"
#include "smp/SkinVertexEdit.h"

#include "RE/B/BSGeometry.h"
#include "RE/N/NiSkinData.h"
#include "RE/N/NiSkinInstance.h"
#include "RE/N/NiSkinPartition.h"
#include "RE/V/VertexDesc.h"

#include "RE/A/Actor.h"
#include "RE/T/TESForm.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <exception>
#include <format>
#include <memory>
#include <string>
#include <utility>

namespace SmpPhysics
{
	namespace
	{
		constexpr float kMinClothDelta = 1.0f / 240.0f;
		constexpr float kMaxClothDelta = 1.0f / 20.0f;
		constexpr float kClothPinTickLength = 2.0f;
		constexpr std::uint32_t kSideCheckWindowFrames = 600;
		constexpr std::uint32_t kSideCheckPeriodFrames = 30;
		constexpr std::uint32_t kSideFlippedChecksToLog = 2;
		constexpr const char* kClothDispatchFailure = "the cloth dispatch failed";
		constexpr const char* kDrawingOffReason = "drawing is turned off";
		constexpr const char* kDrawingPendingReason = "waiting for the first vertex output pass";
		constexpr const char* kDrawingIdleReason = "its claim is not simulated this frame";

		Vec3 ParticlePosition(const ClothGpu::Particle& a_particle) noexcept
		{
			return { a_particle.position[0], a_particle.position[1], a_particle.position[2] };
		}

		/** @brief The partition of a mesh that has only one, or null. */
		const RE::NiSkinPartition::Partition* OnlyPartition(const RE::NiSkinInstance* a_skin)
		{
			const RE::NiSkinPartition* set = a_skin ? a_skin->skinPartition.get() : nullptr;
			return set && set->numPartitions == 1 && !set->partitions.empty() ? &set->partitions[0] : nullptr;
		}

		std::uint64_t VertexDescBits(const RE::BSGraphics::VertexDesc& a_desc) noexcept
		{
			std::uint64_t bits = 0;
			std::memcpy(&bits, &a_desc, sizeof(bits));
			return bits;
		}

		bool UsableClothVertexDesc(std::uint64_t a_desc) noexcept
		{
			return VertexStride(a_desc) != 0 && VertexAttributeOffset(a_desc, VertexAttribute::Position) != SIZE_MAX &&
			       VertexAttributeOffset(a_desc, VertexAttribute::Skinning) != SIZE_MAX;
		}
	}

	void ClothClaims::SetMode(ClothMode a_mode)
	{
		if (mode == a_mode)
			return;
		mode = a_mode;
		Reset();
	}

	void ClothClaims::SetOverrides(std::vector<std::string> a_overrides)
	{
		if (overrides == a_overrides)
			return;
		overrides = std::move(a_overrides);
		Reset();
	}

	bool ClothClaims::Available() const
	{
		return solver.Available();
	}

	const std::string& ClothClaims::UnavailableReason() const
	{
		return solver.UnavailableReason();
	}

	std::vector<Transform> ClothClaims::BoneWorlds(const std::vector<RE::NiPointer<RE::NiAVObject>>& a_bones)
	{
		std::vector<Transform> worlds;
		worlds.reserve(a_bones.size());
		for (const RE::NiPointer<RE::NiAVObject>& bone : a_bones)
			worlds.push_back(bone ? ToSolverTransform(bone->world) : Transform{});
		return worlds;
	}

	void ClothClaims::MarkUnhealthy(Instance& a_instance, const std::string& a_reason)
	{
		if (!a_instance.healthy)
			return;
		UnbindDraw(a_instance);
		a_instance.healthy = false;
		a_instance.reason = a_reason;
		if (!a_instance.logged) {
			a_instance.logged = true;
			logger::warn("{} cloth '{}' on actor {:08X}: {}", kLogPrefix, a_instance.shape, a_instance.actor, a_reason);
		}
	}

	void ClothClaims::UnbindDraw(Instance& a_instance)
	{
		if (a_instance.drawBound && a_instance.drawGeometry)
			ClothDraw::Unbind(a_instance.drawGeometry.get());
		a_instance.drawBound = false;
	}

	void ClothClaims::FailDraw(Instance& a_instance, std::string a_reason)
	{
		UnbindDraw(a_instance);
		a_instance.drawFailed = true;
		a_instance.drawReason = std::move(a_reason);
		logger::warn("{} cloth '{}' on actor {:08X} is drawn by the bone cloth: {}", kLogPrefix, a_instance.shape, a_instance.actor, a_instance.drawReason);
	}

	bool ClothClaims::BindDraw(Instance& a_instance, std::string& a_reason)
	{
		const RE::BSGeometry* geometry = a_instance.drawGeometry.get();
		if (!geometry || !a_instance.drawTarget) {
			a_reason = "the cloth draw has no geometry or target";
			return false;
		}
		const RE::NiSkinInstance* skin = geometry->GetGeometryRuntimeData().skinInstance.get();
		const RE::NiSkinPartition::Partition* partition = OnlyPartition(skin);
		const RE::BSGraphics::TriShape* original = partition ? partition->buffData : nullptr;
		if (!original) {
			a_reason = "the cloth partition has no vertex buffer data";
			return false;
		}
		return ClothDraw::Bind(geometry, *original, a_instance.drawTarget->Buffer(), a_reason);
	}

	void ClothClaims::SetupDraw(Instance& a_instance, RE::NiAVObject* a_geometry, const RE::NiSkinInstance* a_skin, const ClothPlan& a_plan, const ClothBuild& a_build)
	{
		const auto decline = [&](std::string a_reason) {
			a_instance.drawBound = false;
			a_instance.drawFailed = true;
			a_instance.drawReason = std::move(a_reason);
			logger::info("{} cloth '{}' on actor {:08X} is drawn by the bone cloth: {}", kLogPrefix, a_instance.shape, a_instance.actor, a_instance.drawReason);
		};
		RE::BSGeometry* geometry = a_geometry ? a_geometry->AsGeometry() : nullptr;
		if (!geometry) {
			decline("the cloth geometry is not a BSGeometry");
			return;
		}
		if (geometry->GetGeometryRuntimeData().skinInstance.get() != a_skin) {
			decline("the cloth geometry's skin instance does not match its skin");
			return;
		}
		const RE::NiSkinPartition::Partition* partition = OnlyPartition(a_skin);
		if (!partition) {
			decline("the cloth mesh is not one skin partition");
			return;
		}
		const RE::NiSkinPartition::Partition& part = *partition;
		const RE::BSGraphics::TriShape* original = part.buffData;
		if (!original || !original->vertexBuffer || !original->rawVertexData) {
			decline("the cloth partition has no vertex buffer or CPU copy of its vertices");
			return;
		}
		if (static_cast<std::size_t>(part.vertices) != a_build.vertexToParticle.size()) {
			decline(std::format("the cloth partition's {} vertices do not match the mesh's {}", part.vertices, a_build.vertexToParticle.size()));
			return;
		}
		std::uint64_t desc = VertexDescBits(part.vertexDesc);
		if (!UsableClothVertexDesc(desc))
			desc = VertexDescBits(original->vertexDesc);
		if (!UsableClothVertexDesc(desc)) {
			decline("the cloth vertex layout has no position or skinning attribute");
			return;
		}
		const std::uint32_t stride = VertexStride(desc);
		const std::size_t positionOffset = VertexAttributeOffset(desc, VertexAttribute::Position);
		if (positionOffset + 12 > stride) {
			decline("the cloth vertex position lies past its stride");
			return;
		}
		if (!part.bones || part.numBones == 0) {
			decline("the cloth partition has no bones");
			return;
		}
		std::vector<float> weightBySkinBone(a_instance.skin.bones.size(), 0.0f);
		for (const SkinnedVertex& vertex : a_instance.skin.vertices) {
			for (std::size_t slot = 0; slot < Util::kSkinInfluences; ++slot) {
				const int bone = vertex.bone[slot];
				const float weight = vertex.weight[slot];
				if (bone < 0 || static_cast<std::size_t>(bone) >= weightBySkinBone.size() || !(weight > 0.0f))
					continue;
				weightBySkinBone[static_cast<std::size_t>(bone)] += weight;
			}
		}
		const std::vector<std::string>& pins = a_plan.mesh.pinBones;
		const auto isPin = [&pins](std::string_view a_name) {
			const std::string_view trimmed = Util::TrimAscii(a_name);
			return std::ranges::any_of(pins, [trimmed](const std::string& a_pin) { return Util::IEquals(trimmed, Util::TrimAscii(a_pin)); });
		};
		std::uint32_t drawBone = 0;
		std::uint32_t drawLocal = 0;
		float bestWeight = -1.0f;
		for (std::size_t local = 0; local < part.numBones; ++local) {
			const std::uint16_t bone = part.bones[local];
			if (bone >= a_instance.skin.bones.size() || !isPin(a_instance.skin.bones[bone].name))
				continue;
			if (weightBySkinBone[bone] > bestWeight) {
				bestWeight = weightBySkinBone[bone];
				drawBone = bone;
				drawLocal = static_cast<std::uint32_t>(local);
			}
		}
		if (bestWeight < 0.0f) {
			decline("no pin bone of the cloth partition carries vertex weight");
			return;
		}
		if (drawLocal > 0xFFu) {
			decline("the cloth draw bone is past the 8-bit palette range");
			return;
		}
		const std::size_t vertexCount = part.vertices;
		std::vector<std::uint8_t> bytes(vertexCount * stride);
		std::memcpy(bytes.data(), original->rawVertexData, bytes.size());
		if (!BindVerticesToBone(bytes.data(), bytes.size(), vertexCount, desc, static_cast<std::uint8_t>(drawLocal))) {
			decline("the cloth vertex layout cannot bind every vertex to the draw bone");
			return;
		}
		std::string reason;
		ClothVertexOutput::FrameInput frameInput;
		frameInput.triangles = &a_instance.skin.triangles;
		frameInput.vertexDesc = desc;
		std::vector<ClothFrameVertex> restFrames;
		ClothFrameLayout frameLayout;
		std::string frameLayoutReason;
		if (a_instance.skin.vertices.size() == vertexCount && ReadClothFrameLayout(desc, frameLayout, frameLayoutReason)) {
			restFrames = ReadClothRestFrames(bytes.data(), bytes.size(), vertexCount, frameLayout);
			if (restFrames.size() == vertexCount)
				frameInput.vertices = &restFrames;
		}
		std::unique_ptr<ClothVertexOutput::Target> target = vertexOutput.CreateTarget(bytes, stride, static_cast<std::uint32_t>(positionOffset), a_build.vertexToParticle, reason, &frameInput);
		if (!target) {
			decline(reason);
			return;
		}
		a_instance.drawGeometry.reset(geometry);
		a_instance.drawSkinData = a_skin->skinData;
		a_instance.drawBone = drawBone;
		a_instance.drawTarget = std::move(target);
		a_instance.framesReason = a_instance.drawTarget->FramesReason();
		a_instance.drawReason = drawEnabled ? kDrawingPendingReason : kDrawingOffReason;
	}

	void ClothClaims::Prepare(const ClothClaimInputs& a_inputs)
	{
		try {
			ClaimRecord& record = claimRecords[a_inputs.token];
			record.params.wind = a_inputs.wind;
			record.params.windTime = a_inputs.windTime;
			record.params.windFactor = a_inputs.windFactor;
			record.params.gravityScale = a_inputs.gravityScale;
			record.params.dampingScale = a_inputs.dampingScale;
			record.active = a_inputs.active;
			record.settled = a_inputs.settled;
			record.restart = a_inputs.restart;
			record.treeSlot = a_inputs.treeSlot;
			record.hands = a_inputs.hands;
			record.surfaces = a_inputs.surfaces;
			record.driverWorld = a_inputs.driverWorld;
			if (record.prepared || !a_inputs.active)
				return;
			record.prepared = true;
			if (!a_inputs.rig || !a_inputs.skins || !a_inputs.geometries)
				return;
			const std::size_t count = a_inputs.geometries->size();
			if (count == 0)
				return;
			std::vector<std::string> geometryNames(count);
			std::vector<std::vector<std::string>> skinBoneNames(count);
			for (std::size_t index = 0; index < count; ++index) {
				const RE::NiAVObject* geometry = (*a_inputs.geometries)[index].get();
				geometryNames[index] = geometry ? geometry->name.c_str() : std::string{};
				if (index >= a_inputs.skins->size())
					continue;
				const RE::NiSkinInstance* skin = (*a_inputs.skins)[index].get();
				if (!skin || !skin->bones || !skin->skinData)
					continue;
				const std::uint32_t boneCount = skin->skinData->GetBoneCount();
				std::vector<std::string>& names = skinBoneNames[index];
				names.reserve(boneCount);
				for (std::uint32_t bone = 0; bone < boneCount; ++bone) {
					const RE::NiAVObject* node = skin->bones[bone];
					names.emplace_back(node ? OriginalBoneName(node->name.c_str()) : std::string_view{});
				}
			}
			const std::vector<ClothPlan> plans = PlanClothMeshes(mode, *a_inputs.rig, geometryNames, skinBoneNames, overrides, a_inputs.cloak);
			for (const ClothPlan& plan : plans)
				BuildInstance(a_inputs, plan, geometryNames[plan.geometry]);
		} catch (const std::exception& error) {
			logger::warn("{} cloth preparation failed: {}", kLogPrefix, error.what());
		}
	}

	void ClothClaims::BuildInstance(const ClothClaimInputs& a_inputs, const ClothPlan& a_plan, const std::string& a_shape)
	{
		const auto fail = [&](const std::string& a_reason) {
			Instance failed;
			failed.claimToken = a_inputs.token;
			failed.actor = a_inputs.actorFormID;
			failed.shape = a_shape;
			MarkUnhealthy(failed, a_reason);
			instances.push_back(std::move(failed));
		};
		if (!a_inputs.geometries || !a_inputs.skins || a_plan.geometry >= a_inputs.geometries->size() || a_plan.geometry >= a_inputs.skins->size()) {
			fail("the cloth geometry or skin is missing");
			return;
		}
		RE::NiAVObject* geometry = (*a_inputs.geometries)[a_plan.geometry].get();
		RE::NiSkinInstance* skin = (*a_inputs.skins)[a_plan.geometry].get();
		if (!geometry) {
			fail("the cloth geometry is missing");
			return;
		}
		if (!skin || !skin->skinData || !skin->bones) {
			fail("the cloth mesh is not skinned");
			return;
		}
		std::vector<SkinnedVertex> vertices;
		std::string reason;
		if (!ReadCardVertices(geometry, vertices, reason)) {
			fail(reason);
			return;
		}
		std::vector<std::uint16_t> indices;
		if (!ReadCardTriangles(geometry, indices, reason)) {
			fail(reason);
			return;
		}
		const RE::NiSkinPartition::Partition* partition = OnlyPartition(skin);
		if (!partition) {
			fail("the cloth mesh is not one skin partition");
			return;
		}
		const RE::NiSkinPartition::Partition& palette = *partition;
		for (SkinnedVertex& vertex : vertices) {
			for (int& bone : vertex.bone)
				bone = bone >= 0 && palette.bones && static_cast<std::size_t>(bone) < palette.numBones ? static_cast<int>(palette.bones[bone]) : -1;
		}
		ClothSkin clothSkin;
		clothSkin.bones = MakeClothSkinBones(*skin);
		clothSkin.vertices = std::move(vertices);
		clothSkin.triangles = ClothTrianglesFromIndices(indices);

		std::vector<RE::NiPointer<RE::NiAVObject>> bones;
		const std::uint32_t boneCount = skin->skinData->GetBoneCount();
		bones.reserve(boneCount);
		for (std::uint32_t bone = 0; bone < boneCount; ++bone) {
			if (skin->bones[bone])
				bones.emplace_back(skin->bones[bone]);
			else
				bones.emplace_back();
		}

		const std::vector<Transform> worlds = BoneWorlds(bones);
		const ClothSourceMesh source = MakeClothSource(clothSkin, worlds, a_plan.mesh.pinBones);
		ClothBuildSettings settings;
		settings.bend = a_plan.mesh.bend;
		settings.stretchLimit = a_plan.mesh.stretchLimit;
		settings.wind = a_plan.mesh.wind;
		settings.pinBand = kClothPinBand;
		ClothBuild build = BuildClothSolverMesh(source, settings);
		if (!build.ok) {
			fail(build.reason);
			return;
		}
		if (build.mesh.particles.size() > kMaxClothParticles) {
			fail("the cloth mesh has more than kMaxClothParticles particles");
			return;
		}
		if (a_inputs.restColliders && a_inputs.driverWorld)
			ApplyClothRestExemptions(build.mesh, *a_inputs.restColliders, *a_inputs.driverWorld, a_plan.mesh.thickness);
		const std::vector<ClothPinBinding> bindings = ClothPinBindings(build, source.pinWeight, settings.pinThreshold);
		std::vector<std::string> skinBoneNames;
		skinBoneNames.reserve(clothSkin.bones.size());
		for (const ClothSkinBone& bone : clothSkin.bones)
			skinBoneNames.push_back(bone.name);
		const ClothBodyParams body = MakeClothBodyParams(*a_inputs.rig, skinBoneNames, ClothSkinArea(clothSkin), static_cast<std::uint32_t>(build.mesh.particles.size()));
		const std::uint64_t id = ++nextInstanceId;
		if (!solver.AddClaim(id, build.mesh, reason)) {
			fail(reason);
			return;
		}
		Instance instance;
		instance.id = id;
		instance.facing = BindClothFacing(build, clothSkin, bindings);
		instance.claimToken = a_inputs.token;
		instance.actor = a_inputs.actorFormID;
		instance.shape = a_shape;
		instance.mesh = a_plan.mesh;
		instance.body = body;
		instance.skin = std::move(clothSkin);
		instance.bones = std::move(bones);
		instance.bindings = bindings;
		instance.edges = build.mesh.edges;
		instance.particleVertices = ClothParticleVertices(build);
		for (std::size_t particle = 0; particle < instance.particleVertices.size(); ++particle) {
			if (build.mesh.particles[particle].inverseMass > 0.0f)
				instance.freeVertices.push_back(instance.particleVertices[particle]);
		}
		instance.particles = build.mesh.particles.size();
		instance.tethers = build.mesh.tethers.size();
		try {
			SetupDraw(instance, geometry, skin, a_plan, build);
		} catch (const std::exception& error) {
			instance.drawBound = false;
			instance.drawFailed = true;
			instance.drawTarget.reset();
			instance.drawGeometry.reset();
			instance.drawSkinData.reset();
			instance.drawReason = std::format("the cloth draw could not be prepared: {}", error.what());
			logger::info("{} cloth '{}' on actor {:08X} is drawn by the bone cloth: {}", kLogPrefix, instance.shape, instance.actor, instance.drawReason);
		}
		instances.push_back(std::move(instance));
	}

	void ClothClaims::SetDrawEnabled(bool a_enabled)
	{
		if (drawEnabled == a_enabled)
			return;
		drawEnabled = a_enabled;
		try {
			if (!a_enabled) {
				ClothDraw::UnbindAll();
				for (Instance& instance : instances) {
					if (!instance.drawTarget || instance.drawFailed)
						continue;
					instance.drawBound = false;
					instance.drawReason = kDrawingOffReason;
				}
				return;
			}
			for (Instance& instance : instances) {
				if (instance.healthy && instance.drawTarget && !instance.drawFailed)
					instance.drawReason = kDrawingPendingReason;
			}
		} catch (const std::exception& error) {
			logger::warn("{} cloth drawing toggle failed: {}", kLogPrefix, error.what());
		}
	}

	void ClothClaims::Remove(std::uint64_t a_token)
	{
		try {
			for (Instance& instance : instances) {
				if (instance.claimToken != a_token)
					continue;
				UnbindDraw(instance);
				if (instance.id != 0)
					solver.RemoveClaim(instance.id);
			}
			std::erase_if(instances, [a_token](const Instance& a_instance) { return a_instance.claimToken == a_token; });
			claimRecords.erase(a_token);
		} catch (const std::exception& error) {
			logger::warn("{} cloth removal failed: {}", kLogPrefix, error.what());
		}
	}

	void ClothClaims::InvalidateShaders()
	{
		solver.InvalidateShaders();
		vertexOutput.InvalidateShaders();
	}

	void ClothClaims::Reset()
	{
		try {
			for (Instance& instance : instances) {
				UnbindDraw(instance);
				if (instance.id != 0)
					solver.RemoveClaim(instance.id);
			}
			instances.clear();
			claimRecords.clear();
		} catch (const std::exception& error) {
			logger::warn("{} cloth reset failed: {}", kLogPrefix, error.what());
		}
	}

	void ClothClaims::Step(float a_deltaTime, const ContactViews& a_contacts)
	{
		StepInstances(a_deltaTime, a_contacts);
		for (auto& [token, record] : claimRecords) {
			record.surfaces = nullptr;
			record.driverWorld = nullptr;
		}
	}

	void ClothClaims::StepInstances(float a_deltaTime, const ContactViews& a_contacts)
	{
		try {
			ClothDraw::Tick();
			if (!std::isfinite(a_deltaTime))
				return;
			const float delta = std::clamp(a_deltaTime, kMinClothDelta, kMaxClothDelta);
			std::vector<ClothGpuSolver::FrameClaim> frames;
			frames.reserve(instances.size());
			for (Instance& instance : instances) {
				if (!instance.healthy || instance.id == 0)
					continue;
				const auto record = claimRecords.find(instance.claimToken);
				instance.stepped = record != claimRecords.end() && record->second.active;
				if (!instance.stepped) {
					instance.spine = {};
					if (record != claimRecords.end() && record->second.settled) {
						instance.grounded = false;
						continue;
					}
					instance.restart = true;
					if (instance.drawBound)
						instance.drawReason = kDrawingIdleReason;
					UnbindDraw(instance);
					continue;
				}
				if (record->second.restart)
					instance.restart = true;
				if (instance.restart) {
					instance.grounded = false;
					instance.spine = {};
				}
				const std::vector<Transform> worlds = BoneWorlds(instance.bones);
				instance.framePins = ClothPinTargets(instance.bindings, instance.skin, worlds);
				CarryGrips(instance, record->second.hands);
				instance.lastDelta = delta;
				++instance.age;
				instance.checkSide = !instance.flipLogged && instance.age <= kSideCheckWindowFrames && instance.age % kSideCheckPeriodFrames == instance.id % kSideCheckPeriodFrames;
				ClothGpuSolver::FrameClaim frame;
				frame.token = instance.id;
				frame.settings = MakeClothFrameSettings(record->second.params, instance.body);
				auto* actor = RE::TESForm::LookupByID<RE::Actor>(instance.actor);
				// A seat's arms keep a cape from turning back, so it would be driven against them without end.
				if (instance.frameSwings.empty() && !(actor && Util::IsSeated(*actor)))
					frame.settings.facing = PoseClothFacing(instance.facing, instance.skin, worlds);
				const Vec3 spine = frame.settings.facing.spine;
				if (Length(frame.settings.facing.rest) > 0.0f && Length(instance.spine) > 0.0f && Length(spine - instance.spine) < kClothPinTeleportDistance && delta > 0.0f)
					frame.settings.facing.velocity = (spine - instance.spine) / delta;
				instance.spine = spine;
				if (actor) {
					if (const RE::NiAVObject* root = actor->Get3D(false)) {
						const bool grounded = !actor->IsInMidair();
						const float height = root->world.translate.z;
						const float pinHeight = ClothPinMean(instance.framePins).z;
						frame.settings.lift.z = ClothRideLift(height - instance.rootHeight, pinHeight - instance.pinHeight, grounded && instance.grounded);
						instance.rootHeight = height;
						instance.pinHeight = pinHeight;
						instance.grounded = grounded;
					}
				}
				frame.settings.substeps = ClothSubsteps(delta);
				frame.deltaTime = delta;
				frame.pins = &instance.framePins;
				frame.swings = &instance.frameSwings;
				frame.particleRadius = instance.mesh.thickness;
				frame.treeSlot = record->second.treeSlot;
				frames.push_back(frame);
			}
			if (frames.empty())
				return;
			const ContextLock::Guard guard;
			if (!guard.Admitted())
				return;
			for (Instance& instance : instances) {
				if (instance.healthy && instance.stepped && instance.restart)
					RestartParticles(instance);
			}
			if (!solver.Dispatch(frames, a_contacts)) {
				for (Instance& instance : instances) {
					if (instance.healthy && instance.id != 0)
						MarkUnhealthy(instance, kClothDispatchFailure);
				}
				return;
			}
			for (Instance& instance : instances) {
				if (instance.healthy && instance.stepped && instance.id != 0)
					TakeGrips(instance, claimRecords[instance.claimToken].hands);
				if (instance.sideRead.pending && instance.healthy)
					FinishSideCheck(instance);
				if (instance.checkSide && instance.healthy && instance.id != 0) {
					instance.checkSide = false;
					BeginSideCheck(instance);
				}
				if (instance.sampleRequested && instance.healthy && instance.id != 0) {
					instance.sampleRequested = false;
					SampleParticles(instance);
				}
			}
			if (!drawEnabled)
				return;
			for (Instance& instance : instances) {
				if (!instance.healthy || !instance.stepped || instance.drawFailed || !instance.drawTarget || !instance.drawGeometry || !instance.drawSkinData)
					continue;
				const RE::NiAVObject* bone = instance.drawBone < instance.bones.size() ? instance.bones[instance.drawBone].get() : nullptr;
				if (!bone) {
					FailDraw(instance, "the cloth draw bone is missing");
					continue;
				}
				const SkinRows world = ExpectedSkinRows(bone->world, instance.drawSkinData->GetBoneDataSkinToBone(instance.drawBone));
				SkinRows inverse{};
				if (!InvertSkinRows(world, inverse)) {
					FailDraw(instance, "the cloth draw bone's matrix is singular");
					continue;
				}
				const ClothGpuSolver::ParticleRange range = solver.ParticleView(instance.id);
				if (!vertexOutput.Dispatch(*instance.drawTarget, range.view, range.offset, range.count, inverse)) {
					FailDraw(instance, "the cloth vertex output dispatch failed");
					continue;
				}
				if (instance.framesReason.empty() && !instance.drawTarget->FramesReason().empty())
					instance.framesReason = instance.drawTarget->FramesReason();
				if (instance.framesReason.empty() && !vertexOutput.FramesAvailable())
					instance.framesReason = vertexOutput.FramesUnavailableReason();
				if (instance.drawBound)
					continue;
				std::string reason;
				if (BindDraw(instance, reason)) {
					instance.drawBound = true;
					instance.drawReason.clear();
				} else {
					FailDraw(instance, reason);
				}
			}
		} catch (const std::exception& error) {
			logger::warn("{} cloth step failed: {}", kLogPrefix, error.what());
		}
	}

	void ClothClaims::RestartParticles(Instance& a_instance)
	{
		const std::vector<Vec3> skinned = SkinClothVertices(a_instance.skin, BoneWorlds(a_instance.bones));
		std::vector<Vec3> positions;
		positions.reserve(a_instance.particleVertices.size());
		for (const std::uint32_t vertex : a_instance.particleVertices) {
			if (vertex < skinned.size())
				positions.push_back(skinned[vertex]);
		}
		if (!solver.ResetParticles(a_instance.id, positions))
			return;
		a_instance.restart = false;
		a_instance.sideRead.pending = false;
		a_instance.gripRead.pending = false;
		a_instance.sampleFree.clear();
		a_instance.grips.clear();
		a_instance.frameSwings.clear();
		a_instance.flippedChecks = 0;
	}

	std::size_t ClothClaims::CountCovered(const Instance& a_instance, const std::vector<ClothGpu::Particle>& a_particles) const
	{
		const auto record = claimRecords.find(a_instance.claimToken);
		if (record == claimRecords.end() || !record->second.surfaces || !record->second.driverWorld)
			return 0;
		const ClothFacing facing = PoseClothFacing(a_instance.facing, a_instance.skin, BoneWorlds(a_instance.bones));
		if (!(Length(facing.rest) > 0.0f))
			return 0;
		std::vector<Vec3> points;
		for (const ClothGpu::Particle& particle : a_particles) {
			if (particle.inverseMass > 0.0f)
				points.push_back(ParticlePosition(particle));
		}
		return CountUnderArmor(points, *record->second.surfaces, *record->second.driverWorld, facing.spine);
	}

	void ClothClaims::CarryGrips(Instance& a_instance, const std::vector<ClothHand>& a_hands)
	{
		const auto handOf = [&a_hands](std::uint32_t a_id) { return std::ranges::find(a_hands, a_id, &ClothHand::id); };
		std::erase_if(a_instance.reachingHands, [&](const ClothHand& a_hand) { return handOf(a_hand.id) == a_hands.end(); });
		std::erase_if(a_instance.grips, [&](const ClothGrip& a_grip) { return handOf(a_grip.hand) == a_hands.end(); });
		a_instance.frameSwings.clear();
		for (ClothGrip& grip : a_instance.grips)
			CarryCloth(grip, handOf(grip.hand)->hand, a_instance.frameSwings);
	}

	void ClothClaims::TakeGrips(Instance& a_instance, const std::vector<ClothHand>& a_hands)
	{
		std::vector<ClothGpu::Particle> particles;
		if (a_instance.gripRead.pending && solver.FinishRead(a_instance.gripRead, particles)) {
			std::vector<GrabCandidate> candidates;
			for (std::size_t index = 0; index < particles.size(); ++index) {
				const Vec3 position = ParticlePosition(particles[index]);
				if (particles[index].inverseMass > 0.0f)
					candidates.push_back({ .group = static_cast<std::uint32_t>(index), .bone = static_cast<int>(index), .start = position, .end = position });
			}
			for (const ClothHand& hand : a_instance.reachingHands) {
				const ClothGrip& grip = a_instance.grips.emplace_back(GripCloth(hand, candidates, a_instance.grips));
				const float distance = grip.particles.empty() ? kClothGripReach : Length(hand.hand.TransformPoint(grip.particles.front().anchor) - hand.point);
				logger::info("{} cloth '{}' on actor {:08X}: a hand took {} particle(s) from {:.1f} units off", kLogPrefix, a_instance.shape, a_instance.actor, grip.particles.size(), distance);
			}
		}
		if (a_instance.gripRead.pending)
			return;
		a_instance.reachingHands = a_hands;
		std::erase_if(a_instance.reachingHands, [&](const ClothHand& a_hand) { return std::ranges::find(a_instance.grips, a_hand.id, &ClothGrip::hand) != a_instance.grips.end(); });
		if (!a_instance.reachingHands.empty() && !solver.BeginRead(a_instance.id, a_instance.gripRead))
			a_instance.reachingHands.clear();
	}

	void ClothClaims::BeginSideCheck(Instance& a_instance)
	{
		if (a_instance.sideRead.pending || a_instance.framePins.empty() || a_instance.freeVertices.empty())
			return;
		const Vec3 pinMean = ClothPinMean(a_instance.framePins);
		const std::vector<Vec3> skinned = SkinClothVertices(a_instance.skin, BoneWorlds(a_instance.bones));
		Vec3 expected{};
		std::size_t expectedCount = 0;
		for (const std::uint32_t vertex : a_instance.freeVertices) {
			if (vertex < skinned.size()) {
				expected = expected + skinned[vertex];
				++expectedCount;
			}
		}
		if (expectedCount == 0)
			return;
		if (!solver.BeginRead(a_instance.id, a_instance.sideRead))
			return;
		a_instance.sidePins = pinMean;
		a_instance.sideSkinned = expected * (1.0f / static_cast<float>(expectedCount)) - pinMean;
	}

	void ClothClaims::FinishSideCheck(Instance& a_instance)
	{
		std::vector<ClothGpu::Particle> particles;
		if (!solver.FinishRead(a_instance.sideRead, particles))
			return;
		const Vec3 pinMean = a_instance.sidePins;
		const Vec3 expected = a_instance.sideSkinned;
		Vec3 actual{};
		std::size_t freeCount = 0;
		for (const ClothGpu::Particle& particle : particles) {
			if (particle.inverseMass > 0.0f) {
				actual = actual + ParticlePosition(particle);
				++freeCount;
			}
		}
		if (freeCount == 0)
			return;
		actual = actual * (1.0f / static_cast<float>(freeCount)) - pinMean;
		const float pinTravel = Length(pinMean - a_instance.lastCheckPins);
		a_instance.lastCheckPins = pinMean;
		a_instance.flippedChecks = ClothSideFlipped(actual, expected) ? a_instance.flippedChecks + 1 : 0;
		if (a_instance.flippedChecks >= kSideFlippedChecksToLog) {
			a_instance.flipLogged = true;
			logger::warn("{} cloth '{}' on actor {:08X} hangs on the other side of its pins from its skinned mesh {} frames after it was built: offset from the pins ({:.1f}, {:.1f}), skinned ({:.1f}, {:.1f}), {} free particles, pins moved {:.0f} units since the last check", kLogPrefix, a_instance.shape, a_instance.actor, a_instance.age, actual.x, actual.y, expected.x, expected.y, freeCount, pinTravel);
		}
	}

	void ClothClaims::SampleParticles(Instance& a_instance)
	{
		std::vector<ClothGpu::Particle> particles;
		if (!solver.ReadParticles(a_instance.id, particles)) {
			MarkUnhealthy(a_instance, "the cloth readback failed");
			return;
		}
		const float invDelta = a_instance.lastDelta > 0.0f && std::isfinite(a_instance.lastDelta) ? 1.0f / a_instance.lastDelta : 0.0f;
		std::size_t finiteCount = 0;
		bool nonFinite = false;
		Vec3 minimum{};
		Vec3 maximum{};
		float maxSpeed = 0.0f;
		a_instance.sampleHeldAway = 0.0f;
		a_instance.sampleFree.clear();
		for (const ClothSwing& held : a_instance.frameSwings) {
			if (held.index < particles.size())
				a_instance.sampleHeldAway = std::max(a_instance.sampleHeldAway, Length(ParticlePosition(particles[held.index]) - held.target));
		}
		for (const ClothGpu::Particle& particle : particles) {
			const Vec3 position = ParticlePosition(particle);
			if (!IsFiniteVector(position)) {
				nonFinite = true;
				continue;
			}
			if (finiteCount == 0) {
				minimum = position;
				maximum = position;
			} else {
				minimum.x = std::min(minimum.x, position.x);
				minimum.y = std::min(minimum.y, position.y);
				minimum.z = std::min(minimum.z, position.z);
				maximum.x = std::max(maximum.x, position.x);
				maximum.y = std::max(maximum.y, position.y);
				maximum.z = std::max(maximum.z, position.z);
			}
			++finiteCount;
			if (particle.inverseMass > 0.0f)
				a_instance.sampleFree.push_back(position);
			const Vec3 previous{ particle.previous[0], particle.previous[1], particle.previous[2] };
			if (invDelta > 0.0f && IsFiniteVector(previous)) {
				const Vec3 delta = position - previous;
				if (IsFiniteVector(delta)) {
					const float speed = Length(delta) * invDelta;
					if (std::isfinite(speed))
						maxSpeed = std::max(maxSpeed, speed);
				}
			}
		}
		a_instance.sampleCovered = CountCovered(a_instance, particles);
		a_instance.sampled = finiteCount > 0;
		a_instance.sampleMin = minimum;
		a_instance.sampleMax = maximum;
		a_instance.sampleMaxSpeed = maxSpeed;
		if (nonFinite)
			MarkUnhealthy(a_instance, "a cloth particle is non-finite");
	}

	std::vector<ClothClaims::Status> ClothClaims::GetStatus()
	{
		std::vector<Status> result;
		try {
			result.reserve(instances.size());
			for (Instance& instance : instances) {
				instance.sampleRequested = true;
				Status status;
				status.token = instance.claimToken;
				status.actor = instance.actor;
				status.shape = instance.shape;
				status.particles = instance.particles;
				status.edges = instance.edges.size();
				status.tethers = instance.tethers;
				status.pinned = instance.bindings.size();
				status.healthy = instance.healthy;
				status.reason = instance.reason;
				status.drawing = instance.healthy && instance.drawTarget != nullptr && instance.drawBound && !instance.drawFailed;
				status.drawReason = instance.drawReason;
				status.framesReason = instance.framesReason;
				status.sampled = instance.sampled;
				status.boundsMin = instance.sampleMin;
				status.boundsMax = instance.sampleMax;
				status.maxSpeed = instance.sampleMaxSpeed;
				status.covered = instance.sampleCovered;
				status.held = instance.frameSwings.size();
				status.heldAway = instance.frameSwings.empty() ? 0.0f : instance.sampleHeldAway;
				result.push_back(std::move(status));
			}
		} catch (const std::exception& error) {
			logger::warn("{} cloth status failed: {}", kLogPrefix, error.what());
		}
		return result;
	}

	std::optional<Vec3> ClothClaims::NearestSampled(std::uint64_t a_token, const Vec3& a_point) const
	{
		std::vector<Vec3> nearest;
		for (const Instance& instance : instances) {
			if (instance.claimToken != a_token || !instance.healthy)
				continue;
			if (const std::optional<Vec3> point = NearestPoint(instance.sampleFree, a_point))
				nearest.push_back(*point);
		}
		return NearestPoint(nearest, a_point);
	}

	void ClothClaims::AppendDebugSegments(std::vector<DebugSegment>& a_out, std::size_t a_maxSegments)
	{
		try {
			if (a_out.size() >= a_maxSegments)
				return;
			const ContextLock::Guard guard;
			if (!guard.Admitted())
				return;
			for (Instance& instance : instances) {
				if (!instance.healthy || instance.id == 0)
					continue;
				if (a_out.size() >= a_maxSegments)
					return;
				std::vector<ClothGpu::Particle> particles;
				if (!solver.ReadParticles(instance.id, particles))
					continue;
				for (const ClothEdge& edge : instance.edges) {
					if (a_out.size() >= a_maxSegments)
						return;
					if (edge.a >= particles.size() || edge.b >= particles.size())
						continue;
					const Vec3 start = ParticlePosition(particles[edge.a]);
					const Vec3 end = ParticlePosition(particles[edge.b]);
					if (!IsFiniteVector(start) || !IsFiniteVector(end))
						continue;
					a_out.push_back({ start, end, DebugColor::SolverGpu });
				}
				for (const ClothPinBinding& binding : instance.bindings) {
					if (a_out.size() >= a_maxSegments)
						return;
					if (binding.particle >= particles.size())
						continue;
					const Vec3 point = ParticlePosition(particles[binding.particle]);
					if (!IsFiniteVector(point))
						continue;
					a_out.push_back({ point, { point.x, point.y, point.z + kClothPinTickLength }, DebugColor::Held });
				}
			}
		} catch (const std::exception& error) {
			logger::warn("{} cloth debug lines failed: {}", kLogPrefix, error.what());
		}
	}
}
