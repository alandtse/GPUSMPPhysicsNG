#include "engine/ClothClaims.h"

#include "Features/SmpPhysics.h"
#include "Utils/D3D.h"
#include "d3d/ContextLock.h"
#include "engine/CardSkinBuild.h"
#include "smp/CardVertices.h"
#include "smp/ClothMeshBuild.h"
#include "smp/GpuViews.h"

#include "RE/N/NiSkinData.h"
#include "RE/N/NiSkinInstance.h"

#include <algorithm>
#include <cmath>
#include <exception>
#include <utility>

namespace SmpPhysics
{
	namespace
	{
		constexpr float kMinClothDelta = 1.0f / 240.0f;
		constexpr float kMaxClothDelta = 1.0f / 20.0f;
		constexpr float kClothPinTickLength = 2.0f;
		constexpr const char* kClothDispatchFailure = "the cloth dispatch failed";

		Vec3 ParticlePosition(const ClothGpu::Particle& a_particle) noexcept
		{
			return { a_particle.position[0], a_particle.position[1], a_particle.position[2] };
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
		a_instance.healthy = false;
		a_instance.reason = a_reason;
		if (!a_instance.logged) {
			a_instance.logged = true;
			logger::warn("{} cloth '{}' on actor {:08X}: {}", kLogPrefix, a_instance.shape, a_instance.actor, a_reason);
		}
	}

	void ClothClaims::Prepare(const ClothClaimInputs& a_inputs)
	{
		try {
			ClaimRecord& record = claimRecords[a_inputs.token];
			record.wind = a_inputs.wind;
			record.active = a_inputs.active;
			if (record.prepared)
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
					names.push_back(node ? node->name.c_str() : std::string{});
				}
			}
			const std::vector<ClothPlan> plans = PlanClothMeshes(mode, *a_inputs.rig, geometryNames, skinBoneNames, overrides);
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
		const ClothBuild build = BuildClothSolverMesh(source, settings);
		if (!build.ok) {
			fail(build.reason);
			return;
		}
		if (build.mesh.particles.size() > kMaxClothParticles) {
			fail("the cloth mesh has more than kMaxClothParticles particles");
			return;
		}
		const std::vector<ClothPinBinding> bindings = ClothPinBindings(build, source.pinWeight, settings.pinThreshold);
		const std::uint64_t id = ++nextInstanceId;
		if (!solver.AddClaim(id, build.mesh, reason)) {
			fail(reason);
			return;
		}
		Instance instance;
		instance.id = id;
		instance.claimToken = a_inputs.token;
		instance.actor = a_inputs.actorFormID;
		instance.shape = a_shape;
		instance.mesh = a_plan.mesh;
		instance.skin = std::move(clothSkin);
		instance.bones = std::move(bones);
		instance.bindings = bindings;
		instance.edges = build.mesh.edges;
		instance.particles = build.mesh.particles.size();
		instance.tethers = build.mesh.tethers.size();
		instances.push_back(std::move(instance));
	}

	void ClothClaims::Remove(std::uint64_t a_token)
	{
		try {
			for (const Instance& instance : instances) {
				if (instance.claimToken == a_token && instance.id != 0)
					solver.RemoveClaim(instance.id);
			}
			std::erase_if(instances, [a_token](const Instance& a_instance) { return a_instance.claimToken == a_token; });
			claimRecords.erase(a_token);
		} catch (const std::exception& error) {
			logger::warn("{} cloth removal failed: {}", kLogPrefix, error.what());
		}
	}

	void ClothClaims::Reset()
	{
		try {
			for (const Instance& instance : instances) {
				if (instance.id != 0)
					solver.RemoveClaim(instance.id);
			}
			instances.clear();
			claimRecords.clear();
		} catch (const std::exception& error) {
			logger::warn("{} cloth reset failed: {}", kLogPrefix, error.what());
		}
	}

	void ClothClaims::Step(float a_deltaTime)
	{
		try {
			if (!std::isfinite(a_deltaTime))
				return;
			const float delta = std::clamp(a_deltaTime, kMinClothDelta, kMaxClothDelta);
			std::vector<ClothGpuSolver::FrameClaim> frames;
			frames.reserve(instances.size());
			for (Instance& instance : instances) {
				if (!instance.healthy || instance.id == 0)
					continue;
				const auto record = claimRecords.find(instance.claimToken);
				if (record == claimRecords.end() || !record->second.active)
					continue;
				const std::vector<Transform> worlds = BoneWorlds(instance.bones);
				instance.framePins = ClothPinTargets(instance.bindings, instance.skin, worlds);
				instance.lastDelta = delta;
				ClothGpuSolver::FrameClaim frame;
				frame.token = instance.id;
				frame.settings = MakeClothFrameSettings(record->second.wind, instance.mesh);
				frame.deltaTime = delta;
				frame.pins = &instance.framePins;
				frame.colliders = nullptr;
				frame.drivers = nullptr;
				frame.particleRadius = instance.mesh.thickness;
				frames.push_back(frame);
			}
			if (frames.empty())
				return;
			const ContextLock::Guard guard;
			if (!guard.Admitted())
				return;
			if (!solver.Dispatch(frames)) {
				for (Instance& instance : instances) {
					if (instance.healthy && instance.id != 0)
						MarkUnhealthy(instance, kClothDispatchFailure);
				}
			}
		} catch (const std::exception& error) {
			logger::warn("{} cloth step failed: {}", kLogPrefix, error.what());
		}
	}

	std::vector<ClothClaims::Status> ClothClaims::GetStatus()
	{
		std::vector<Status> result;
		try {
			result.reserve(instances.size());
			const ContextLock::Guard guard;
			const bool admitted = guard.Admitted();
			for (Instance& instance : instances) {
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
				if (instance.healthy && instance.id != 0 && admitted) {
					std::vector<ClothGpu::Particle> particles;
					if (!solver.ReadParticles(instance.id, particles)) {
						MarkUnhealthy(instance, "the cloth readback failed");
						status.healthy = instance.healthy;
						status.reason = instance.reason;
					} else {
						status.particles = particles.size();
						const float invDelta = instance.lastDelta > 0.0f && std::isfinite(instance.lastDelta) ? 1.0f / instance.lastDelta : 0.0f;
						std::size_t finiteCount = 0;
						bool nonFinite = false;
						Vec3 minimum{};
						Vec3 maximum{};
						float maxSpeed = 0.0f;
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
						if (finiteCount > 0) {
							status.boundsMin = minimum;
							status.boundsMax = maximum;
						}
						status.maxSpeed = maxSpeed;
						if (nonFinite) {
							MarkUnhealthy(instance, "a cloth particle is non-finite");
							status.healthy = false;
							status.reason = instance.reason;
						}
					}
				}
				result.push_back(std::move(status));
			}
		} catch (const std::exception& error) {
			logger::warn("{} cloth status failed: {}", kLogPrefix, error.what());
		}
		return result;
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
