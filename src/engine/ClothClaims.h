#pragma once

#include "d3d/ClothGpuSolver.h"
#include "d3d/ClothVertexOutput.h"
#include "smp/ClothClaimPlan.h"
#include "smp/ClothSkin.h"
#include "smp/DebugShapes.h"

#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace SmpPhysics
{
	/**
	 * @brief Builds and steps vertex-cloth instances for a claim's opted-in meshes.
	 * @details Cloth feels gravity, wind, its pins and, unless the claim sends none, the colliders and drivers its claim holds.
	 *          Normals and tangents are recomputed from the particles when the mesh's vertex layout supports it.
	 */
	class ClothClaims
	{
	public:
		struct ClothClaimInputs
		{
			std::uint64_t token{};
			RE::FormID actorFormID{};
			const SmpRig* rig{};
			const std::vector<RE::NiPointer<RE::NiSkinInstance>>* skins{};
			const std::vector<RE::NiPointer<RE::NiAVObject>>* geometries{};
			Vec3 wind{};
			bool active{};
			bool cloak{};                                                    ///< The claim is worn in a cloak slot.
			const std::vector<Collider>* restColliders{};                    ///< The claim's colliders as authored, for the ones each particle starts inside.
			const std::vector<GpuRig::ColliderPacked>* colliders{};          ///< The claim's packed colliders, or null for a cloth that touches no body.
			const std::vector<GpuRig::ColliderPacked>* externalColliders{};  ///< This frame's proxies for other bodies, padded to the reserved slots, or null.
			const std::vector<Transform>* driverWorld{};                     ///< This frame's world transform of each driver the colliders name.
		};

		struct Status
		{
			std::uint64_t token{};
			RE::FormID actor{};
			std::string shape;
			std::size_t particles{}, edges{}, tethers{}, pinned{};
			bool healthy{};
			std::string reason;
			bool drawing{};
			std::string drawReason;
			std::string framesReason;
			bool sampled{};  ///< Whether a step has read the particles back; a status call requests the next one, so the first reports false.
			Vec3 boundsMin{}, boundsMax{};
			float maxSpeed{};
		};

		void SetMode(ClothMode a_mode);
		void SetOverrides(std::vector<std::string> a_overrides);
		void SetDrawEnabled(bool a_enabled);
		[[nodiscard]] bool Available() const;
		[[nodiscard]] const std::string& UnavailableReason() const;
		void Prepare(const ClothClaimInputs& a_inputs);
		void Remove(std::uint64_t a_token);
		void Reset();
		void InvalidateShaders();
		void Step(float a_deltaTime);
		[[nodiscard]] std::vector<Status> GetStatus();
		void AppendDebugSegments(std::vector<DebugSegment>& a_out, std::size_t a_maxSegments);

	private:
		struct Instance
		{
			std::uint64_t id{};
			std::uint64_t claimToken{};
			RE::FormID actor{};
			std::string shape;
			RigClothMesh mesh;
			ClothSkin skin;
			std::vector<RE::NiPointer<RE::NiAVObject>> bones;
			std::vector<ClothPinBinding> bindings;
			std::vector<ClothEdge> edges;
			std::size_t particles{};
			std::size_t tethers{};
			bool healthy{ true };
			std::string reason;
			bool logged{};
			float lastDelta{};
			std::vector<std::pair<std::uint32_t, Vec3>> framePins;
			std::unique_ptr<ClothVertexOutput::Target> drawTarget;
			RE::NiPointer<RE::BSGeometry> drawGeometry;
			RE::NiPointer<RE::NiSkinData> drawSkinData;
			std::uint32_t drawBone{};
			bool drawBound{};
			bool drawFailed{};
			std::string drawReason;
			std::string framesReason;
			bool sampleRequested{};  ///< A status call asked for the particles; the next Step reads them back.
			bool sampled{};
			Vec3 sampleMin{}, sampleMax{};
			float sampleMaxSpeed{};
		};

		struct ClaimRecord
		{
			Vec3 wind{};
			bool active{};
			bool prepared{};
			std::vector<GpuRig::ColliderPacked> colliders;
			std::vector<GpuRig::DriverWorld> drivers;
		};

		static std::vector<Transform> BoneWorlds(const std::vector<RE::NiPointer<RE::NiAVObject>>& a_bones);
		void BuildInstance(const ClothClaimInputs& a_inputs, const ClothPlan& a_plan, const std::string& a_shape);
		void MarkUnhealthy(Instance& a_instance, const std::string& a_reason);
		void SampleParticles(Instance& a_instance);
		void SetupDraw(Instance& a_instance, RE::NiAVObject* a_geometry, const RE::NiSkinInstance* a_skin, const ClothPlan& a_plan, const ClothBuild& a_build);
		[[nodiscard]] bool BindDraw(Instance& a_instance, std::string& a_reason);
		void UnbindDraw(Instance& a_instance);
		void FailDraw(Instance& a_instance, std::string a_reason);

		ClothGpuSolver solver;
		ClothVertexOutput vertexOutput;
		bool drawEnabled{ true };
		ClothMode mode{ ClothMode::OptIn };
		std::vector<std::string> overrides;
		std::vector<Instance> instances;
		std::unordered_map<std::uint64_t, ClaimRecord> claimRecords;
		std::uint64_t nextInstanceId{};
	};
}
