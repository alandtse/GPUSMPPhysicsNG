#pragma once

#include "d3d/ClothGpuSolver.h"
#include "d3d/ClothVertexOutput.h"
#include "smp/ClothClaimPlan.h"
#include "smp/ClothGrip.h"
#include "smp/ClothSkin.h"
#include "smp/DebugShapes.h"
#include "smp/SolverCommon.h"

#include <cstdint>
#include <memory>
#include <optional>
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
			float windTime{};
			float windFactor{ 1.0f };
			float gravityScale{ 1.0f };
			float dampingScale{ 1.0f };
			bool active{};
			bool settled{};                                 ///< The claim stopped in its drape: the cloth is not stepped, and stays drawn as it was.
			bool restart{};                                 ///< The bone solver started this claim over, so its cloth does too.
			bool cloak{};                                   ///< The claim is worn in a cloak slot.
			const std::vector<Collider>* restColliders{};   ///< The claim's colliders as authored, for the ones each particle starts inside.
			const std::vector<Transform>* driverWorld{};    ///< This frame's world transform of each driver the colliders name.
			std::uint32_t treeSlot{ GpuRig::kNoTree };      ///< The claim's contact tree this frame, or kNoTree for no contact.
			std::vector<ClothHand> hands;                   ///< The hands that hold the claim this frame.
			const std::vector<SkinnedSurface>* surfaces{};  ///< The claim's worn surfaces, which driverWorld poses. Used until the next Step ends.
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
			std::size_t held{};     ///< Particles in a hand.
			std::size_t covered{};  ///< Free particles under the wearer's armor when the particles were read.
			float heldAway{};       ///< The farthest one of them was from its place in the hand when the particles were read.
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
		void Step(float a_deltaTime, const ContactViews& a_contacts = {});
		[[nodiscard]] std::vector<Status> GetStatus();
		/** @brief The free cloth of a claim nearest to a_point when a status call last had it read back, or nothing for a claim without any. */
		[[nodiscard]] std::optional<Vec3> NearestSampled(std::uint64_t a_token, const Vec3& a_point) const;
		void AppendDebugSegments(std::vector<DebugSegment>& a_out, std::size_t a_maxSegments);

	private:
		struct Instance
		{
			std::uint64_t id{};
			std::uint64_t claimToken{};
			RE::FormID actor{};
			std::string shape;
			RigClothMesh mesh;
			ClothBodyParams body;
			ClothSkin skin;
			std::vector<RE::NiPointer<RE::NiAVObject>> bones;
			std::vector<ClothPinBinding> bindings;
			ClothFacingBinding facing;
			std::vector<ClothEdge> edges;
			std::vector<std::uint32_t> particleVertices;  ///< One vertex per particle, to put it back on the skinned mesh.
			std::vector<std::uint32_t> freeVertices;      ///< One vertex per free particle, to place the skinned mesh against the particles.
			bool stepped{};                               ///< The claim was active this frame; any other cloth is left to the engine's pose.
			bool restart{};                               ///< Its particles are stale, so the next step starts from the skinned mesh.
			std::uint32_t age{};                          ///< Frames this cloth was stepped.
			std::uint32_t flippedChecks{};                ///< Consecutive side checks that found the cloth on the other side of its pins.
			bool checkSide{};                             ///< This frame's step is one the side check reads the particles after.
			bool flipLogged{};
			ClothGpuSolver::ParticleRead sideRead;  ///< The particles the last side check copied, collected by a later step.
			Vec3 sidePins{};                        ///< The pins' mean when sideRead was recorded.
			Vec3 sideSkinned{};                     ///< The skinned free vertices' mean offset from sidePins then.
			Vec3 lastCheckPins{};                   ///< The pins' mean at the previous side check.
			Vec3 spine{};                           ///< ClothFacing::spine at the previous step, or zero without a facing.
			float rootHeight{};                     ///< The skeleton root's height at the previous step.
			float pinHeight{};                      ///< The mean height of the pins then.
			bool grounded{};                        ///< Whether the character stood on something at the previous step.
			std::size_t particles{};
			std::size_t tethers{};
			std::vector<ClothGrip> grips;
			ClothGpuSolver::ParticleRead gripRead;  ///< The particles copied for the hands in reachingHands to take.
			std::vector<ClothHand> reachingHands;   ///< Hands that held the claim when gripRead was recorded and have taken no cloth yet.
			bool healthy{ true };
			std::string reason;
			bool logged{};
			float lastDelta{};
			std::vector<std::pair<std::uint32_t, Vec3>> framePins;
			std::vector<ClothSwing> frameSwings;
			std::unique_ptr<ClothVertexOutput::Target> drawTarget;
			RE::NiPointer<RE::BSGeometry> drawGeometry;
			RE::NiPointer<RE::NiSkinData> drawSkinData;
			std::uint32_t drawBone{};
			bool drawBound{};
			bool drawFailed{};
			std::string drawReason;
			std::string framesReason;
			std::vector<Vec3> sampleFree;  ///< Where the free particles were when they were last read back.
			bool sampleRequested{};        ///< A status call asked for the particles; the next Step reads them back.
			bool sampled{};
			Vec3 sampleMin{}, sampleMax{};
			float sampleMaxSpeed{};
			float sampleHeldAway{};
			std::size_t sampleCovered{};
		};

		struct ClaimRecord
		{
			SolverParams params;
			bool active{};
			bool settled{};
			bool restart{};
			bool prepared{};
			std::uint32_t treeSlot{ GpuRig::kNoTree };
			std::vector<ClothHand> hands;
			const std::vector<SkinnedSurface>* surfaces{};
			const std::vector<Transform>* driverWorld{};
		};

		static std::vector<Transform> BoneWorlds(const std::vector<RE::NiPointer<RE::NiAVObject>>& a_bones);
		void BuildInstance(const ClothClaimInputs& a_inputs, const ClothPlan& a_plan, const std::string& a_shape);
		void StepInstances(float a_deltaTime, const ContactViews& a_contacts);
		void MarkUnhealthy(Instance& a_instance, const std::string& a_reason);
		void RestartParticles(Instance& a_instance);
		void SampleParticles(Instance& a_instance);
		[[nodiscard]] std::size_t CountCovered(const Instance& a_instance, const std::vector<ClothGpu::Particle>& a_particles) const;
		void BeginSideCheck(Instance& a_instance);
		void FinishSideCheck(Instance& a_instance);
		void CarryGrips(Instance& a_instance, const std::vector<ClothHand>& a_hands);
		void TakeGrips(Instance& a_instance, const std::vector<ClothHand>& a_hands);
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
