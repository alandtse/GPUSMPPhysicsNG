#pragma once

#include "Buffer.h"
#include "ClothGpuSolver.h"
#include "RigidGpuSolver.h"
#include "StepWatch.h"
#include "Utils/LazyShader.h"
#include "smp/GpuRigPacking.h"
#include "smp/Math.h"
#include "smp/SmpRig.h"

#include <BS_thread_pool.hpp>

#include <array>
#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace SmpPhysics
{
	struct GpuSolverConstants;
	struct WorldPool;

	/**
	 * @brief Hosts the GPU hair claims: their shared slot pool, collision contact passes and surface prep, with the rigid-body solver stepping the bodies.
	 *
	 * Every claim owns a range of bone slots in buffers shared by all claims, so a single dispatch
	 * advances every claim. Results are read back through a ring of staging buffers and
	 * arrive one to two frames late, which is why they are returned relative to the tree's kinematic
	 * root: the caller applies the current frame's root transform and the attachment never goes stale.
	 */
	class GpuSolver
	{
	public:
		/** @brief Every compute shader the solver host compiles, rigid solver included, for the startup prewarm. */
		[[nodiscard]] static std::vector<Util::ShaderJob> ShaderJobs();

		static constexpr std::uint32_t kBlockSlots = 256;          ///< Slots per pool block; a claim's bones, colliders and drivers live in its own block range.
		static constexpr std::uint32_t kMaximumClaimSlots = 2048;  ///< Widest claim the shared pool serves; a bigger rig is not simulated.
		static constexpr std::size_t kStagingSlots = 3;
		static constexpr std::uint64_t kMaximumResultAge = 4;  ///< Frames after which an unread result is dropped instead of applied.

		/** @brief One claim's inputs for this frame, the compute solver's per-frame input for the claim. */
		struct FrameClaim
		{
			std::uint64_t token{};
			const std::vector<Transform>* kinematicWorld{};                  ///< One per rig bone; dynamic entries are ignored.
			const std::vector<Transform>* driverWorld{};                     ///< One per collision driver, or null for a claim with none.
			const std::vector<GpuRig::ColliderPacked>* externalColliders{};  ///< This frame's kExternalColliderSlots proxies with claim-local driver slots, or null.
			const std::vector<std::uint32_t>* freshDrivers{};                ///< Claim-local drivers with no earlier pose to blend from this frame, or null.
			bool hasPreviousInput{};                                         ///< False on the first frame and after the caller reset the solver.
			bool resetRequested{};                                           ///< A teleport, so the tree returns to rest before it is stepped.
			float deltaTime{};
			Vec3 wind{};                    ///< The world wind vector, zero for none.
			float windTime{};               ///< The gust clock.
			float windFactor{};             ///< The actor's wind exposure, 0 to 1.
			bool rigidContacts{};           ///< Move the claim's bodies out of the collision proxies every substep.
			const GroundHeights* ground{};  ///< The ground the claim's plane collider stands for, or null for the plane itself.
			std::vector<Grab> grabs;        ///< Points a hand holds, by claim-local rig bone.
		};

		/** @brief One claim's newest completed result: root-relative, one entry per rig bone. */
		struct ClaimResult
		{
			std::uint64_t token{};
			std::uint64_t frame{};
			bool failed{};  ///< A tree stopped being finite and was reset, so the caller resets its own solver too.
			std::vector<Transform> bones{};
		};

		/** @brief What the GPU collision-surface path holds, for status introspection. */
		struct SurfacePrepInfo
		{
			bool active{};             ///< The compute path produces the frame's surfaces; otherwise the CPU path does.
			std::uint32_t surfaces{};  ///< Metas across every claim.
			std::uint32_t vertices{};
			std::uint32_t triangles{};
			std::uint32_t nodes{};
			std::uint32_t refitLevels{};  ///< Refit dispatches a frame issues.
		};

		GpuSolver() = default;
		~GpuSolver();
		GpuSolver(const GpuSolver&) = delete;
		GpuSolver& operator=(const GpuSolver&) = delete;

		/** @brief False once shader compilation or a buffer creation has failed; the caller then leaves every claim at the engine's pose. */
		[[nodiscard]] bool Available() const noexcept { return available; }
		[[nodiscard]] const std::string& UnavailableReason() const noexcept { return unavailableReason; }
		[[nodiscard]] std::size_t ClaimCount() const noexcept { return claims.size(); }
		/** @brief Marks the solver unavailable and logs the reason when the Direct3D device has been removed; true once it has. */
		bool CheckDeviceRemoved();
		/** @brief The collision-surface path's current state and the sizes it was last packed to. */
		[[nodiscard]] SurfacePrepInfo SurfacePrep() const noexcept;
		/** @brief What the contact passes work through each step, summed over every claim, for a performance record. */
		struct ContactWork
		{
			std::uint32_t spheres{};
			std::uint32_t clothVertices{};
			std::uint32_t clothTriangles{};
			std::uint32_t clothBoneEntries{};  ///< Triangle references the per-bone merge reads.
			std::uint32_t worldTriangles{};    ///< World triangles the contact pass can query; zero when the world pool is off.
		};
		[[nodiscard]] ContactWork Work() const noexcept
		{
			return { sphereCount, clothVertexCount, clothTriangleCount, static_cast<std::uint32_t>(clothBoneListShadow.size()), worldTriangleCount };
		}

		/** @brief What CheckSurfacePrep found: the last frame's GPU surface pass against the CPU reference. */
		struct SurfacePrepCheckResult
		{
			bool ran{};            ///< False when the check could not run; reason then says why.
			std::string reason{};  ///< Why the check did not run; empty when it ran.
			std::uint32_t triangles{};
			std::uint32_t nodes{};
			float maxTriangleError{};
			float maxNormalError{};
			std::uint32_t triangleMismatches{};
			float maxNodeError{};
			std::uint32_t nodeMismatches{};
			std::uint32_t topologyMismatches{};
		};

		/**
		 * @brief Asks the next SubmitFrame to copy its surface pass back and compare it with GpuRig::ReferenceSurfacePrep.
		 * @details The readback runs on the thread that issues the frame's GPU work, never on the caller's, because the
		 *          immediate context is not thread safe. Safe to call from any thread.
		 */
		void RequestSurfacePrepCheck() const noexcept { surfacePrepCheckRequested.store(true); }

		/**
		 * @return The newest finished check, which compared a frame's GPU output with the driver poses that frame
		 *         wrote, so it is exact up to float rounding; ran is false with a reason until one has run.
		 */
		[[nodiscard]] SurfacePrepCheckResult LastSurfacePrepCheck() const;

		/**
		 * @brief Packs a rig, reserves slots for it and gives its bodies to the rigid-body solver, which starts them
		 *        from that rest pose on the next SubmitFrame.
		 * @param a_collision The claim's packed collision proxies, empty for a rig that has none.
		 * @param a_surfaces The claim's posed collision meshes; boneDriver indexes the driver list every FrameClaim supplies.
		 * @param a_reason Set to why the claim was refused; a rig the pool or the rigid-body solver cannot hold is not
		 *                 simulated without disabling the backend for the claims that do fit.
		 * @param a_retryable Set when the next frame may try again; the caller must not count such a refusal as final.
		 * @return false, registering nothing, when the backend is unavailable or the rig cannot be packed.
		 */
		[[nodiscard]] bool AddClaim(std::uint64_t a_token, const SmpRig& a_rig, const std::vector<Transform>& a_restWorld,
			const SolverParams& a_params, const GpuRig::CollisionData& a_collision, const std::vector<SkinnedSurface>& a_surfaces,
			const std::vector<float>& a_windAreas, std::string& a_reason, bool& a_retryable);
		void RemoveClaim(std::uint64_t a_token);
		/**
		 * @brief Offers the static world triangles every bone sphere may collide with, or null to stop world contact.
		 * @details The pool is uploaded on the next frame the solver records; a failure warns once and leaves world contact off.
		 */
		void SetWorldPool(std::shared_ptr<const WorldPool> a_pool);
		/** @brief Uploads every claim's inputs and steps them with the rigid-body solver, then copies the output for readback. */
		[[nodiscard]] bool SubmitFrame(const std::vector<FrameClaim>& a_claims);
		/** @return What kept the last SubmitFrame from stepping the claims while the solver stayed available. */
		[[nodiscard]] StepSkip LastSkip() const noexcept { return lastSkip; }
		bool waitForReadback{};  ///< Poll blocks until the pending readbacks are done instead of taking only the finished ones; ignored, and the non-blocking read taken, while a renderer lock is installed.
		void SetFlushAfterSubmit(bool a_flush) noexcept { flushAfterSubmit = a_flush; }
		/** @copydoc RigidGpuSolver::SetStepSettings */
		void SetStepSettings(float a_tick, int a_maxTicks, int a_iterations, float a_erp) noexcept { rigidSolver.SetStepSettings(a_tick, a_maxTicks, a_iterations, a_erp); }
		/** @return True when a newer completed result was read; a_results then holds one entry per live claim. */
		[[nodiscard]] bool Poll(std::vector<ClaimResult>& a_results);
		/** @brief The counter SubmitFrame stamps into a result's frame; read it right after a successful SubmitFrame. */
		[[nodiscard]] std::uint64_t Frame() const noexcept { return frameCounter; }
		/** @brief Drops the cached compute shaders so the next SubmitFrame recompiles them. */
		void InvalidateShaders();
		/** @brief Takes the solver down as a failed buffer creation would, so the fallback to hdtSMP64 can be tested without breaking the GPU. */
		void SimulateFailure() { Fail("simulated GPU solver failure"); }
		/** @brief The rigid-body solver that steps every claim. */
		[[nodiscard]] const RigidGpuSolver& Rigid() const noexcept { return rigidSolver; }
		/** @brief The view over every slot's world pose, which the skinning pass reads; null until the pool exists. The solver's world poses carry no scale. */
		[[nodiscard]] winrt::com_ptr<ID3D11ShaderResourceView> WorldsView() const noexcept { return worldsSrv; }
		/** @return The first slot of a_token's bones, so rig bone i is slot BoneOffset + i; empty for an unknown claim. */
		[[nodiscard]] std::optional<std::uint32_t> BoneOffset(std::uint64_t a_token) const;
		/** @return Whether a_token has been stepped at least once, so its world poses are valid. */
		[[nodiscard]] bool PoseReady(std::uint64_t a_token) const;
		/** @return Whether a_token was packed into the most recent successful SubmitFrame. */
		[[nodiscard]] bool SubmittedThisFrame(std::uint64_t a_token) const;
		/** @return The contact query's views and world constants for the frame just submitted. */
		[[nodiscard]] ContactViews ClothContactViews() const;
		/** @return The tree slot a_token's contact query reads, or kNoTree when the claim has no tree. */
		[[nodiscard]] std::uint32_t ClothTreeSlot(std::uint64_t a_token) const;
		/**
		 * @return For each rig bone of a_token, the slot of the input record of the tree the bone belongs to,
		 *         or kNoTree for a kinematic bone.
		 */
		[[nodiscard]] std::vector<std::uint32_t> BoneTreeSlots(std::uint64_t a_token) const;
		static constexpr std::uint32_t kNoTree = GpuRig::kNoTree;

		/** @brief How many of a claim's bones the last copied contact buffer reported touching a surface, and how deep. */
		struct ContactStat
		{
			std::uint64_t token{};
			std::uint32_t touching{};
			float meanDepth{};
			float maxDepth{};
			std::vector<std::uint32_t> bones;           ///< the rig bone of each entry in contacts; a bone touching several drivers repeats
			std::vector<GpuRig::BoneContact> contacts;  ///< every contact lane with depth, bone after bone; meanDepth and maxDepth are over these
		};
		/** @brief Asks for the contact buffer to be copied after the next dispatch; ContactStats reports it a few frames later. */
		void RequestContactStats() const noexcept { contactStatsRequested = true; }
		[[nodiscard]] std::vector<ContactStat> ContactStats() const;
		/** @brief How the last copied bone cull verdicts split the bones and spheres, copied with the contact buffer. */
		[[nodiscard]] GpuRig::CullSummary CullStats() const;

	private:
		struct Claim
		{
			std::uint64_t token{};
			std::uint32_t boneOffset{};
			std::uint32_t boneCount{};
			std::uint32_t slotSpan{};  ///< Slots the claim was allocated: bones, colliders and drivers.
			std::uint32_t colliderOffset{};
			std::uint32_t driverOffset{};
			std::uint32_t driverCount{};
			std::uint32_t sphereBase{};  ///< where this claim's spheres start in the shared sphere list
			GpuRig::RigData rig;         ///< Every stored range is already shifted into the shared slot space.
			std::vector<SkinnedSurface> surfaces;
			std::vector<int> surfaceDrivers;                        ///< the drivers the surfaces are skinned to
			std::vector<GpuRig::SurfaceFrame> surfaceCache;         ///< one per surface, as last built
			std::vector<TriangleBvh> surfaceBvhs;                   ///< one per surface, refitted whenever its surface is rebuilt
			std::vector<Transform> cachedDrivers;                   ///< the driver list surfaceCache was posed from; empty until built
			bool surfaceTopologyReady{};                            ///< the surfaceBvhs were built from the claim's first supplied drivers
			std::uint32_t surfaceFirst{};                           ///< this claim's first record in the GPU surface metas
			std::uint32_t surfaceCount{};                           ///< how many records the claim added to them
			std::vector<GpuRig::TreeInput> inputs;                  ///< One per tree, refreshed every submitted frame.
			std::vector<GpuRig::ColliderPacked> uploadedExternals;  ///< The external colliders the collider buffer holds for this claim; empty when its slots were rewritten.
			bool steppedDriversValid{};                             ///< The claim's driver slots in steppedDrivers hold its pose from the last frame the solver stepped.
			std::uint64_t firstFrame{};                             ///< The first frame this claim's output is in the output buffer; zero until then.
			std::uint64_t lastSubmittedFrame{};                     ///< The last frame this claim was packed into.
		};

		struct Readback
		{
			winrt::com_ptr<ID3D11Buffer> buffer;
			bool pending{};
			bool hasResult{};
			std::uint64_t serial{};
			std::uint64_t frame{};
			std::vector<ClaimResult> result;
		};

		[[nodiscard]] bool EnsureShaders();

		/** @brief Why the contact shader cannot be driven by this build, or empty when it can. */
		[[nodiscard]] std::string CheckContactContract(const wchar_t* a_path, const std::vector<std::pair<const char*, const char*>>& a_defines);
		/** @brief Creates the shared buffers for a_slots slots, carrying the first a_previousSlots slots of state across; false when a buffer could not be allocated. */
		[[nodiscard]] bool CreateBuffers(std::uint32_t a_slots, std::uint32_t a_previousSlots);
		[[nodiscard]] bool CreateBuffersUnchecked(std::uint32_t a_slots, std::uint32_t a_previousSlots);
		[[nodiscard]] std::optional<std::uint32_t> AllocateSlots(std::uint32_t a_needed);
		void PlanCapacity(std::uint32_t a_slots);
		void ReleaseSlots(std::uint32_t a_offset, std::uint32_t a_count);
		/** @brief Resets a_count merged contacts from a_offset to none, so a bone the contact pass never writes reads as untouched. */
		void ClearContacts(std::uint32_t a_offset, std::uint32_t a_count);
		void UploadStatics();
		/** @brief Uploads the world pool's triangles and nodes when SetWorldPool changed them since the last upload. */
		void UploadWorldPool();
		/** @brief Uploads the cloth triangle lists the statics pass gathered and sizes the two buffers the cloth passes write; with none it only zeroes the counts. */
		void UploadClothStatics(const GpuRig::ClothBase& a_firstChanged);
		void Fail(const char* a_reason);
		bool EnsureSurfacePrepShaders();
		void RebuildSurfacePrep();
		[[nodiscard]] bool CreateSurfacePrepBuffers();
		void DisableSurfacePrep(const char* a_reason);
		void RunSurfacePrepCheck();
		[[nodiscard]] bool SubmitFrameUnchecked(const std::vector<FrameClaim>& a_claims);

		/** @brief What one frame uploads, gathered from the claims before any buffer is written. */
		struct FramePack
		{
			std::vector<GpuRig::TreeInput> treeInputs;
			std::vector<GpuRig::DriverWorld> driverWorlds;
			std::vector<float> ground;                                          ///< The GroundHeights of every claim that has one, back to back.
			std::vector<std::size_t> startedClaims;                             ///< Claims whose first-frame number this frame took.
			std::vector<std::size_t> packedClaims;                              ///< Every claim this frame packed.
			std::vector<std::pair<std::uint32_t, std::uint32_t>> freshDrivers;  ///< Driver slot ranges, as offset and count, of claims with no earlier pose to blend from.
			std::vector<RigidGpuSolver::FrameClaim> rigidClaims;                ///< Claims the rigid-body solver steps this frame.
		};
		void PrepareFrameSurfaces(const std::vector<FrameClaim>& a_claims);
		[[nodiscard]] bool PackFrameClaims(const std::vector<FrameClaim>& a_claims, FramePack& a_pack);
		/** @brief Gives back the first-frame state a pack took, for a frame that failed to upload. */
		void UndoFramePack(const FramePack& a_pack);
		[[nodiscard]] bool UploadFramePack(const FramePack& a_pack);
		void DispatchSurfacePrep();
		/** @brief Records the contact passes, from the bone poses the worlds buffer holds. */
		void DispatchContacts(const GpuSolverConstants& a_values);

		std::vector<Claim> claims;
		std::unordered_map<std::uint64_t, std::size_t> claimIndex;
		RigidGpuSolver rigidSolver;

		std::unique_ptr<Buffer> trees;
		std::unique_ptr<Buffer> spheres;
		std::unique_ptr<Buffer> colliders;
		std::unique_ptr<Buffer> inputs;
		std::unique_ptr<Buffer> drivers;
		std::unique_ptr<Buffer> driverDeltas;  ///< Per driver slot, how its pose changed over the step, which the contact pass turns into the surface's velocity.
		std::unique_ptr<Buffer> boneTrees;     ///< Per bone slot, the tree slot it belongs to, or kNoTree for a kinematic bone.
		std::unique_ptr<Buffer> contacts;      ///< Per bone slot, its merged contact at the start of the substep in flight.
		std::unique_ptr<Buffer> boneCull;      ///< Per bone slot, which surfaces its spheres can reach and whether they are queried this substep.
		std::unique_ptr<Buffer> sphereHits;    ///< Per sphere list entry, its contact at the start of the substep; sized with the list.
		std::unique_ptr<Buffer> sphereList;    ///< Every claim's spheres, rewritten whole whenever the claims change.
		std::uint32_t sphereListCapacity{};
		std::vector<GpuRig::SphereRecord> sphereListShadow;  ///< The sphere list as uploaded, so an added claim appends to it instead of rebuilding it.
		winrt::com_ptr<ID3D11ShaderResourceView> sphereListSrv;
		std::unique_ptr<Buffer> boneCloth;        ///< Per bone slot, its slice of the cloth bone list.
		std::unique_ptr<Buffer> clothVertexList;  ///< The three cloth lists are rewritten whole whenever the claims change, like the sphere list.
		std::unique_ptr<Buffer> clothTriangleList;
		std::unique_ptr<Buffer> clothBoneList;
		std::unique_ptr<Buffer> clothPosed;      ///< Per cloth vertex, its world position this substep.
		std::unique_ptr<Buffer> clothHits;       ///< kClothTriangleHits per cloth triangle, its contacts at the start of the substep.
		std::unique_ptr<Buffer> clothHitCounts;  ///< Per cloth triangle, how many of its hit slots are filled.
		std::unique_ptr<Buffer> clothFolds;      ///< kContactLanes per chunk of the cloth bone list, folded each substep.
		std::vector<GpuRig::SphereRecord> clothVertexShadow;
		std::vector<GpuRig::ClothTriangleRecord> clothTriangleShadow;
		std::vector<GpuRig::ClothBoneEntry> clothBoneListShadow;
		winrt::com_ptr<ID3D11ShaderResourceView> boneClothSrv;
		winrt::com_ptr<ID3D11ShaderResourceView> clothVertexListSrv;
		winrt::com_ptr<ID3D11ShaderResourceView> clothTriangleListSrv;
		winrt::com_ptr<ID3D11ShaderResourceView> clothBoneListSrv;
		winrt::com_ptr<ID3D11UnorderedAccessView> clothPosedUav;
		winrt::com_ptr<ID3D11UnorderedAccessView> clothHitsUav;
		winrt::com_ptr<ID3D11UnorderedAccessView> clothHitCountsUav;
		winrt::com_ptr<ID3D11UnorderedAccessView> clothFoldsUav;
		std::uint32_t clothFoldCapacity{};
		std::uint32_t clothVertexCapacity{};
		std::uint32_t clothTriangleCapacity{};
		std::uint32_t clothBoneListCapacity{};
		std::uint32_t clothPosedCapacity{};
		std::uint32_t clothHitCapacity{};
		std::uint32_t clothVertexCount{};      ///< Entries in the cloth vertex list as last uploaded.
		std::uint32_t clothTriangleCount{};    ///< Entries in the cloth triangle list as last uploaded; zero keeps the cloth passes from being dispatched.
		std::unique_ptr<Buffer> surfaceMetas;  ///< The three surface buffers are rewritten whole every frame and grow on demand.
		std::unique_ptr<Buffer> surfaceTriangles;
		std::unique_ptr<Buffer> surfaceNodes;
		std::uint32_t surfaceMetaCapacity{};
		std::uint32_t surfaceTriangleCapacity{};
		std::uint32_t surfaceNodeCapacity{};
		std::unique_ptr<Buffer> surfacePrepVertices;  ///< The static surface prep records, rebuilt when the claims change.
		std::unique_ptr<Buffer> surfacePrepBones;
		std::unique_ptr<Buffer> surfacePrepTriangles;
		std::unique_ptr<Buffer> surfacePrepCredits;
		std::unique_ptr<Buffer> surfacePrepNodes;
		std::unique_ptr<Buffer> surfacePrepLeaves;
		std::unique_ptr<Buffer> surfacePrepRefit;
		std::unique_ptr<Buffer> surfacePrepMetas;
		std::unique_ptr<Buffer> posedVertices;  ///< The prep pass's scratch: one posed position per vertex.
		std::unique_ptr<Buffer> skinTranslations;
		std::unique_ptr<Buffer> skinRotations;
		std::unique_ptr<Buffer> gpuSurfaceTriangles;  ///< What the contact pass reads in place of the uploaded arrays.
		std::unique_ptr<Buffer> gpuSurfaceNodes;
		winrt::com_ptr<ID3D11ShaderResourceView> surfacePrepVerticesSrv;
		winrt::com_ptr<ID3D11ShaderResourceView> surfacePrepBonesSrv;
		winrt::com_ptr<ID3D11ShaderResourceView> surfacePrepTrianglesSrv;
		winrt::com_ptr<ID3D11ShaderResourceView> surfacePrepCreditsSrv;
		winrt::com_ptr<ID3D11ShaderResourceView> surfacePrepNodesSrv;
		winrt::com_ptr<ID3D11ShaderResourceView> surfacePrepLeavesSrv;
		winrt::com_ptr<ID3D11ShaderResourceView> surfacePrepRefitSrv;
		winrt::com_ptr<ID3D11ShaderResourceView> surfacePrepMetasSrv;
		winrt::com_ptr<ID3D11ShaderResourceView> gpuSurfaceTrianglesSrv;
		winrt::com_ptr<ID3D11ShaderResourceView> gpuSurfaceNodesSrv;
		winrt::com_ptr<ID3D11UnorderedAccessView> posedVerticesUav;
		winrt::com_ptr<ID3D11UnorderedAccessView> skinTranslationsUav;
		winrt::com_ptr<ID3D11UnorderedAccessView> skinRotationsUav;
		winrt::com_ptr<ID3D11UnorderedAccessView> gpuSurfaceTrianglesUav;
		winrt::com_ptr<ID3D11UnorderedAccessView> gpuSurfaceNodesUav;
		GpuRig::SurfacePrepData surfacePrep;
		bool surfacePrepActive{};
		bool surfacePrepDirty{};
		std::size_t surfacePrepPackedClaims{};  ///< How many leading claims surfacePrep holds; a removal or a failed pack zeroes it so every claim is packed again.
		struct SurfacePrepSizes
		{
			std::uint32_t vertices{};
			std::uint32_t bones{};
			std::uint32_t triangles{};
			std::uint32_t nodes{};
			std::uint32_t leaves{};
			std::uint32_t refit{};
			std::uint32_t metas{};
		};
		SurfacePrepSizes surfacePrepCapacity;  ///< Elements each surface prep buffer holds; they grow geometrically so a registration rarely recreates them.
		SurfacePrepSizes surfacePrepUploaded;  ///< Elements of each append-only array already on the GPU; zero once the arrays were packed from scratch.
		mutable std::atomic<bool> surfacePrepCheckRequested{};
		mutable std::mutex surfacePrepCheckMutex;
		SurfacePrepCheckResult surfacePrepCheckResult{ false, "no surface check has run yet; call surfaceCheck again after the next frame" };
		bool surfacePrepWarned{};  ///< The reason the GPU path was last disabled is already logged.
		std::unique_ptr<Buffer> worlds;
		std::unique_ptr<Buffer> outputs;
		winrt::com_ptr<ID3D11ShaderResourceView> worldsSrv;
		winrt::com_ptr<ID3D11ShaderResourceView> boneTreesSrv;
		winrt::com_ptr<ID3D11ShaderResourceView> contactsSrv;
		winrt::com_ptr<ID3D11ShaderResourceView> treesSrv;
		winrt::com_ptr<ID3D11ShaderResourceView> spheresSrv;
		winrt::com_ptr<ID3D11ShaderResourceView> collidersSrv;
		winrt::com_ptr<ID3D11ShaderResourceView> inputsSrv;
		winrt::com_ptr<ID3D11ShaderResourceView> driversSrv;
		winrt::com_ptr<ID3D11ShaderResourceView> driverDeltasSrv;
		winrt::com_ptr<ID3D11ShaderResourceView> surfaceMetasSrv;
		winrt::com_ptr<ID3D11ShaderResourceView> surfaceTrianglesSrv;
		winrt::com_ptr<ID3D11ShaderResourceView> surfaceNodesSrv;
		winrt::com_ptr<ID3D11UnorderedAccessView> worldsUav;
		winrt::com_ptr<ID3D11UnorderedAccessView> outputsUav;
		winrt::com_ptr<ID3D11UnorderedAccessView> contactsUav;
		winrt::com_ptr<ID3D11UnorderedAccessView> boneCullUav;
		winrt::com_ptr<ID3D11UnorderedAccessView> sphereHitsUav;
		std::uint32_t sphereHitCapacity{};
		std::uint32_t sphereCount{};             ///< Entries in the sphere list as last uploaded.
		std::unique_ptr<Buffer> worldTriangles;  ///< The world pool's packed triangles, uploaded when SetWorldPool changes.
		std::unique_ptr<Buffer> worldNodes;
		winrt::com_ptr<ID3D11ShaderResourceView> worldTrianglesSrv;
		winrt::com_ptr<ID3D11ShaderResourceView> worldNodesSrv;
		std::unique_ptr<Buffer> ground;  ///< The ground heights of this frame's claims.
		winrt::com_ptr<ID3D11ShaderResourceView> groundSrv;
		std::uint32_t groundCapacity{};
		std::uint32_t worldTriangleCapacity{};
		std::uint32_t worldNodeCapacity{};
		std::uint32_t worldTriangleCount{};  ///< World triangles as last uploaded; zero keeps the world out.
		std::uint32_t worldNodeCount{};      ///< World hierarchy nodes as last uploaded; zero leaves the world buffers unread.
		std::shared_ptr<const WorldPool> worldPool;
		bool worldPoolDirty{};
		bool worldPoolWarned{};  ///< A world pool upload failure is already logged.
		std::unique_ptr<ConstantBuffer> constants;
		std::array<Readback, kStagingSlots> readbacks;
		mutable std::atomic<bool> contactStatsRequested{};
		bool flushAfterSubmit{ true };
		winrt::com_ptr<ID3D11Buffer> contactStaging;
		std::uint32_t contactStagingSlots{};
		bool contactStagingPending{};
		mutable std::mutex contactStatsMutex;
		std::vector<ContactStat> contactStats;
		winrt::com_ptr<ID3D11Buffer> cullStaging;
		winrt::com_ptr<ID3D11Buffer> sphereRangeStaging;
		bool cullStagingPending{};
		GpuRig::CullSummary cullStats;
		std::unique_ptr<BS::thread_pool<>> surfacePool;  ///< refits each claim's surface hierarchies at once
		GpuRig::SurfaceFrame surfaceFrame;               ///< the frame's merged surface arrays, kept so their capacity carries over
		std::unique_ptr<Util::LazyShader<ID3D11ComputeShader>> contactCullShader;
		std::unique_ptr<Util::LazyShader<ID3D11ComputeShader>> contactSphereShader;
		std::unique_ptr<Util::LazyShader<ID3D11ComputeShader>> contactReduceShader;
		std::unique_ptr<Util::LazyShader<ID3D11ComputeShader>> clothVertexShader;
		std::unique_ptr<Util::LazyShader<ID3D11ComputeShader>> clothTriangleShader;
		std::unique_ptr<Util::LazyShader<ID3D11ComputeShader>> clothFoldShader;
		std::unique_ptr<ConstantBuffer> surfacePrepConstants;  ///< Mirrored by SurfacePrepCS.hlsl.
		std::unique_ptr<Util::LazyShader<ID3D11ComputeShader>> surfaceBonesShader;
		std::unique_ptr<Util::LazyShader<ID3D11ComputeShader>> surfacePoseShader;
		std::unique_ptr<Util::LazyShader<ID3D11ComputeShader>> surfaceTrianglesShader;
		std::unique_ptr<Util::LazyShader<ID3D11ComputeShader>> surfaceLeavesShader;
		std::unique_ptr<Util::LazyShader<ID3D11ComputeShader>> surfaceRefitShader;

		std::vector<bool> freeBlocks;  ///< Blocks no claim holds, in units of kBlockSlots bone slots.
		std::uint32_t slotCapacity{};
		std::uint32_t treeHighWater{};                    ///< One past the highest tree slot any claim uses; the dispatch bound.
		std::uint32_t boneHighWater{};                    ///< One past the highest bone slot any claim uses; the contact pass's dispatch bound.
		std::vector<GpuRig::DriverWorld> steppedDrivers;  ///< The driver buffer as it was the last frame the rigid solver stepped, which is where the bodies began this frame.
		std::uint32_t driverHighWater{};                  ///< One past the highest driver slot any claim uses; how much of the driver buffer a frame writes.
		std::uint64_t frameCounter{};
		StepSkip lastSkip{ StepSkip::None };
		std::uint64_t nextSerial{};
		FramePack framePack;
		std::vector<GpuRig::DriverWorld> blendFrom;
		std::vector<GpuRig::DriverWorld> blendOut;
		std::vector<GpuRig::DriverDelta> deltaScratch;
		std::vector<GpuRig::DriverRange> liveDrivers;
		bool staticsDirty{};
		std::vector<std::size_t> pendingStaticClaims;  ///< Claims added since the statics were uploaded; written into their own slots on the next upload unless a rebuild is due.
		bool available{ true };
		bool contactContractChecked{};
		std::string unavailableReason;
	};

	/** @brief How many t registers each contact dispatch binds, which the contact shader must not read past. */
	inline constexpr std::uint32_t kStepViewCount = 22;

	/** @brief The contact passes' constant buffer, mirrored by ContactCS.hlsl. */
	struct GpuSolverConstants
	{
		std::uint32_t boneCount{};  ///< One past the highest bone slot any claim uses.
		std::uint32_t sphereCount{};
		std::uint32_t clothVertexCount{};
		std::uint32_t clothTriangleCount{};  ///< Zero when no claim has cloth triangles, which leaves the cloth buffers unread.
		std::uint32_t worldNodeCount{};      ///< Zero leaves the world buffers unread.
		float worldPenetration{};
		std::uint32_t padding[2]{};
	};
	static_assert(sizeof(GpuSolverConstants) == 32);

	/** @brief The surface prep compute shader's constant buffer, mirrored by SurfacePrepCS.hlsl. */
	struct GpuSurfacePrepConstants
	{
		std::uint32_t boneCount{};
		std::uint32_t vertexCount{};
		std::uint32_t triangleCount{};
		std::uint32_t leafCount{};
		std::uint32_t refitFirst{};  ///< The first entry this refit dispatch covers.
		std::uint32_t refitCount{};  ///< How many entries it covers.
		std::uint32_t padding[2]{};
	};
	static_assert(sizeof(GpuSurfacePrepConstants) == 32);
}
