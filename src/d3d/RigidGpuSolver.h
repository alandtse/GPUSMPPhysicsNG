#pragma once

#include "Buffer.h"
#include "Utils/LazyShader.h"
#include "smp/Math.h"
#include "smp/RigidGpuPacking.h"
#include "smp/RigidReference.h"
#include "smp/SolverCommon.h"

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace SmpPhysics
{
	/**
	 * @brief Steps claims as free rigid bodies joined by 6-DOF spring constraints, the way hdtSMP64's Bullet world does.
	 * @details One dispatch sequence advances every claim: RigidFrameBegin arms the bodies, each substep runs the
	 *          predict, setup, island-solve and integrate kernels, and RigidExport writes the dynamic poses into the
	 *          GPU solver's world and output buffers, so skinning and the CPU readback treat a rigid-driven claim
	 *          like a chain-driven one. Body state lives on the GPU and persists across frames.
	 */
	class RigidGpuSolver
	{
	public:
		/** @brief Every compute shader this solver compiles, for the startup prewarm. */
		[[nodiscard]] static std::vector<Util::ShaderJob> ShaderJobs();

		/** @brief What a claim needs to be stepped: the world SMP would build and where its bodies sit in the GPU solver's slots. */
		struct ClaimSetup
		{
			std::uint64_t token{};
			std::uint32_t boneOffset{};  ///< GPU solver slot of rig bone 0; rig bone i is slot boneOffset + i.
			RigidReference::World world;
			std::vector<int> rootBody;            ///< Per body, the kinematic body its pose is exported relative to, or -1.
			std::vector<Transform> restRelative;  ///< Per body, its rest pose relative to its root body's rest pose.
			std::vector<int> parentBody;          ///< Per body, the body its joint hangs from, or -1; a pin frees the joints on that path.
			std::vector<Transform> nodeFromBody;  ///< Per body, its node's frame in the body's frame; empty when every body sits on its node.
			/** @brief What wind drag needs of a body: its strand direction in its own frame, the area it presents and its wind factor. */
			struct WindBody
			{
				Vec3 axis{};
				float area{};
				float factor{};
			};
			std::vector<WindBody> wind;  ///< Per body, or empty for no wind.
		};

		/** @brief One claim's inputs for a frame. */
		struct FrameClaim
		{
			std::uint64_t token{};
			const std::vector<Transform>* kinematicWorld{};  ///< One per rig bone; dynamic entries are ignored.
			bool hasPreviousInput{};
			bool resetRequested{};
			float deltaTime{};
			Vec3 wind{};         ///< The world wind vector, zero for none.
			float windTime{};    ///< The gust clock.
			float windFactor{};  ///< The actor's wind exposure, 0 to 1.
			/** @brief A point of a body a hand holds. */
			struct Pin
			{
				int body{ -1 };
				Vec3 local{};
				Vec3 target{};
				float stiffness{};
			};
			std::vector<Pin> pins;  ///< One per body; a body takes the first pin that names it.
		};

		RigidGpuSolver() = default;
		~RigidGpuSolver();
		RigidGpuSolver(const RigidGpuSolver&) = delete;
		RigidGpuSolver& operator=(const RigidGpuSolver&) = delete;

		[[nodiscard]] bool Available() const noexcept { return available; }
		/** @brief Sets the fixed step, substep cap, iteration count and error reduction every later step uses: hdtSMP64's solver settings. */
		void SetStepSettings(float a_tick, int a_maxTicks, int a_iterations, float a_erp) noexcept
		{
			stepClock.tick = a_tick;
			stepClock.maxTicks = a_maxTicks;
			iterations = a_iterations;
			erp = a_erp;
		}
		/** @brief How the islands of the last buffer build split by constraint count. */
		[[nodiscard]] const RigidGpu::IslandSizes& IslandSizeSummary() const noexcept { return islandSizes; }
		[[nodiscard]] const std::string& UnavailableReason() const noexcept { return unavailableReason; }
		[[nodiscard]] std::size_t ClaimCount() const noexcept { return claims.size(); }

		/** @return false, registering nothing, when the world cannot be packed or the backend is unavailable. */
		[[nodiscard]] bool AddClaim(ClaimSetup&& a_setup, std::string& a_reason);
		void RemoveClaim(std::uint64_t a_token);
		/** @brief Drops the cached compute shaders so the next Dispatch recompiles them. */
		void InvalidateShaders();

		/**
		 * @brief Advances every listed claim one frame and writes the dynamic poses into the GPU solver's buffers.
		 * @param a_worlds The GPU solver's world pose target.
		 * @param a_outputs The GPU solver's root-relative output target.
		 * @param a_contacts The GPU solver's per-bone merged contacts; with a_contactPass, bodies are moved out of the colliders it reports.
		 * @param a_contactPass Records the GPU solver's contact passes for a substep (1-based) once the bodies' poses are exported, how far into the frame that substep ends, from above 0 to 1, and the seconds the frame's steps cover.
		 */
		[[nodiscard]] bool Dispatch(const std::vector<FrameClaim>& a_frame, ID3D11UnorderedAccessView* a_worlds,
			ID3D11UnorderedAccessView* a_outputs, ID3D11ShaderResourceView* a_contacts = nullptr,
			const std::function<void(std::uint32_t, float, float)>& a_contactPass = {});
		/** @return Whether the last Dispatch stepped nothing because its inputs could not be uploaded. */
		[[nodiscard]] bool UploadRefused() const noexcept { return uploadRefused; }

	private:
		struct Claim
		{
			ClaimSetup setup;
			RigidGpu::StepData data;  ///< Packed once at claim time; indices are claim-local until the shared buffers are built.
			std::uint32_t bodyBase{};
			std::uint32_t constraintBase{};
			bool stepped{};  ///< The claim has been stepped at least once, so its bodies hold live state.
		};

		struct FrameInput
		{
			RigidGpu::Float4 rotation{};
			RigidGpu::Float4 translation{};
			RigidGpu::Uint4 flags{};
			RigidGpu::Float4 wind{};        ///< xyz the world wind vector, w the gust clock
			RigidGpu::Float4 windScale{};   ///< x the actor's wind exposure
			RigidGpu::Float4 grabLocal{};   ///< xyz the held point in the body's frame, w the pin's stiffness
			RigidGpu::Float4 grabTarget{};  ///< xyz where the hand holds it, w 1 for a pin
		};
		static_assert(sizeof(FrameInput) == 112);

		struct BodyMeta
		{
			RigidGpu::Uint4 slots{};
			RigidGpu::Float4 restRotation{};
			RigidGpu::Float4 restTranslation{};
			RigidGpu::Float4 windAxis{};                              ///< xyz the strand's direction in the body's frame, w the wind-facing area
			RigidGpu::Float4 windParams{};                            ///< x the bone's own wind factor
			RigidGpu::Float4 nodeRotation{ 0.0f, 0.0f, 0.0f, 1.0f };  ///< xyzw, the node's frame in the body's frame
			RigidGpu::Float4 nodeTranslation{};                       ///< xyz
		};
		static_assert(sizeof(BodyMeta) == 112);

		struct RuntimeConstants
		{
			std::uint32_t bodyCount{};
			float frameTime{};
			float lookAhead{};  ///< Seconds RigidWorldExport predicts each pose ahead: the coming substep's length.
			std::uint32_t padding{};
		};
		static_assert(sizeof(RuntimeConstants) == 16);

		[[nodiscard]] bool EnsureShaders();
		void Fail(const char* a_reason);
		/** @brief Rebuilds the shared buffers from the claims, carrying the surviving claims' body state across. */
		[[nodiscard]] bool RebuildBuffers();
		/** @brief Writes the claims added since the last build into the free tail of the shared buffers, or rebuilds them when the tail is too small. */
		[[nodiscard]] bool AppendClaims();

		/** @brief The shared buffers' record counts, which a claim's records are appended after. */
		struct PoolTotals
		{
			std::uint32_t bodies{};
			std::uint32_t constraints{};
			std::uint32_t islands{};
			std::uint32_t list{};
		};
		struct PackedPools;
		/** @brief Adds one claim's records, shifted to a_totals, to a_pools and advances a_totals past them. */
		static void PackClaim(Claim& a_claim, PoolTotals& a_totals, PackedPools& a_pools);

		std::vector<Claim> claims;
		std::unordered_map<std::uint64_t, std::size_t> claimIndex;
		bool dirty{};
		std::size_t builtClaims{};  ///< How many of the claims the shared buffers hold; later ones are appended on the next dispatch.
		PoolTotals capacity;        ///< The record counts the shared buffers have room for.
		PoolTotals used;            ///< The record counts the built claims fill.
		bool available{ true };
		bool uploadRefused{};
		std::string unavailableReason;

		std::uint32_t bodyCount{};
		std::uint32_t constraintCount{};
		std::uint32_t islandCount{};
		RigidGpu::IslandSizes islandSizes;
		std::unique_ptr<Buffer> bodies;
		std::unique_ptr<Buffer> solverBodies;
		std::unique_ptr<Buffer> rows;
		std::unique_ptr<Buffer> rowMasks;
		std::unique_ptr<Buffer> constraints;
		std::unique_ptr<Buffer> islands;
		std::unique_ptr<Buffer> islandConstraints;
		std::unique_ptr<Buffer> coloredConstraints;
		std::unique_ptr<Buffer> colorOffsets;
		std::unique_ptr<Buffer> frameInputs;
		std::unique_ptr<Buffer> bodyMeta;
		std::unique_ptr<ConstantBuffer> stepConstants;
		std::unique_ptr<ConstantBuffer> runtimeConstants;
		std::vector<FrameInput> frameScratch;
		SmpStepClock stepClock;
		int iterations{ RigidReference::SolverSettings{}.iterations };
		float erp{ RigidReference::SolverSettings{}.erp };

		std::unique_ptr<Util::LazyShader<ID3D11ComputeShader>> frameBeginShader;
		std::unique_ptr<Util::LazyShader<ID3D11ComputeShader>> predictShader;
		std::unique_ptr<Util::LazyShader<ID3D11ComputeShader>> setupShader;
		std::unique_ptr<Util::LazyShader<ID3D11ComputeShader>> solveShader;
		std::unique_ptr<Util::LazyShader<ID3D11ComputeShader>> integrateShader;
		std::unique_ptr<Util::LazyShader<ID3D11ComputeShader>> exportShader;
		std::unique_ptr<Util::LazyShader<ID3D11ComputeShader>> worldExportShader;
	};
}
