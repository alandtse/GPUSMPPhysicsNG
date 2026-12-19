#pragma once

#include "Buffer.h"
#include "Utils/LazyShader.h"
#include "smp/ClothXpbdGpu.h"
#include "smp/GpuRigPacking.h"
#include "smp/Math.h"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace SmpPhysics
{
	/**
	 * @brief Steps claimed vertex cloths with the ClothXpbdCS kernels, all claims pooled into one dispatch.
	 * @details Dispatch records on the immediate context without taking the renderer lock: the caller holds
	 *          ContextLock::Guard on the thread that owns the context, as GpuSolver does around RigidGpuSolver::Dispatch.
	 */
	class ClothGpuSolver
	{
	public:
		/** @brief Every compute shader this solver compiles, for the startup prewarm. */
		[[nodiscard]] static std::vector<Util::ShaderJob> ShaderJobs();

		[[nodiscard]] bool Available() const noexcept { return available; }
		[[nodiscard]] const std::string& UnavailableReason() const noexcept { return unavailableReason; }
		[[nodiscard]] std::size_t ClaimCount() const noexcept { return claims.size(); }

		/** @return false, registering nothing, when the mesh is invalid or the backend is unavailable. */
		[[nodiscard]] bool AddClaim(std::uint64_t a_token, const ClothSolverMesh& a_mesh, std::string& a_reason);
		void RemoveClaim(std::uint64_t a_token);
		/** @brief Drops the cached compute shaders so the next Dispatch recompiles them. */
		void InvalidateShaders();

		/** @brief One claim's inputs for a frame. */
		struct FrameClaim
		{
			std::uint64_t token{};
			ClothSettings settings;
			float deltaTime{};
			const std::vector<std::pair<std::uint32_t, Vec3>>* pins{};
			const std::vector<GpuRig::ColliderPacked>* colliders{};
			const std::vector<GpuRig::DriverWorld>* drivers{};
			float particleRadius{};
		};

		/** @brief A claim's particle pool range as a shader resource; null for an unknown or not-yet-pooled token. */
		struct ParticleRange
		{
			ID3D11ShaderResourceView* view{};
			std::uint32_t offset{};
			std::uint32_t count{};
		};

		/** @brief Steps every listed claim one frame; false when unavailable or a dispatch could not be recorded. Never throws. */
		[[nodiscard]] bool Dispatch(const std::vector<FrameClaim>& a_frame);

		/** @brief The claim's particle range in the pool, or null for an unknown or not-yet-pooled token. */
		[[nodiscard]] ParticleRange ParticleView(std::uint64_t a_token) const;
		/** @brief Blocking copy of a claim's particles back to the CPU; false for an unknown or not-yet-pooled token or a failed copy. */
		[[nodiscard]] bool ReadParticles(std::uint64_t a_token, std::vector<ClothGpu::Particle>& a_out) const;

		ClothGpuSolver() = default;
		~ClothGpuSolver();
		ClothGpuSolver(const ClothGpuSolver&) = delete;
		ClothGpuSolver& operator=(const ClothGpuSolver&) = delete;

	private:
		struct Claim
		{
			std::uint64_t token{};
			ClothGpu::Packed packed;
			std::uint32_t particleOffset{};
			std::uint32_t edgeOffset{};
			std::uint32_t batchEdgesOffset{};
			std::uint32_t tetherOffset{};
			std::uint32_t batchTableOffset{};
			bool pooled{ false };
		};

		[[nodiscard]] bool EnsureShaders();
		[[nodiscard]] bool RebuildLayout(ID3D11DeviceContext* a_context);
		void Fail(const char* a_reason);

		std::vector<Claim> claims;
		std::unordered_map<std::uint64_t, std::size_t> claimIndex;
		bool layoutDirty{ false };
		bool rebuildFailureLogged{ false };
		bool available{ true };
		std::string unavailableReason;

		std::unique_ptr<Buffer> particles;
		std::unique_ptr<Buffer> lambdas;
		std::unique_ptr<Buffer> edges;
		std::unique_ptr<Buffer> batchEdges;
		std::unique_ptr<Buffer> tethers;
		std::unique_ptr<Buffer> batchTable;
		std::unique_ptr<Buffer> colliders;
		std::unique_ptr<Buffer> drivers;
		std::unique_ptr<Buffer> pins;
		std::unique_ptr<Buffer> claimRecords;
		std::uint32_t colliderCapacity{};
		std::uint32_t driverCapacity{};
		std::uint32_t pinCapacity{};
		std::uint32_t claimRecordCapacity{};

		std::vector<ClothGpu::ClothClaimRecord> recordScratch;
		std::vector<ClothGpu::Pin> pinScratch;
		std::vector<GpuRig::ColliderPacked> colliderScratch;
		std::vector<GpuRig::DriverWorld> driverScratch;
		std::vector<GpuRig::ColliderPacked> lastColliders;
		std::vector<GpuRig::DriverWorld> lastDrivers;
		std::vector<std::uint32_t> recordStamp;
		std::uint32_t dispatchSerial{};

		std::unique_ptr<Util::LazyShader<ID3D11ComputeShader>> solveFrameShader;
	};
}
