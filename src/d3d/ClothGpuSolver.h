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
	 * @brief Steps claimed vertex cloths with the ClothXpbdCS kernels, one set of GPU buffers per claim.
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

		/** @brief Steps every listed claim one frame; false when unavailable or a dispatch could not be recorded. Never throws. */
		[[nodiscard]] bool Dispatch(const std::vector<FrameClaim>& a_frame);

		/** @brief The claim's particle buffer as a shader resource, or null for an unknown token. */
		[[nodiscard]] ID3D11ShaderResourceView* ParticleView(std::uint64_t a_token) const;
		/** @brief Blocking copy of a claim's particles back to the CPU; false for an unknown token or a failed copy. */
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
			std::unique_ptr<Buffer> particles;
			std::unique_ptr<Buffer> lambdas;
			std::unique_ptr<Buffer> edges;
			std::unique_ptr<Buffer> batchEdges;
			std::unique_ptr<Buffer> tethers;
			std::unique_ptr<Buffer> colliders;
			std::unique_ptr<Buffer> drivers;
			std::unique_ptr<ConstantBuffer> constants;
			std::vector<GpuRig::ColliderPacked> colliderRecords;
			std::vector<GpuRig::DriverWorld> driverRecords;
		};

		[[nodiscard]] bool EnsureShaders();
		void Fail(const char* a_reason);
		void SyncColliders(Claim& a_claim, const std::vector<GpuRig::ColliderPacked>& a_records);
		void SyncDrivers(Claim& a_claim, const std::vector<GpuRig::DriverWorld>& a_records);

		std::vector<Claim> claims;
		std::unordered_map<std::uint64_t, std::size_t> claimIndex;
		bool available{ true };
		std::string unavailableReason;

		std::unique_ptr<Util::LazyShader<ID3D11ComputeShader>> predictShader;
		std::unique_ptr<Util::LazyShader<ID3D11ComputeShader>> resetLambdaShader;
		std::unique_ptr<Util::LazyShader<ID3D11ComputeShader>> solveBatchShader;
		std::unique_ptr<Util::LazyShader<ID3D11ComputeShader>> solveTethersShader;
		std::unique_ptr<Util::LazyShader<ID3D11ComputeShader>> velocityShader;
		std::unique_ptr<Util::LazyShader<ID3D11ComputeShader>> contactsShader;
	};
}
