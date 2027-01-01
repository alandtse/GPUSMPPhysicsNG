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
	/** @brief The contact query's shader resources and world constants for a frame, as GpuSolver::ClothContactViews returns them. */
	struct ContactViews
	{
		ID3D11ShaderResourceView* trees{};
		ID3D11ShaderResourceView* treeInputs{};
		ID3D11ShaderResourceView* colliders{};
		ID3D11ShaderResourceView* drivers{};
		ID3D11ShaderResourceView* surfaces{};
		ID3D11ShaderResourceView* surfaceTriangles{};
		ID3D11ShaderResourceView* surfaceNodes{};
		ID3D11ShaderResourceView* worldTriangles{};
		ID3D11ShaderResourceView* worldNodes{};
		std::uint32_t worldNodeCount{};
		float worldPenetration{};
		ID3D11ShaderResourceView* ground{};
	};

	inline constexpr std::uint32_t kClothSourceCount = 32u;
	inline constexpr std::uint32_t kClothPinsRegister = 27u;
	inline constexpr std::uint32_t kClothClaimRecordsRegister = 29u;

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
		/** @brief Puts a claim's particles at rest at the given world positions, one each; false, changing nothing, for an unknown token, a wrong count or a position that is not finite. */
		[[nodiscard]] bool ResetParticles(std::uint64_t a_token, const std::vector<Vec3>& a_positions);
		/** @brief Drops the cached compute shaders so the next Dispatch recompiles them. */
		void InvalidateShaders();

		/** @brief One claim's inputs for a frame. */
		struct FrameClaim
		{
			std::uint64_t token{};
			ClothSettings settings;
			float deltaTime{};
			const std::vector<std::pair<std::uint32_t, Vec3>>* pins{};
			const std::vector<ClothSwing>* swings{};
			float particleRadius{};
			std::uint32_t treeSlot{ GpuRig::kNoTree };
		};

		/** @brief A claim's particle pool range as a shader resource; null for an unknown or not-yet-pooled token. */
		struct ParticleRange
		{
			ID3D11ShaderResourceView* view{};
			std::uint32_t offset{};
			std::uint32_t count{};
		};

		/** @brief Steps every listed claim one frame; false when unavailable or a dispatch could not be recorded. Never throws. */
		[[nodiscard]] bool Dispatch(const std::vector<FrameClaim>& a_frame, const ContactViews& a_views = {});

		/** @brief The claim's particle range in the pool, or null for an unknown or not-yet-pooled token. */
		[[nodiscard]] ParticleRange ParticleView(std::uint64_t a_token) const;
		/** @brief A copy of a claim's particles on its way to the CPU; the buffer is kept for the next copy. */
		struct ParticleRead
		{
			winrt::com_ptr<ID3D11Buffer> staging;
			std::uint32_t count{};
			bool pending{};
		};
		/** @brief Records a copy of a claim's particles without waiting for it; false for an unknown or not-yet-pooled token or a failed copy. */
		[[nodiscard]] bool BeginRead(std::uint64_t a_token, ParticleRead& a_read) const;
		/** @brief Takes a copy BeginRead recorded; false, waiting for nothing, while the GPU has not finished it (a_read stays pending) or when it failed. */
		[[nodiscard]] bool FinishRead(ParticleRead& a_read, std::vector<ClothGpu::Particle>& a_out) const;
		/** @brief Blocking copy of a claim's particles back to the CPU; false for an unknown or not-yet-pooled token or a failed copy. */
		[[nodiscard]] bool ReadParticles(std::uint64_t a_token, std::vector<ClothGpu::Particle>& a_out) const;

		ClothGpuSolver() = default;
		~ClothGpuSolver();
		ClothGpuSolver(const ClothGpuSolver&) = delete;
		ClothGpuSolver& operator=(const ClothGpuSolver&) = delete;

	private:
		[[nodiscard]] static bool MapRead(ParticleRead& a_read, UINT a_flags, std::vector<ClothGpu::Particle>& a_out);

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
		[[nodiscard]] std::string CheckClothContract(const wchar_t* a_path, const std::vector<std::pair<const char*, const char*>>& a_defines);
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
		std::unique_ptr<Buffer> pins;
		std::unique_ptr<Buffer> claimRecords;
		std::uint32_t pinCapacity{};
		std::uint32_t claimRecordCapacity{};

		std::vector<ClothGpu::ClothClaimRecord> recordScratch;
		std::vector<ClothGpu::Pin> pinScratch;
		std::vector<std::uint32_t> recordStamp;
		std::uint32_t dispatchSerial{};
		bool clothContractChecked{};

		std::unique_ptr<Util::LazyShader<ID3D11ComputeShader>> solveFrameShader;
		std::unique_ptr<Util::LazyShader<ID3D11ComputeShader>> solveFrameLocalShader;  ///< Keeps the positions in group memory; only for cloths that fit it.
	};
}
