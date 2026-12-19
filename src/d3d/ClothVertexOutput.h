// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "Buffer.h"
#include "Utils/LazyShader.h"

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace SmpPhysics
{
	/**
	 * @brief Writes simulated cloth particle positions into a vertex buffer the engine draws a cloth mesh from.
	 * @details One object shares the compiled kernel; each drawn mesh owns a Target with its vertex buffer, its
	 *          vertex-to-particle map and its constant buffer.
	 */
	class ClothVertexOutput
	{
	public:
		struct Target
		{
			winrt::com_ptr<ID3D11Buffer> vertices;
			winrt::com_ptr<ID3D11UnorderedAccessView> verticesUav;
			std::unique_ptr<Buffer> vertexParticle;
			std::unique_ptr<ConstantBuffer> params;
			std::uint32_t stride{};
			std::uint32_t positionOffset{};
			std::uint32_t vertexCount{};

			/** @brief The vertex buffer the engine draws from. */
			[[nodiscard]] ID3D11Buffer* Buffer() const noexcept { return vertices.get(); }
		};

		/** @brief Every compute shader this host compiles, for the startup prewarm. */
		[[nodiscard]] static std::vector<Util::ShaderJob> ShaderJobs();

		[[nodiscard]] bool Available() const noexcept { return available; }
		[[nodiscard]] const std::string& UnavailableReason() const noexcept { return unavailableReason; }

		/**
		 * @brief Creates the draw target for a vertex stream whose positions are written per vertex.
		 * @param a_vertexBytes The stream to copy into the vertex buffer; bytes past the vertices stay unchanged.
		 * @param a_vertexToParticle Per vertex, the particle whose position it draws; an entry past the particle count leaves the vertex as it is.
		 */
		[[nodiscard]] std::unique_ptr<Target> CreateTarget(const std::vector<std::uint8_t>& a_vertexBytes, std::uint32_t a_stride, std::uint32_t a_positionOffset,
			const std::vector<std::uint32_t>& a_vertexToParticle, std::string& a_reason);

		/** @brief Overwrites the target's vertex positions from the claim's range a_particleOffset..+a_particleCount in a_particles transformed by a_inverseRows; the caller holds ContextLock::Guard. */
		[[nodiscard]] bool Dispatch(Target& a_target, ID3D11ShaderResourceView* a_particles, std::uint32_t a_particleOffset, std::uint32_t a_particleCount,
			const std::array<float, 12>& a_inverseRows);

		ClothVertexOutput() = default;
		~ClothVertexOutput();
		ClothVertexOutput(const ClothVertexOutput&) = delete;
		ClothVertexOutput& operator=(const ClothVertexOutput&) = delete;

	private:
		[[nodiscard]] bool EnsureShaders();
		void Fail(const char* a_reason);

		bool available{ true };
		std::string unavailableReason;
		std::unique_ptr<Util::LazyShader<ID3D11ComputeShader>> shader;
	};
}
