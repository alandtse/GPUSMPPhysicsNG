// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "Buffer.h"
#include "Utils/LazyShader.h"
#include "smp/ClothNormals.h"

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace SmpPhysics
{
	/**
	 * @brief Writes simulated cloth particle positions and frames into a vertex buffer the engine draws a cloth mesh from.
	 * @details One object shares the compiled kernels; each drawn mesh owns a Target with its vertex buffer, its
	 *          vertex-to-particle map, its frame adjacency and its constant buffer.
	 */
	class ClothVertexOutput
	{
	public:
		struct FrameInput
		{
			const std::vector<std::array<std::uint32_t, 3>>* triangles{};  ///< render vertex indices, three per triangle
			const std::vector<ClothFrameVertex>* vertices{};               ///< per vertex rest UV and handedness
			std::uint64_t vertexDesc{};                                    ///< vertex descriptor the frame offsets come from
		};

		struct Target
		{
			winrt::com_ptr<ID3D11Buffer> vertices;
			winrt::com_ptr<ID3D11UnorderedAccessView> verticesUav;
			std::unique_ptr<Buffer> vertexParticle;
			std::unique_ptr<ConstantBuffer> params;
			std::unique_ptr<Buffer> frameTriStart;
			std::unique_ptr<Buffer> frameTris;
			std::unique_ptr<Buffer> frameTriangleVertices;
			std::unique_ptr<Buffer> frameVertexInfo;
			std::uint32_t stride{};
			std::uint32_t positionOffset{};
			std::uint32_t vertexCount{};
			std::uint32_t normalOffset{};
			std::uint32_t tangentOffset{};
			bool framesAvailable{};
			std::string framesReason;

			/** @brief The vertex buffer the engine draws from. */
			[[nodiscard]] ID3D11Buffer* Buffer() const noexcept { return vertices.get(); }
			/** @brief Whether the target has the frame buffers the ClothVertexFrames pass reads. */
			[[nodiscard]] bool HasFrames() const noexcept;
			/** @brief Why the target has no frames, empty when it has them. */
			[[nodiscard]] const std::string& FramesReason() const noexcept { return framesReason; }
		};

		/** @brief Every compute shader this host compiles, for the startup prewarm. */
		[[nodiscard]] static std::vector<Util::ShaderJob> ShaderJobs();

		[[nodiscard]] bool Available() const noexcept { return available; }
		[[nodiscard]] const std::string& UnavailableReason() const noexcept { return unavailableReason; }
		[[nodiscard]] bool FramesAvailable() const noexcept { return framesAvailable; }
		[[nodiscard]] const std::string& FramesUnavailableReason() const noexcept { return framesUnavailableReason; }

		/**
		 * @brief Creates the draw target for a vertex stream whose positions are written per vertex.
		 * @param a_vertexBytes The stream to copy into the vertex buffer; bytes past the vertices stay unchanged.
		 * @param a_vertexToParticle Per vertex, the particle whose position it draws; an entry past the particle count leaves the vertex as it is.
		 * @param a_frames Optional triangle adjacency inputs; when the layout and triangles are usable the target also rewrites normals and tangents.
		 */
		[[nodiscard]] std::unique_ptr<Target> CreateTarget(const std::vector<std::uint8_t>& a_vertexBytes, std::uint32_t a_stride, std::uint32_t a_positionOffset,
			const std::vector<std::uint32_t>& a_vertexToParticle, std::string& a_reason, const FrameInput* a_frames = nullptr);

		/** @brief Overwrites the target's vertex positions, and frames when it has them, from the claim's range a_particleOffset..+a_particleCount in a_particles transformed by a_inverseRows; the caller holds ContextLock::Guard. */
		[[nodiscard]] bool Dispatch(Target& a_target, ID3D11ShaderResourceView* a_particles, std::uint32_t a_particleOffset, std::uint32_t a_particleCount,
			const std::array<float, 12>& a_inverseRows);

		/** @brief Drops both cached kernels and re-enables frames after a failure. */
		void InvalidateShaders();

		ClothVertexOutput() = default;
		~ClothVertexOutput();
		ClothVertexOutput(const ClothVertexOutput&) = delete;
		ClothVertexOutput& operator=(const ClothVertexOutput&) = delete;

	private:
		[[nodiscard]] bool EnsureShaders();
		[[nodiscard]] bool EnsureFrameShader();
		void Fail(const char* a_reason);
		void DisableFrames(const char* a_reason);

		bool available{ true };
		std::string unavailableReason;
		bool framesAvailable{ true };
		std::string framesUnavailableReason;
		std::unique_ptr<Util::LazyShader<ID3D11ComputeShader>> shader;
		std::unique_ptr<Util::LazyShader<ID3D11ComputeShader>> frameShader;
	};
}
