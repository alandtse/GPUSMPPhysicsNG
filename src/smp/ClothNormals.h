// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "Math.h"
#include "SkinVertexEdit.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace SmpPhysics
{
	inline constexpr std::uint32_t kInvalidClothParticle = 0xFFFFFFFFu;

	/** @brief Decodes a unit-range vertex byte (0..255) to [-1, 1]. */
	[[nodiscard]] float UnpackUnitByte(std::uint8_t a_byte) noexcept;

	/** @brief Encodes [-1, 1] to a unit-range vertex byte (0..255), clamping out-of-range and non-finite values. */
	[[nodiscard]] std::uint8_t PackUnitByte(float a_value) noexcept;

	/** @brief One vertex's rest-pose UV and handedness, laid out as the frames kernel's frameVertexInfo entry. */
	struct ClothFrameVertex
	{
		float u{};
		float v{};
		float handedness{ 1.0f };
	};
	static_assert(sizeof(ClothFrameVertex) == 12);

	/** @brief Attribute offsets the frames pass reads and writes. */
	struct ClothFrameLayout
	{
		std::uint32_t stride{};
		std::uint32_t positionOffset{};
		std::uint32_t normalOffset{};
		std::uint32_t tangentOffset{};
		std::uint32_t uvOffset{};
	};

	/**
	 * @brief Checks a cloth frame vertex layout: Position, TexCoord0, Normal and Tangent present, 4-byte aligned,
	 *        in bounds, non-overlapping, and a 16-byte position followed immediately by the next attribute.
	 */
	[[nodiscard]] bool ValidateClothFrameLayout(std::uint64_t a_desc, const ClothFrameLayout& a_layout, std::string& a_reason) noexcept;

	/** @brief Reads and validates a cloth frame layout from a vertex descriptor. */
	[[nodiscard]] bool ReadClothFrameLayout(std::uint64_t a_desc, ClothFrameLayout& a_layout, std::string& a_reason) noexcept;

	/** @brief Reads each vertex's rest UV0 and handedness from the rest vertex bytes; empty when the bytes do not fit the layout. */
	[[nodiscard]] std::vector<ClothFrameVertex> ReadClothRestFrames(const std::uint8_t* a_vertexBytes, std::size_t a_byteCount,
		std::size_t a_vertexCount, const ClothFrameLayout& a_layout) noexcept;

	/** @brief Per-vertex incident triangle adjacency in CSR form; triangles naming a vertex past a_vertexCount are skipped. */
	struct ClothFrameAdjacency
	{
		std::vector<std::uint32_t> vertexTriStart;
		std::vector<std::uint32_t> vertexTris;
	};

	[[nodiscard]] ClothFrameAdjacency BuildClothFrameAdjacency(std::uint32_t a_vertexCount,
		const std::vector<std::array<std::uint32_t, 3>>& a_triangles);

	struct ClothFrameInputs
	{
		std::uint32_t vertexCount{};
		const std::vector<std::array<std::uint32_t, 3>>* triangles{};
		const std::vector<std::uint32_t>* vertexToParticle{};
		const std::vector<Vec3>* particles{};
		std::uint32_t particleCount{};
		const std::vector<ClothFrameVertex>* restFrames{};
	};

	struct ClothFrame
	{
		Vec3 normal{};
		Vec3 tangent{};
		Vec3 bitangent{};
		bool usable{};
	};

	/** @brief CPU oracle for the frames kernel: recomputes each vertex's normal, U tangent and V bitangent from the particles. */
	[[nodiscard]] std::vector<ClothFrame> ComputeClothFrames(const ClothFrameInputs& a_inputs);
}
