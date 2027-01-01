// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "Math.h"

#include <cstddef>
#include <cstdint>

namespace SmpPhysics
{
	/** @brief Vertex attribute slots of a BSGraphics vertex descriptor, in descriptor order. */
	enum class VertexAttribute : std::uint32_t
	{
		Position = 0,
		TexCoord0 = 1,
		TexCoord1 = 2,
		Normal = 3,
		Tangent = 4,
		Color = 5,
		Skinning = 6
	};

	/** @brief Bytes in one vertex, from the descriptor's low nibble. */
	[[nodiscard]] std::uint32_t VertexStride(std::uint64_t a_desc) noexcept;

	/** @brief Byte offset of an attribute within a vertex, or SIZE_MAX when the descriptor does not carry it. */
	[[nodiscard]] std::size_t VertexAttributeOffset(std::uint64_t a_desc, VertexAttribute a_attribute) noexcept;

	/** @brief Adds a_shift to every vertex position. Returns false when the stream does not fit or has no float position. */
	[[nodiscard]] bool OffsetVertexPositions(std::uint8_t* a_vertices, std::size_t a_byteCount, std::size_t a_vertexCount, std::uint64_t a_desc, const Vec3& a_shift) noexcept;

	/** @brief Skins every vertex wholly to the partition-local bone a_localBone: weights (1, 0, 0, 0) and indices (a_localBone, 0, 0, 0). Returns false when the stream does not fit or is not skinned. */
	[[nodiscard]] bool BindVerticesToBone(std::uint8_t* a_vertices, std::size_t a_byteCount, std::size_t a_vertexCount, std::uint64_t a_desc, std::uint8_t a_localBone) noexcept;
}
