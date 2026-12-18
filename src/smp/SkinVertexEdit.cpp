// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#include "SkinVertexEdit.h"

#include <cstring>

namespace SmpPhysics
{
	namespace
	{
		constexpr std::uint64_t kStrideMask = 0x3C;
		constexpr std::uint32_t kStrideShift = 2;
		constexpr std::uint32_t kOffsetFieldBase = 4;
		constexpr std::uint32_t kOffsetFieldBits = 4;
		constexpr std::uint64_t kOffsetFieldMask = 0xF;
		constexpr std::uint32_t kOffsetUnit = 4;
		constexpr std::uint32_t kPresenceBase = 44;
		constexpr std::size_t kPositionBytes = 12;
		constexpr std::size_t kSkinWeightBytes = 8;
		constexpr std::size_t kSkinIndexBytes = 4;
		constexpr std::uint16_t kHalfOne = 0x3C00;

		[[nodiscard]] bool Fits(std::size_t a_byteCount, std::size_t a_vertexCount, std::uint64_t a_desc) noexcept
		{
			const std::uint32_t stride = VertexStride(a_desc);
			return stride != 0 && a_vertexCount <= a_byteCount / stride;
		}
	}

	std::uint32_t VertexStride(std::uint64_t a_desc) noexcept
	{
		return static_cast<std::uint32_t>((a_desc << kStrideShift) & kStrideMask);
	}

	std::size_t VertexAttributeOffset(std::uint64_t a_desc, VertexAttribute a_attribute) noexcept
	{
		const auto slot = static_cast<std::uint32_t>(a_attribute);
		if (((a_desc >> (kPresenceBase + slot)) & 1u) == 0)
			return SIZE_MAX;
		const std::uint64_t field = (a_desc >> (kOffsetFieldBase + kOffsetFieldBits * slot)) & kOffsetFieldMask;
		return static_cast<std::size_t>(field) * kOffsetUnit;
	}

	bool OffsetVertexPositions(std::uint8_t* a_vertices, std::size_t a_byteCount, std::size_t a_vertexCount, std::uint64_t a_desc, const Vec3& a_shift) noexcept
	{
		const std::size_t offset = VertexAttributeOffset(a_desc, VertexAttribute::Position);
		const std::uint32_t stride = VertexStride(a_desc);
		if (!a_vertices || offset == SIZE_MAX || !Fits(a_byteCount, a_vertexCount, a_desc) || offset + kPositionBytes > stride)
			return false;
		for (std::size_t index = 0; index < a_vertexCount; ++index) {
			float position[3];
			std::uint8_t* at = a_vertices + index * stride + offset;
			std::memcpy(position, at, sizeof(position));
			position[0] += a_shift.x;
			position[1] += a_shift.y;
			position[2] += a_shift.z;
			std::memcpy(at, position, sizeof(position));
		}
		return true;
	}

	bool BindVerticesToBone(std::uint8_t* a_vertices, std::size_t a_byteCount, std::size_t a_vertexCount, std::uint64_t a_desc, std::uint8_t a_localBone) noexcept
	{
		const std::size_t offset = VertexAttributeOffset(a_desc, VertexAttribute::Skinning);
		const std::uint32_t stride = VertexStride(a_desc);
		if (!a_vertices || offset == SIZE_MAX || !Fits(a_byteCount, a_vertexCount, a_desc) || offset + kSkinWeightBytes + kSkinIndexBytes > stride)
			return false;
		const std::uint16_t weights[4] = { kHalfOne, 0, 0, 0 };
		const std::uint8_t indices[4] = { a_localBone, 0, 0, 0 };
		for (std::size_t index = 0; index < a_vertexCount; ++index) {
			std::uint8_t* at = a_vertices + index * stride + offset;
			std::memcpy(at, weights, sizeof(weights));
			std::memcpy(at + kSkinWeightBytes, indices, sizeof(indices));
		}
		return true;
	}
}
