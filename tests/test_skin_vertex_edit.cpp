// Unit tests for the vertex-stream edits the cloth draw probe applies to a skinned mesh's vertex data.

#include "smp/SkinVertexEdit.h"

#include <catch2/catch_test_macros.hpp>

#include <cstdint>
#include <cstring>
#include <vector>

using namespace SmpPhysics;

namespace
{
	// The banner's descriptor: 44-byte vertices, position at 0, UV at 16, normal at 20, tangent at 24, colour at 28, skinning at 32.
	constexpr std::uint64_t kBannerDesc = 0x7B0008765040Bull;
	constexpr std::size_t kStride = 44;

	std::vector<std::uint8_t> BannerVertices(std::size_t a_count)
	{
		std::vector<std::uint8_t> bytes(a_count * kStride, 0xAB);
		for (std::size_t index = 0; index < a_count; ++index) {
			const float position[3] = { static_cast<float>(index), 2.0f, 3.0f };
			std::memcpy(bytes.data() + index * kStride, position, sizeof(position));
			const std::uint16_t weights[4] = { 0x3800, 0x3400, 0, 0 };
			std::memcpy(bytes.data() + index * kStride + 32, weights, sizeof(weights));
			const std::uint8_t indices[4] = { 3, 1, 0, 0 };
			std::memcpy(bytes.data() + index * kStride + 40, indices, sizeof(indices));
		}
		return bytes;
	}
}

TEST_CASE("The banner descriptor decodes to its layout", "[skinvertexedit]")
{
	CHECK(VertexStride(kBannerDesc) == kStride);
	CHECK(VertexAttributeOffset(kBannerDesc, VertexAttribute::Position) == 0);
	CHECK(VertexAttributeOffset(kBannerDesc, VertexAttribute::TexCoord0) == 16);
	CHECK(VertexAttributeOffset(kBannerDesc, VertexAttribute::Normal) == 20);
	CHECK(VertexAttributeOffset(kBannerDesc, VertexAttribute::Tangent) == 24);
	CHECK(VertexAttributeOffset(kBannerDesc, VertexAttribute::Color) == 28);
	CHECK(VertexAttributeOffset(kBannerDesc, VertexAttribute::Skinning) == 32);
	CHECK(VertexAttributeOffset(kBannerDesc, VertexAttribute::TexCoord1) == SIZE_MAX);
}

TEST_CASE("Offsetting positions moves only the position floats", "[skinvertexedit]")
{
	std::vector<std::uint8_t> bytes = BannerVertices(3);
	const std::vector<std::uint8_t> before = bytes;
	REQUIRE(OffsetVertexPositions(bytes.data(), bytes.size(), 3, kBannerDesc, { 10.0f, -1.0f, 0.5f }));
	for (std::size_t index = 0; index < 3; ++index) {
		float position[3];
		std::memcpy(position, bytes.data() + index * kStride, sizeof(position));
		CHECK(position[0] == static_cast<float>(index) + 10.0f);
		CHECK(position[1] == 1.0f);
		CHECK(position[2] == 3.5f);
		CHECK(std::memcmp(bytes.data() + index * kStride + 12, before.data() + index * kStride + 12, kStride - 12) == 0);
	}
}

TEST_CASE("Binding to a bone rewrites only weights and indices", "[skinvertexedit]")
{
	std::vector<std::uint8_t> bytes = BannerVertices(2);
	const std::vector<std::uint8_t> before = bytes;
	REQUIRE(BindVerticesToBone(bytes.data(), bytes.size(), 2, kBannerDesc, 5));
	for (std::size_t index = 0; index < 2; ++index) {
		std::uint16_t weights[4];
		std::memcpy(weights, bytes.data() + index * kStride + 32, sizeof(weights));
		CHECK(weights[0] == 0x3C00);
		CHECK(weights[1] == 0);
		CHECK(weights[2] == 0);
		CHECK(weights[3] == 0);
		const std::uint8_t indices[4] = { 5, 0, 0, 0 };
		CHECK(std::memcmp(bytes.data() + index * kStride + 40, indices, sizeof(indices)) == 0);
		CHECK(std::memcmp(bytes.data() + index * kStride, before.data() + index * kStride, 32) == 0);
	}
}

TEST_CASE("Edits refuse a stream that does not fit or lacks the attribute", "[skinvertexedit]")
{
	std::vector<std::uint8_t> bytes = BannerVertices(2);
	CHECK_FALSE(OffsetVertexPositions(bytes.data(), bytes.size() - 1, 2, kBannerDesc, {}));
	CHECK_FALSE(OffsetVertexPositions(nullptr, bytes.size(), 2, kBannerDesc, {}));
	constexpr std::uint64_t kUnskinned = kBannerDesc & ~(0x7ull << 48);
	CHECK_FALSE(BindVerticesToBone(bytes.data(), bytes.size(), 2, kUnskinned, 0));
	CHECK_FALSE(BindVerticesToBone(bytes.data(), bytes.size(), 3, kBannerDesc, 0));
	CHECK_FALSE(BindVerticesToBone(nullptr, bytes.size(), 2, kBannerDesc, 0));
}
