// Unit tests for the cloth frame oracle: unit-byte packing, frame layout gating, rest-frame decoding,
// triangle adjacency and the per-vertex normal, U tangent and V bitangent of a deformed mesh.

#include "smp/ClothNormals.h"
#include "smp/SkinVertexEdit.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

using namespace SmpPhysics;
using Catch::Approx;

namespace
{
	constexpr std::uint32_t kAbsent = 0xFFFFFFFFu;

	std::uint64_t MakeDesc(std::uint32_t a_stride, std::array<std::uint32_t, 7> a_offsets)
	{
		std::uint64_t desc = static_cast<std::uint64_t>((a_stride / 4u) & 0xFu);
		for (std::uint32_t slot = 0; slot < a_offsets.size(); ++slot) {
			if (a_offsets[slot] == kAbsent)
				continue;
			desc |= std::uint64_t{ 1 } << (44u + slot);
			desc |= static_cast<std::uint64_t>((a_offsets[slot] / 4u) & 0xFu) << (4u + 4u * slot);
		}
		return desc;
	}

	std::vector<ClothFrameVertex> Frames(std::size_t a_count, float a_handedness = 1.0f)
	{
		std::vector<ClothFrameVertex> frames(a_count);
		for (ClothFrameVertex& frame : frames)
			frame.handedness = a_handedness;
		return frames;
	}

	std::vector<std::uint32_t> IdentityMap(std::size_t a_count)
	{
		std::vector<std::uint32_t> map(a_count);
		for (std::size_t index = 0; index < a_count; ++index)
			map[index] = static_cast<std::uint32_t>(index);
		return map;
	}

	ClothFrameInputs MakeInputs(std::uint32_t a_vertexCount, const std::vector<std::array<std::uint32_t, 3>>& a_triangles,
		const std::vector<std::uint32_t>& a_map, const std::vector<Vec3>& a_particles, const std::vector<ClothFrameVertex>& a_frames)
	{
		ClothFrameInputs inputs;
		inputs.vertexCount = a_vertexCount;
		inputs.triangles = &a_triangles;
		inputs.vertexToParticle = &a_map;
		inputs.particles = &a_particles;
		inputs.particleCount = static_cast<std::uint32_t>(a_particles.size());
		inputs.restFrames = &a_frames;
		return inputs;
	}

	constexpr std::uint64_t kBannerDesc = 0x7B0008765040Bull;
	constexpr std::uint32_t kBannerStride = 44;
	constexpr std::uint32_t kBannerUv = 16;
	constexpr std::uint32_t kBannerNormal = 20;
	constexpr std::uint32_t kBannerTangent = 24;

	std::uint16_t HalfBits(float a_value)
	{
		if (a_value == 0.0f)
			return 0x0000u;
		if (a_value == 0.5f)
			return 0x3800u;
		if (a_value == 1.0f)
			return 0x3C00u;
		if (a_value == -1.0f)
			return 0xBC00u;
		return 0x0000u;
	}

	void WriteFloat(std::uint8_t* a_at, float a_value)
	{
		std::memcpy(a_at, &a_value, sizeof(a_value));
	}

	void WriteHalf(std::uint8_t* a_at, float a_value)
	{
		const std::uint16_t bits = HalfBits(a_value);
		std::memcpy(a_at, &bits, sizeof(bits));
	}

	void WriteQuadRestBytes(std::vector<std::uint8_t>& a_bytes, const std::array<Vec3, 4>& a_positions, const std::array<std::array<float, 2>, 4>& a_uvs)
	{
		a_bytes.assign(4 * kBannerStride, 0);
		for (std::size_t index = 0; index < 4; ++index) {
			std::uint8_t* vertex = a_bytes.data() + index * kBannerStride;
			WriteFloat(vertex, a_positions[index].x);
			WriteFloat(vertex + 4, a_positions[index].y);
			WriteFloat(vertex + 8, a_positions[index].z);
			WriteFloat(vertex + 12, 1.0f);
			WriteHalf(vertex + kBannerUv, a_uvs[index][0]);
			WriteHalf(vertex + kBannerUv + 2, a_uvs[index][1]);
			vertex[kBannerNormal] = PackUnitByte(0.0f);
			vertex[kBannerNormal + 1] = PackUnitByte(0.0f);
			vertex[kBannerNormal + 2] = PackUnitByte(1.0f);
			vertex[kBannerNormal + 3] = PackUnitByte(0.0f);
			vertex[kBannerTangent] = PackUnitByte(0.0f);
			vertex[kBannerTangent + 1] = PackUnitByte(1.0f);
			vertex[kBannerTangent + 2] = PackUnitByte(0.0f);
			vertex[kBannerTangent + 3] = PackUnitByte(0.0f);
		}
	}
}

TEST_CASE("Unit bytes pack and unpack within one step", "[clothnormals]")
{
	for (const float value : { -1.0f, -0.5f, 0.0f, 0.5f, 1.0f }) {
		const std::uint8_t byte = PackUnitByte(value);
		REQUIRE(std::fabs(UnpackUnitByte(byte) - value) <= 1.0f / 255.0f + 1e-6f);
	}
	CHECK(PackUnitByte(-2.0f) == 0);
	CHECK(PackUnitByte(2.0f) == 255);
	CHECK(UnpackUnitByte(0) == Approx(-1.0f));
	CHECK(UnpackUnitByte(255) == Approx(1.0f));
}

TEST_CASE("A flat sheet gives its winding normal and the UV tangent directions", "[clothnormals]")
{
	const std::vector<Vec3> positions{ { 0.0f, 0.0f, 0.0f }, { 1.0f, 0.0f, 0.0f }, { 1.0f, 1.0f, 0.0f }, { 0.0f, 1.0f, 0.0f } };
	const std::vector<std::array<std::uint32_t, 3>> triangles{ { 0, 1, 2 }, { 0, 2, 3 } };
	const std::vector<std::uint32_t> map = IdentityMap(positions.size());

	std::vector<ClothFrameVertex> frames = Frames(positions.size());
	frames[0].u = 0.0f;
	frames[0].v = 0.0f;
	frames[1].u = 1.0f;
	frames[1].v = 0.0f;
	frames[2].u = 1.0f;
	frames[2].v = 1.0f;
	frames[3].u = 0.0f;
	frames[3].v = 1.0f;
	const std::vector<ClothFrame> result = ComputeClothFrames(MakeInputs(static_cast<std::uint32_t>(positions.size()), triangles, map, positions, frames));
	for (std::size_t vertex = 0; vertex < positions.size(); ++vertex) {
		REQUIRE(result[vertex].usable);
		CHECK(result[vertex].normal.x == Approx(0.0f).margin(1e-5f));
		CHECK(result[vertex].normal.y == Approx(0.0f).margin(1e-5f));
		CHECK(result[vertex].normal.z == Approx(1.0f).margin(1e-5f));
		CHECK(result[vertex].tangent.x == Approx(1.0f).margin(1e-5f));
		CHECK(result[vertex].tangent.y == Approx(0.0f).margin(1e-5f));
		CHECK(result[vertex].tangent.z == Approx(0.0f).margin(1e-5f));
		CHECK(result[vertex].bitangent.x == Approx(0.0f).margin(1e-5f));
		CHECK(result[vertex].bitangent.y == Approx(1.0f).margin(1e-5f));
		CHECK(result[vertex].bitangent.z == Approx(0.0f).margin(1e-5f));
	}

	std::vector<ClothFrameVertex> swapped = Frames(positions.size());
	swapped[0].u = 0.0f;
	swapped[0].v = 0.0f;
	swapped[1].u = 0.0f;
	swapped[1].v = 1.0f;
	swapped[2].u = 1.0f;
	swapped[2].v = 1.0f;
	swapped[3].u = 1.0f;
	swapped[3].v = 0.0f;
	const std::vector<ClothFrame> swappedResult = ComputeClothFrames(MakeInputs(static_cast<std::uint32_t>(positions.size()), triangles, map, positions, swapped));
	for (std::size_t vertex = 0; vertex < positions.size(); ++vertex) {
		REQUIRE(swappedResult[vertex].usable);
		CHECK(swappedResult[vertex].normal.z == Approx(1.0f).margin(1e-5f));
		CHECK(swappedResult[vertex].tangent.x == Approx(0.0f).margin(1e-5f));
		CHECK(swappedResult[vertex].tangent.y == Approx(1.0f).margin(1e-5f));
		CHECK(swappedResult[vertex].tangent.z == Approx(0.0f).margin(1e-5f));
	}
}

TEST_CASE("A 90-degree fold gives crease normals that bisect the two faces", "[clothnormals]")
{
	const std::vector<Vec3> positions{ { 0.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }, { 1.0f, 0.0f, 0.0f },
		{ 1.0f, 1.0f, 0.0f }, { 0.0f, 0.0f, 1.0f }, { 0.0f, 1.0f, 1.0f } };
	const std::vector<std::array<std::uint32_t, 3>> triangles{ { 0, 2, 3 }, { 0, 3, 1 }, { 0, 1, 5 }, { 0, 5, 4 } };
	const std::vector<std::uint32_t> map = IdentityMap(positions.size());
	std::vector<ClothFrameVertex> frames = Frames(positions.size());
	const float us[6] = { 0.0f, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f };
	const float vs[6] = { 0.0f, 1.0f, 0.0f, 1.0f, 0.0f, 1.0f };
	for (std::size_t index = 0; index < positions.size(); ++index) {
		frames[index].u = us[index];
		frames[index].v = vs[index];
	}
	const std::vector<ClothFrame> result = ComputeClothFrames(MakeInputs(static_cast<std::uint32_t>(positions.size()), triangles, map, positions, frames));
	const float bisector = 0.70710677f;
	for (const std::size_t vertex : { std::size_t{ 0 }, std::size_t{ 1 } }) {
		REQUIRE(result[vertex].usable);
		CHECK(result[vertex].normal.x == Approx(bisector).margin(1e-5f));
		CHECK(result[vertex].normal.y == Approx(0.0f).margin(1e-5f));
		CHECK(result[vertex].normal.z == Approx(bisector).margin(1e-5f));
	}
	REQUIRE(result[2].usable);
	CHECK(result[2].normal.z == Approx(1.0f).margin(1e-5f));
	REQUIRE(result[4].usable);
	CHECK(result[4].normal.x == Approx(1.0f).margin(1e-5f));
}

TEST_CASE("A mirrored rest handedness flips only the bitangent", "[clothnormals]")
{
	const std::vector<Vec3> positions{ { 0.0f, 0.0f, 0.0f }, { 1.0f, 0.0f, 0.0f }, { 1.0f, 1.0f, 0.0f }, { 0.0f, 1.0f, 0.0f } };
	const std::vector<std::array<std::uint32_t, 3>> triangles{ { 0, 1, 2 }, { 0, 2, 3 } };
	const std::vector<std::uint32_t> map = IdentityMap(positions.size());
	std::vector<ClothFrameVertex> frames = Frames(positions.size(), 1.0f);
	std::vector<ClothFrameVertex> mirrored = Frames(positions.size(), -1.0f);
	const std::array<std::array<float, 2>, 4> uvs{ { { 0.0f, 0.0f }, { 1.0f, 0.0f }, { 1.0f, 1.0f }, { 0.0f, 1.0f } } };
	for (std::size_t index = 0; index < positions.size(); ++index) {
		frames[index].u = uvs[index][0];
		frames[index].v = uvs[index][1];
		mirrored[index].u = uvs[index][0];
		mirrored[index].v = uvs[index][1];
	}
	const std::vector<ClothFrame> result = ComputeClothFrames(MakeInputs(static_cast<std::uint32_t>(positions.size()), triangles, map, positions, frames));
	const std::vector<ClothFrame> mirroredResult = ComputeClothFrames(MakeInputs(static_cast<std::uint32_t>(positions.size()), triangles, map, positions, mirrored));
	for (std::size_t vertex = 0; vertex < positions.size(); ++vertex) {
		REQUIRE(result[vertex].usable);
		REQUIRE(mirroredResult[vertex].usable);
		CHECK(mirroredResult[vertex].normal.x == Approx(result[vertex].normal.x).margin(1e-5f));
		CHECK(mirroredResult[vertex].normal.y == Approx(result[vertex].normal.y).margin(1e-5f));
		CHECK(mirroredResult[vertex].normal.z == Approx(result[vertex].normal.z).margin(1e-5f));
		CHECK(mirroredResult[vertex].tangent.x == Approx(result[vertex].tangent.x).margin(1e-5f));
		CHECK(mirroredResult[vertex].tangent.y == Approx(result[vertex].tangent.y).margin(1e-5f));
		CHECK(mirroredResult[vertex].tangent.z == Approx(result[vertex].tangent.z).margin(1e-5f));
		CHECK(mirroredResult[vertex].bitangent.x == Approx(-result[vertex].bitangent.x).margin(1e-5f));
		CHECK(mirroredResult[vertex].bitangent.y == Approx(-result[vertex].bitangent.y).margin(1e-5f));
		CHECK(mirroredResult[vertex].bitangent.z == Approx(-result[vertex].bitangent.z).margin(1e-5f));
	}
}

TEST_CASE("A sliver or degenerate UV triangle is skipped and only makes a vertex unusable when it is alone", "[clothnormals]")
{
	const std::vector<Vec3> positions{ { 0.0f, 0.0f, 0.0f }, { 1.0f, 0.0f, 0.0f }, { 1.0f, 1.0f, 0.0f }, { 0.0f, 1.0f, 0.0f } };
	const std::vector<std::uint32_t> map = IdentityMap(positions.size());
	std::vector<ClothFrameVertex> frames = Frames(positions.size());
	frames[0].u = 0.0f;
	frames[0].v = 0.0f;
	frames[1].u = 1.0f;
	frames[1].v = 0.0f;
	frames[2].u = 1.0f;
	frames[2].v = 1.0f;
	frames[3].u = 0.5f;
	frames[3].v = 0.5f + 1e-13f;
	const std::vector<std::array<std::uint32_t, 3>> sliver{ { 0, 1, 2 }, { 0, 2, 3 } };
	const std::vector<std::array<std::uint32_t, 3>> goodOnly{ { 0, 1, 2 } };
	const std::vector<ClothFrame> withSliver = ComputeClothFrames(MakeInputs(static_cast<std::uint32_t>(positions.size()), sliver, map, positions, frames));
	const std::vector<ClothFrame> withoutSliver = ComputeClothFrames(MakeInputs(static_cast<std::uint32_t>(positions.size()), goodOnly, map, positions, frames));
	for (std::size_t vertex = 0; vertex < 3; ++vertex) {
		REQUIRE(withSliver[vertex].usable);
		REQUIRE(withoutSliver[vertex].usable);
		CHECK(withSliver[vertex].normal.x == Approx(withoutSliver[vertex].normal.x).margin(1e-5f));
		CHECK(withSliver[vertex].normal.y == Approx(withoutSliver[vertex].normal.y).margin(1e-5f));
		CHECK(withSliver[vertex].normal.z == Approx(withoutSliver[vertex].normal.z).margin(1e-5f));
		CHECK(withSliver[vertex].tangent.x == Approx(withoutSliver[vertex].tangent.x).margin(1e-5f));
		CHECK(withSliver[vertex].tangent.y == Approx(withoutSliver[vertex].tangent.y).margin(1e-5f));
		CHECK(withSliver[vertex].tangent.z == Approx(withoutSliver[vertex].tangent.z).margin(1e-5f));
		CHECK(withSliver[vertex].bitangent.x == Approx(withoutSliver[vertex].bitangent.x).margin(1e-5f));
		CHECK(withSliver[vertex].bitangent.y == Approx(withoutSliver[vertex].bitangent.y).margin(1e-5f));
		CHECK(withSliver[vertex].bitangent.z == Approx(withoutSliver[vertex].bitangent.z).margin(1e-5f));
	}
	CHECK_FALSE(withSliver[3].usable);

	std::vector<ClothFrameVertex> degenerate = Frames(4);
	degenerate[0].u = 0.0f;
	degenerate[0].v = 0.0f;
	degenerate[1].u = 1.0f;
	degenerate[1].v = 0.0f;
	degenerate[2].u = 0.0f;
	degenerate[2].v = 0.0f;
	degenerate[3].u = 0.0f;
	degenerate[3].v = 1.0f;
	const std::vector<Vec3> degeneratePositions{ { 0.0f, 0.0f, 0.0f }, { 1.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }, { 0.0f, 2.0f, 0.0f } };
	const std::vector<std::uint32_t> degenerateMap = IdentityMap(degeneratePositions.size());
	const std::vector<std::array<std::uint32_t, 3>> degenerateTriangles{ { 0, 1, 2 }, { 0, 1, 3 } };
	const std::vector<ClothFrame> mixed = ComputeClothFrames(MakeInputs(static_cast<std::uint32_t>(degeneratePositions.size()), degenerateTriangles, degenerateMap, degeneratePositions, degenerate));
	REQUIRE(mixed[0].usable);
	REQUIRE(mixed[1].usable);
	CHECK_FALSE(mixed[2].usable);
	REQUIRE(mixed[3].usable);

	const std::vector<std::array<std::uint32_t, 3>> onlyDegenerate{ { 0, 1, 2 } };
	const std::vector<ClothFrame> alone = ComputeClothFrames(MakeInputs(static_cast<std::uint32_t>(degeneratePositions.size()), onlyDegenerate, degenerateMap, degeneratePositions, degenerate));
	for (std::size_t vertex = 0; vertex < 3; ++vertex)
		CHECK_FALSE(alone[vertex].usable);
}

TEST_CASE("A triangle with an invalid particle is skipped and leaves only its valid neighbours usable", "[clothnormals]")
{
	const std::vector<Vec3> positions{ { 0.0f, 0.0f, 0.0f }, { 1.0f, 0.0f, 0.0f }, { 1.0f, 1.0f, 0.0f },
		{ 0.0f, 1.0f, 0.0f }, { 0.0f, 1.0f, 1.0f } };
	const std::vector<std::uint32_t> map{ 0, 1, 2, 3, kInvalidClothParticle };
	std::vector<ClothFrameVertex> frames = Frames(positions.size());
	const std::array<std::array<float, 2>, 5> uvs{ { { 0.0f, 0.0f }, { 1.0f, 0.0f }, { 1.0f, 1.0f }, { 0.0f, 1.0f }, { 0.0f, 1.0f } } };
	for (std::size_t index = 0; index < positions.size(); ++index) {
		frames[index].u = uvs[index][0];
		frames[index].v = uvs[index][1];
	}
	const std::vector<Vec3> particles(positions.begin(), positions.begin() + 4);
	const std::vector<std::array<std::uint32_t, 3>> triangles{ { 0, 1, 2 }, { 0, 3, 4 } };
	const std::vector<ClothFrame> result = ComputeClothFrames(MakeInputs(static_cast<std::uint32_t>(positions.size()), triangles, map, particles, frames));
	REQUIRE(result[0].usable);
	REQUIRE(result[1].usable);
	REQUIRE(result[2].usable);
	CHECK_FALSE(result[3].usable);
	CHECK_FALSE(result[4].usable);
	CHECK(result[0].normal.z == Approx(1.0f).margin(1e-5f));

	const std::vector<Vec3> singleParticle{ { 0.0f, 0.0f, 0.0f }, { 1.0f, 0.0f, 0.0f }, { 1.0f, 1.0f, 0.0f } };
	const std::vector<std::uint32_t> invalidMap{ 0, 1, kInvalidClothParticle };
	const std::vector<std::array<std::uint32_t, 3>> singleTriangle{ { 0, 1, 2 } };
	std::vector<ClothFrameVertex> singleFrames = Frames(3);
	singleFrames[0].u = 0.0f;
	singleFrames[0].v = 0.0f;
	singleFrames[1].u = 1.0f;
	singleFrames[1].v = 0.0f;
	singleFrames[2].u = 1.0f;
	singleFrames[2].v = 1.0f;
	const std::vector<ClothFrame> single = ComputeClothFrames(MakeInputs(3, singleTriangle, invalidMap, singleParticle, singleFrames));
	for (std::size_t vertex = 0; vertex < 3; ++vertex)
		CHECK_FALSE(single[vertex].usable);
}

TEST_CASE("Adjacency lists each vertex's incident triangles in CSR order and skips out-of-range triangles", "[clothnormals]")
{
	const std::vector<std::array<std::uint32_t, 3>> triangles{ { 0, 1, 2 }, { 1, 2, 3 }, { 0, 1, 9 } };
	const ClothFrameAdjacency adjacency = BuildClothFrameAdjacency(4, triangles);
	REQUIRE(adjacency.vertexTriStart.size() == 5);
	REQUIRE(adjacency.vertexTriStart[0] == 0);
	REQUIRE(adjacency.vertexTriStart[1] == 1);
	REQUIRE(adjacency.vertexTriStart[2] == 3);
	REQUIRE(adjacency.vertexTriStart[3] == 5);
	REQUIRE(adjacency.vertexTriStart[4] == 6);
	REQUIRE(adjacency.vertexTris == std::vector<std::uint32_t>{ 0, 0, 1, 0, 1, 1 });
}

TEST_CASE("Rest-pose frames recomputed from rest positions equal real-style rest bytes", "[clothnormals]")
{
	const std::array<Vec3, 4> positions{ Vec3{ 0.0f, 0.0f, 0.0f }, Vec3{ 1.0f, 0.0f, 0.0f }, Vec3{ 1.0f, 1.0f, 0.0f }, Vec3{ 0.0f, 1.0f, 0.0f } };
	const std::array<std::array<float, 2>, 4> uvs{ { { 0.0f, 0.0f }, { 1.0f, 0.0f }, { 1.0f, 1.0f }, { 0.0f, 1.0f } } };
	std::vector<std::uint8_t> bytes;
	WriteQuadRestBytes(bytes, positions, uvs);

	ClothFrameLayout layout;
	std::string reason;
	REQUIRE(ReadClothFrameLayout(kBannerDesc, layout, reason));
	REQUIRE(layout.stride == kBannerStride);
	REQUIRE(layout.positionOffset == 0);
	REQUIRE(layout.uvOffset == kBannerUv);
	REQUIRE(layout.normalOffset == kBannerNormal);
	REQUIRE(layout.tangentOffset == kBannerTangent);

	const std::vector<ClothFrameVertex> restFrames = ReadClothRestFrames(bytes.data(), bytes.size(), positions.size(), layout);
	REQUIRE(restFrames.size() == positions.size());
	for (std::size_t index = 0; index < positions.size(); ++index) {
		CHECK(restFrames[index].u == Approx(uvs[index][0]).margin(1e-5f));
		CHECK(restFrames[index].v == Approx(uvs[index][1]).margin(1e-5f));
		CHECK(restFrames[index].handedness == Approx(1.0f));
	}

	const std::vector<Vec3> particles(positions.begin(), positions.end());
	const std::vector<std::uint32_t> map = IdentityMap(positions.size());
	const std::vector<std::array<std::uint32_t, 3>> triangles{ { 0, 1, 2 }, { 0, 2, 3 } };
	const std::vector<ClothFrame> frames = ComputeClothFrames(MakeInputs(static_cast<std::uint32_t>(positions.size()), triangles, map, particles, restFrames));
	for (std::size_t index = 0; index < positions.size(); ++index) {
		REQUIRE(frames[index].usable);
		const std::uint8_t* vertex = bytes.data() + index * kBannerStride;
		float positionW = 0.0f;
		std::memcpy(&positionW, vertex + 12, sizeof(positionW));
		CHECK(frames[index].tangent.x == Approx(positionW).margin(2.0f / 255.0f));
		CHECK(frames[index].normal.x == Approx(UnpackUnitByte(vertex[kBannerNormal])).margin(2.0f / 255.0f));
		CHECK(frames[index].normal.y == Approx(UnpackUnitByte(vertex[kBannerNormal + 1])).margin(2.0f / 255.0f));
		CHECK(frames[index].normal.z == Approx(UnpackUnitByte(vertex[kBannerNormal + 2])).margin(2.0f / 255.0f));
		CHECK(frames[index].tangent.y == Approx(UnpackUnitByte(vertex[kBannerNormal + 3])).margin(2.0f / 255.0f));
		CHECK(frames[index].bitangent.x == Approx(UnpackUnitByte(vertex[kBannerTangent])).margin(2.0f / 255.0f));
		CHECK(frames[index].bitangent.y == Approx(UnpackUnitByte(vertex[kBannerTangent + 1])).margin(2.0f / 255.0f));
		CHECK(frames[index].bitangent.z == Approx(UnpackUnitByte(vertex[kBannerTangent + 2])).margin(2.0f / 255.0f));
		CHECK(frames[index].tangent.z == Approx(UnpackUnitByte(vertex[kBannerTangent + 3])).margin(2.0f / 255.0f));
	}
}

TEST_CASE("The frame layout gate accepts a 16-byte position and rejects unusable layouts", "[clothnormals]")
{
	ClothFrameLayout layout;
	std::string reason;
	CHECK(ReadClothFrameLayout(kBannerDesc, layout, reason));
	CHECK(reason.empty());
	CHECK(ValidateClothFrameLayout(kBannerDesc, ClothFrameLayout{ 44, 0, 20, 24, 16 }, reason));

	const std::uint64_t halfPosition = MakeDesc(36, { 0, 8, kAbsent, 12, 16, kAbsent, 20 });
	CHECK_FALSE(ReadClothFrameLayout(halfPosition, layout, reason));
	CHECK_FALSE(reason.empty());

	const std::uint64_t missingNormal = MakeDesc(44, { 0, 16, kAbsent, kAbsent, 24, 28, 32 });
	CHECK_FALSE(ReadClothFrameLayout(missingNormal, layout, reason));
	const std::uint64_t missingTangent = MakeDesc(44, { 0, 16, kAbsent, 20, kAbsent, 28, 32 });
	CHECK_FALSE(ReadClothFrameLayout(missingTangent, layout, reason));
	const std::uint64_t missingUv = MakeDesc(44, { 0, kAbsent, kAbsent, 20, 24, 28, 32 });
	CHECK_FALSE(ReadClothFrameLayout(missingUv, layout, reason));

	CHECK_FALSE(ValidateClothFrameLayout(kBannerDesc, ClothFrameLayout{ 44, 0, 20, 24, 17 }, reason));
	CHECK_FALSE(ValidateClothFrameLayout(kBannerDesc, ClothFrameLayout{ 44, 0, 20, 24, 23 }, reason));
	CHECK_FALSE(ValidateClothFrameLayout(kBannerDesc, ClothFrameLayout{ 44, 0, 24, 24, 16 }, reason));
	CHECK_FALSE(ValidateClothFrameLayout(kBannerDesc, ClothFrameLayout{ 44, 0, 12, 24, 16 }, reason));
}
