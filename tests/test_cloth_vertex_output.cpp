// Host-level tests for ClothVertexOutput on a WARP device: the per-vertex particle mapping, the inverse skin
// transform, untouched vertex bytes, bytes past the vertices and an out-of-range particle index.

#include "Globals.h"
#include "Utils/D3D.h"
#include "d3d/ClothVertexOutput.h"
#include "d3d/SolverBuffers.h"
#include "shader_cache_dir.h"
#include "smp/ClothNormals.h"
#include "smp/ClothXpbdGpu.h"
#include "smp/GpuViews.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <d3d11.h>
#include <wrl/client.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

using namespace SmpPhysics;
using Catch::Approx;
using Microsoft::WRL::ComPtr;

namespace
{
	constexpr std::uint32_t kStride = 44;
	constexpr std::size_t kVertices = 5;
	constexpr std::size_t kTrailingBytes = 20;

	struct WarpDevice
	{
		ComPtr<ID3D11Device> device;
		ComPtr<ID3D11DeviceContext> context;

		WarpDevice()
		{
			const D3D_FEATURE_LEVEL levels[] = { D3D_FEATURE_LEVEL_11_0 };
			REQUIRE(D3D11CreateDevice(nullptr, D3D_DRIVER_TYPE_WARP, nullptr, 0, levels, 1, D3D11_SDK_VERSION,
						device.GetAddressOf(), nullptr, context.GetAddressOf()) == S_OK);
			globals::d3d::device = device.Get();
			globals::d3d::context = context.Get();
			logger::GetSink() = [](logger::Level, const std::string& a_message) { std::cerr << a_message << '\n'; };
			Util::SetShaderRoot(std::filesystem::path(SMPPHYSICS_SHADER_DIR).wstring());
			Util::SetShaderCacheDir(TestShaderCacheDir());
		}

		~WarpDevice()
		{
			globals::d3d::device = nullptr;
			globals::d3d::context = nullptr;
		}
	};

	std::vector<std::uint8_t> VertexStream()
	{
		std::vector<std::uint8_t> bytes(kVertices * kStride + kTrailingBytes, 0xAB);
		for (std::size_t index = 0; index < kVertices; ++index) {
			const float position[3] = { 1.0f + static_cast<float>(index), -2.0f * static_cast<float>(index), 0.5f * static_cast<float>(index) };
			std::memcpy(bytes.data() + index * kStride, position, sizeof(position));
		}
		return bytes;
	}

	std::vector<ClothGpu::Particle> Particles()
	{
		std::vector<ClothGpu::Particle> particles(3);
		const float positions[3][3] = { { 1.0f, 2.0f, 3.0f }, { -4.0f, 5.0f, 6.0f }, { 7.0f, -8.0f, 9.0f } };
		for (std::size_t index = 0; index < particles.size(); ++index) {
			for (std::size_t axis = 0; axis < 3; ++axis)
				particles[index].position[axis] = positions[index][axis];
		}
		return particles;
	}

	std::array<float, 12> RotationAndTranslationInverse()
	{
		constexpr float kAngle = 0.6f;
		constexpr float kTx = 10.0f;
		constexpr float kTy = -5.0f;
		constexpr float kTz = 3.0f;
		const float c = std::cos(kAngle);
		const float s = std::sin(kAngle);
		return { c, s, 0.0f, -(c * kTx + s * kTy), -s, c, 0.0f, -(-s * kTx + c * kTy), 0.0f, 0.0f, 1.0f, -kTz };
	}

	std::array<float, 3> TransformPoint(const std::array<float, 12>& a_rows, const float (&a_point)[3])
	{
		return { a_rows[0] * a_point[0] + a_rows[1] * a_point[1] + a_rows[2] * a_point[2] + a_rows[3],
			a_rows[4] * a_point[0] + a_rows[5] * a_point[1] + a_rows[6] * a_point[2] + a_rows[7],
			a_rows[8] * a_point[0] + a_rows[9] * a_point[1] + a_rows[10] * a_point[2] + a_rows[11] };
	}

	std::vector<std::uint8_t> ReadBuffer(ID3D11Buffer* a_buffer, std::uint32_t a_bytes)
	{
		Buffer staging(StagingBufferDesc(a_bytes), nullptr, "SmpPhysics::test clothout readback");
		globals::d3d::context->CopyResource(staging.resource.get(), a_buffer);
		D3D11_MAPPED_SUBRESOURCE mapped{};
		REQUIRE(globals::d3d::context->Map(staging.resource.get(), 0, D3D11_MAP_READ, 0, &mapped) == S_OK);
		std::vector<std::uint8_t> bytes(a_bytes);
		std::memcpy(bytes.data(), mapped.pData, a_bytes);
		globals::d3d::context->Unmap(staging.resource.get(), 0);
		return bytes;
	}

	constexpr std::uint64_t kBannerDesc = 0x7B0008765040Bull;
	constexpr std::uint32_t kFrameUvOffset = 16;
	constexpr std::uint32_t kFrameNormalOffset = 20;
	constexpr std::uint32_t kFrameTangentOffset = 24;

	struct SheetMesh
	{
		std::vector<Vec3> restPositions;
		std::vector<std::array<std::uint32_t, 3>> triangles;
		std::vector<std::array<float, 2>> uvs;
	};

	SheetMesh GridMesh(std::size_t a_columns, std::size_t a_rows)
	{
		SheetMesh mesh;
		for (std::size_t row = 0; row < a_rows; ++row) {
			for (std::size_t column = 0; column < a_columns; ++column) {
				mesh.restPositions.push_back({ static_cast<float>(column), static_cast<float>(row), 0.0f });
				mesh.uvs.push_back({ 0.5f * static_cast<float>(column), 0.5f * static_cast<float>(row) });
			}
		}
		for (std::size_t row = 0; row + 1 < a_rows; ++row) {
			for (std::size_t column = 0; column + 1 < a_columns; ++column) {
				const std::uint32_t topLeft = static_cast<std::uint32_t>(row * a_columns + column);
				const std::uint32_t topRight = topLeft + 1u;
				const std::uint32_t bottomLeft = static_cast<std::uint32_t>((row + 1) * a_columns + column);
				const std::uint32_t bottomRight = bottomLeft + 1u;
				mesh.triangles.push_back({ topLeft, topRight, bottomLeft });
				mesh.triangles.push_back({ topRight, bottomRight, bottomLeft });
			}
		}
		return mesh;
	}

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

	void WriteRestFrameBytes(std::uint8_t* a_vertex, const Vec3& a_position, const std::array<float, 2>& a_uv)
	{
		std::memcpy(a_vertex, &a_position, sizeof(a_position));
		const float tangentX = 1.0f;
		std::memcpy(a_vertex + 12, &tangentX, sizeof(tangentX));
		const std::uint16_t u = HalfBits(a_uv[0]);
		const std::uint16_t v = HalfBits(a_uv[1]);
		std::memcpy(a_vertex + kFrameUvOffset, &u, sizeof(u));
		std::memcpy(a_vertex + kFrameUvOffset + sizeof(u), &v, sizeof(v));
		a_vertex[kFrameNormalOffset] = PackUnitByte(0.0f);
		a_vertex[kFrameNormalOffset + 1] = PackUnitByte(0.0f);
		a_vertex[kFrameNormalOffset + 2] = PackUnitByte(1.0f);
		a_vertex[kFrameNormalOffset + 3] = PackUnitByte(0.0f);
		a_vertex[kFrameTangentOffset] = PackUnitByte(0.0f);
		a_vertex[kFrameTangentOffset + 1] = PackUnitByte(1.0f);
		a_vertex[kFrameTangentOffset + 2] = PackUnitByte(0.0f);
		a_vertex[kFrameTangentOffset + 3] = PackUnitByte(0.0f);
	}

	std::vector<std::uint8_t> SheetStream(const SheetMesh& a_mesh)
	{
		std::vector<std::uint8_t> bytes(a_mesh.restPositions.size() * kStride + kTrailingBytes, 0xAB);
		for (std::size_t index = 0; index < a_mesh.restPositions.size(); ++index)
			WriteRestFrameBytes(bytes.data() + index * kStride, a_mesh.restPositions[index], a_mesh.uvs[index]);
		return bytes;
	}

	std::vector<Vec3> DeformedPositions(const std::vector<Vec3>& a_rest)
	{
		std::vector<Vec3> deformed;
		deformed.reserve(a_rest.size());
		for (const Vec3& point : a_rest) {
			const float z = 0.35f * point.x * point.x + 0.2f * point.y + 0.15f * point.x * point.y;
			deformed.push_back({ point.x * 1.1f + 0.2f * point.y, point.y * 0.9f, z });
		}
		return deformed;
	}

	std::array<float, 12> IdentityRows()
	{
		return { 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f };
	}

	std::array<float, 12> TranslationRows()
	{
		return { 1.0f, 0.0f, 0.0f, 10.0f, 0.0f, 1.0f, 0.0f, -5.0f, 0.0f, 0.0f, 1.0f, 3.0f };
	}

	std::array<float, 12> RotationScaleRows()
	{
		constexpr float kAngle = 0.7f;
		const float c = std::cos(kAngle);
		const float s = std::sin(kAngle);
		constexpr float kScaleX = 2.0f;
		constexpr float kScaleY = 0.5f;
		constexpr float kScaleZ = 1.5f;
		return { c * kScaleX, -s * kScaleY, 0.0f, 10.0f, s * kScaleX, c * kScaleY, 0.0f, -5.0f, 0.0f, 0.0f, kScaleZ, 3.0f };
	}

	std::array<float, 12> ReflectedRows()
	{
		constexpr float kAngle = -0.4f;
		const float c = std::cos(kAngle);
		const float s = std::sin(kAngle);
		return { c * -1.5f, -s * 0.75f, 0.0f, 4.0f, s * -1.5f, c * 0.75f, 0.0f, -2.0f, 0.0f, 0.0f, 1.25f, 1.0f };
	}

	Vec3 TransformVector(const std::array<float, 12>& a_rows, const Vec3& a_value)
	{
		return { a_rows[0] * a_value.x + a_rows[1] * a_value.y + a_rows[2] * a_value.z,
			a_rows[4] * a_value.x + a_rows[5] * a_value.y + a_rows[6] * a_value.z,
			a_rows[8] * a_value.x + a_rows[9] * a_value.y + a_rows[10] * a_value.z };
	}

	std::vector<std::uint32_t> IdentityMap(std::size_t a_count)
	{
		std::vector<std::uint32_t> map(a_count);
		for (std::size_t index = 0; index < a_count; ++index)
			map[index] = static_cast<std::uint32_t>(index);
		return map;
	}

	std::vector<ClothGpu::Particle> PoolParticles(const std::vector<Vec3>& a_positions, std::uint32_t a_offset, std::size_t a_extra)
	{
		std::vector<ClothGpu::Particle> pool(a_offset + a_positions.size() + a_extra);
		for (ClothGpu::Particle& particle : pool) {
			for (std::size_t axis = 0; axis < 3; ++axis)
				particle.position[axis] = 100.0f;
		}
		for (std::size_t index = 0; index < a_positions.size(); ++index) {
			pool[a_offset + index].position[0] = a_positions[index].x;
			pool[a_offset + index].position[1] = a_positions[index].y;
			pool[a_offset + index].position[2] = a_positions[index].z;
		}
		return pool;
	}

	void CheckFramesBytes(const std::vector<std::uint8_t>& a_read, std::size_t a_vertex, const ClothFrame& a_world, const std::array<float, 12>& a_rows)
	{
		const Vec3 normal = Normalized(TransformVector(a_rows, a_world.normal));
		const Vec3 tangent = Normalized(TransformVector(a_rows, a_world.tangent));
		const Vec3 bitangent = Normalized(TransformVector(a_rows, a_world.bitangent));
		const std::uint8_t* read = a_read.data() + a_vertex * kStride;
		float tangentX = 0.0f;
		std::memcpy(&tangentX, read + 12, sizeof(tangentX));
		CHECK(tangentX == Approx(tangent.x).margin(1e-3f));
		const std::uint8_t expectedNormal[4] = { PackUnitByte(normal.x), PackUnitByte(normal.y), PackUnitByte(normal.z), PackUnitByte(tangent.y) };
		const std::uint8_t expectedTangent[4] = { PackUnitByte(bitangent.x), PackUnitByte(bitangent.y), PackUnitByte(bitangent.z),
			PackUnitByte(tangent.z) };
		for (std::size_t byte = 0; byte < 4; ++byte) {
			const int normalDelta = static_cast<int>(read[kFrameNormalOffset + byte]) - static_cast<int>(expectedNormal[byte]);
			const int tangentDelta = static_cast<int>(read[kFrameTangentOffset + byte]) - static_cast<int>(expectedTangent[byte]);
			CHECK(std::abs(normalDelta) <= 1);
			CHECK(std::abs(tangentDelta) <= 1);
		}
	}
}

TEST_CASE("The cloth output pass writes each vertex where its particle is transformed to", "[smpphysics][clothout]")
{
	WarpDevice gpu;
	const std::vector<std::uint8_t> stream = VertexStream();
	const std::vector<ClothGpu::Particle> particles = Particles();
	const std::vector<std::uint32_t> vertexToParticle{ 0, 1, 2, 0, 1 };
	const std::array<float, 12> inverse = RotationAndTranslationInverse();

	auto particleBuffer = MakeStatic(particles, "SmpPhysics::test clothout particles");
	ClothVertexOutput output;
	std::string reason;
	INFO("reason: " << reason);
	std::unique_ptr<ClothVertexOutput::Target> target = output.CreateTarget(stream, kStride, 0, vertexToParticle, reason);
	REQUIRE(target);
	REQUIRE(target->Buffer() != nullptr);
	REQUIRE(output.Dispatch(*target, particleBuffer->srv.get(), 0u, static_cast<std::uint32_t>(particles.size()), inverse));

	const std::uint32_t bytes = static_cast<std::uint32_t>(stream.size());
	const std::vector<std::uint8_t> read = ReadBuffer(target->Buffer(), bytes);
	for (std::size_t vertex = 0; vertex < kVertices; ++vertex) {
		const std::uint32_t particle = vertexToParticle[vertex];
		const std::array<float, 3> expected = TransformPoint(inverse, particles[particle].position);
		float position[3]{};
		std::memcpy(position, read.data() + vertex * kStride, sizeof(position));
		INFO("vertex " << vertex << " particle " << particle);
		CHECK(position[0] == Approx(expected[0]).margin(1e-3f));
		CHECK(position[1] == Approx(expected[1]).margin(1e-3f));
		CHECK(position[2] == Approx(expected[2]).margin(1e-3f));
		CHECK(std::memcmp(read.data() + vertex * kStride + 12, stream.data() + vertex * kStride + 12, kStride - 12) == 0);
	}
	CHECK(std::memcmp(read.data() + kVertices * kStride, stream.data() + kVertices * kStride, kTrailingBytes) == 0);
}

TEST_CASE("A cloth vertex mapped past the particle count keeps its stored position", "[smpphysics][clothout]")
{
	WarpDevice gpu;
	const std::vector<std::uint8_t> stream = VertexStream();
	const std::vector<ClothGpu::Particle> particles = Particles();
	const std::vector<std::uint32_t> vertexToParticle{ 0, 1, 2, 0, 9 };
	const std::array<float, 12> inverse = RotationAndTranslationInverse();

	auto particleBuffer = MakeStatic(particles, "SmpPhysics::test clothout particles");
	ClothVertexOutput output;
	std::string reason;
	INFO("reason: " << reason);
	std::unique_ptr<ClothVertexOutput::Target> target = output.CreateTarget(stream, kStride, 0, vertexToParticle, reason);
	REQUIRE(target);
	REQUIRE(output.Dispatch(*target, particleBuffer->srv.get(), 0u, static_cast<std::uint32_t>(particles.size()), inverse));

	const std::uint32_t bytes = static_cast<std::uint32_t>(stream.size());
	const std::vector<std::uint8_t> read = ReadBuffer(target->Buffer(), bytes);
	for (std::size_t vertex = 0; vertex < kVertices; ++vertex) {
		const std::uint32_t particle = vertexToParticle[vertex];
		if (particle >= particles.size()) {
			CHECK(std::memcmp(read.data() + vertex * kStride, stream.data() + vertex * kStride, kStride) == 0);
			continue;
		}
		const std::array<float, 3> expected = TransformPoint(inverse, particles[particle].position);
		float position[3]{};
		std::memcpy(position, read.data() + vertex * kStride, sizeof(position));
		CHECK(position[0] == Approx(expected[0]).margin(1e-3f));
		CHECK(position[1] == Approx(expected[1]).margin(1e-3f));
		CHECK(position[2] == Approx(expected[2]).margin(1e-3f));
	}
	CHECK(std::memcmp(read.data() + kVertices * kStride, stream.data() + kVertices * kStride, kTrailingBytes) == 0);
}

TEST_CASE("The cloth output pass reads a claim at a nonzero pool offset and stays inside its range", "[smpphysics][clothout]")
{
	WarpDevice gpu;
	const std::vector<std::uint8_t> stream = VertexStream();
	const std::vector<ClothGpu::Particle> claimParticles = Particles();
	const std::vector<std::uint32_t> vertexToParticle{ 0, 1, 2, 0, 1 };
	const std::array<float, 12> inverse = RotationAndTranslationInverse();

	constexpr std::uint32_t kPoolOffset = 2;
	constexpr std::size_t kPoolCount = 7;
	std::vector<ClothGpu::Particle> pool(kPoolCount);
	const float garbage[kPoolCount][3] = { { 100.0f, 100.0f, 100.0f }, { -100.0f, -100.0f, -100.0f }, {}, {}, {}, { 99.0f, 99.0f, 99.0f }, { -99.0f, -99.0f, -99.0f } };
	for (std::size_t index = 0; index < kPoolCount; ++index) {
		for (std::size_t axis = 0; axis < 3; ++axis)
			pool[index].position[axis] = garbage[index][axis];
	}
	for (std::size_t index = 0; index < claimParticles.size(); ++index) {
		for (std::size_t axis = 0; axis < 3; ++axis)
			pool[kPoolOffset + index].position[axis] = claimParticles[index].position[axis];
	}

	auto claimBuffer = MakeStatic(claimParticles, "SmpPhysics::test clothout claim particles");
	auto poolBuffer = MakeStatic(pool, "SmpPhysics::test clothout pool particles");
	ClothVertexOutput output;
	std::string reason;
	INFO("reason: " << reason);
	std::unique_ptr<ClothVertexOutput::Target> claimTarget = output.CreateTarget(stream, kStride, 0, vertexToParticle, reason);
	REQUIRE(claimTarget);
	std::unique_ptr<ClothVertexOutput::Target> poolTarget = output.CreateTarget(stream, kStride, 0, vertexToParticle, reason);
	REQUIRE(poolTarget);
	REQUIRE(output.Dispatch(*claimTarget, claimBuffer->srv.get(), 0u, static_cast<std::uint32_t>(claimParticles.size()), inverse));
	REQUIRE(output.Dispatch(*poolTarget, poolBuffer->srv.get(), kPoolOffset, static_cast<std::uint32_t>(claimParticles.size()), inverse));

	const std::uint32_t bytes = static_cast<std::uint32_t>(stream.size());
	const std::vector<std::uint8_t> claimRead = ReadBuffer(claimTarget->Buffer(), bytes);
	const std::vector<std::uint8_t> poolRead = ReadBuffer(poolTarget->Buffer(), bytes);
	CHECK(std::memcmp(poolRead.data(), claimRead.data(), claimRead.size()) == 0);
	CHECK(std::memcmp(poolRead.data() + kVertices * kStride, stream.data() + kVertices * kStride, kTrailingBytes) == 0);

	const std::vector<std::uint32_t> outOfRangeMap{ 0, 1, 2, 0, 3 };
	std::unique_ptr<ClothVertexOutput::Target> outOfRangeTarget = output.CreateTarget(stream, kStride, 0, outOfRangeMap, reason);
	REQUIRE(outOfRangeTarget);
	REQUIRE(output.Dispatch(*outOfRangeTarget, poolBuffer->srv.get(), kPoolOffset, static_cast<std::uint32_t>(claimParticles.size()), inverse));
	const std::vector<std::uint8_t> outOfRangeRead = ReadBuffer(outOfRangeTarget->Buffer(), bytes);
	CHECK(std::memcmp(outOfRangeRead.data() + 4 * kStride, stream.data() + 4 * kStride, kStride) == 0);
	for (std::size_t vertex = 0; vertex < kVertices - 1; ++vertex) {
		float position[3]{};
		std::memcpy(position, outOfRangeRead.data() + vertex * kStride, sizeof(position));
		float expected[3]{};
		std::memcpy(expected, claimRead.data() + vertex * kStride, sizeof(expected));
		CHECK(position[0] == Approx(expected[0]).margin(1e-6f));
		CHECK(position[1] == Approx(expected[1]).margin(1e-6f));
		CHECK(position[2] == Approx(expected[2]).margin(1e-6f));
	}
	CHECK(std::memcmp(outOfRangeRead.data() + kVertices * kStride, stream.data() + kVertices * kStride, kTrailingBytes) == 0);
}

TEST_CASE("The cloth frames pass matches the CPU oracle for a deformed sheet at a pool offset", "[smpphysics][clothout]")
{
	WarpDevice gpu;
	const SheetMesh mesh = GridMesh(3, 3);
	const std::vector<std::uint8_t> stream = SheetStream(mesh);
	const std::vector<std::uint32_t> vertexToParticle = IdentityMap(mesh.restPositions.size());
	const std::vector<Vec3> deformed = DeformedPositions(mesh.restPositions);
	constexpr std::uint32_t kPoolOffset = 2;
	constexpr std::size_t kPoolExtra = 3;
	const std::vector<ClothGpu::Particle> pool = PoolParticles(deformed, kPoolOffset, kPoolExtra);
	auto poolBuffer = MakeStatic(pool, "SmpPhysics::test clothout frame pool");

	ClothFrameLayout layout;
	std::string layoutReason;
	REQUIRE(ReadClothFrameLayout(kBannerDesc, layout, layoutReason));
	const std::vector<ClothFrameVertex> restFrames = ReadClothRestFrames(stream.data(), stream.size(), mesh.restPositions.size(), layout);
	REQUIRE(restFrames.size() == mesh.restPositions.size());
	ClothFrameInputs inputs;
	inputs.vertexCount = static_cast<std::uint32_t>(mesh.restPositions.size());
	inputs.triangles = &mesh.triangles;
	inputs.vertexToParticle = &vertexToParticle;
	inputs.particles = &deformed;
	inputs.particleCount = static_cast<std::uint32_t>(deformed.size());
	inputs.restFrames = &restFrames;
	const std::vector<ClothFrame> expectedWorld = ComputeClothFrames(inputs);

	ClothVertexOutput output;
	std::string reason;
	ClothVertexOutput::FrameInput frameInput{ &mesh.triangles, &restFrames, kBannerDesc };
	std::unique_ptr<ClothVertexOutput::Target> target = output.CreateTarget(stream, kStride, 0, vertexToParticle, reason, &frameInput);
	INFO("reason: " << reason << " framesReason: " << (target ? target->FramesReason() : std::string{}));
	REQUIRE(target);
	REQUIRE(target->HasFrames());
	REQUIRE(output.FramesAvailable());
	const std::uint32_t bytes = static_cast<std::uint32_t>(stream.size());

	const std::array<std::array<float, 12>, 3> cases{ IdentityRows(), RotationScaleRows(), ReflectedRows() };
	std::vector<std::uint8_t> identityRead;
	for (const std::array<float, 12>& rows : cases) {
		REQUIRE(output.Dispatch(*target, poolBuffer->srv.get(), kPoolOffset, static_cast<std::uint32_t>(deformed.size()), rows));
		const std::vector<std::uint8_t> read = ReadBuffer(target->Buffer(), bytes);
		for (std::size_t vertex = 0; vertex < mesh.restPositions.size(); ++vertex) {
			INFO("vertex " << vertex);
			REQUIRE(expectedWorld[vertex].usable);
			CheckFramesBytes(read, vertex, expectedWorld[vertex], rows);
			const float point[3] = { deformed[vertex].x, deformed[vertex].y, deformed[vertex].z };
			const std::array<float, 3> expectedPosition = TransformPoint(rows, point);
			float position[3]{};
			std::memcpy(position, read.data() + vertex * kStride, sizeof(position));
			CHECK(position[0] == Approx(expectedPosition[0]).margin(1e-3f));
			CHECK(position[1] == Approx(expectedPosition[1]).margin(1e-3f));
			CHECK(position[2] == Approx(expectedPosition[2]).margin(1e-3f));
		}
		CHECK(std::memcmp(read.data() + mesh.restPositions.size() * kStride,
				  stream.data() + mesh.restPositions.size() * kStride, kTrailingBytes) == 0);
		if (identityRead.empty())
			identityRead = read;
	}

	REQUIRE(output.Dispatch(*target, poolBuffer->srv.get(), kPoolOffset, static_cast<std::uint32_t>(deformed.size()), TranslationRows()));
	const std::vector<std::uint8_t> translationRead = ReadBuffer(target->Buffer(), bytes);
	for (std::size_t vertex = 0; vertex < mesh.restPositions.size(); ++vertex) {
		INFO("vertex " << vertex);
		CHECK(std::memcmp(translationRead.data() + vertex * kStride + 12, identityRead.data() + vertex * kStride + 12, 4) == 0);
		CHECK(std::memcmp(translationRead.data() + vertex * kStride + kFrameNormalOffset,
				  identityRead.data() + vertex * kStride + kFrameNormalOffset, 8) == 0);
	}
}

TEST_CASE("The cloth frames pass leaves unusable vertices' frame bytes unchanged", "[smpphysics][clothout]")
{
	WarpDevice gpu;
	SheetMesh mesh;
	mesh.restPositions = { { 0.0f, 0.0f, 0.0f }, { 1.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }, { 4.0f, 4.0f, 0.0f } };
	mesh.uvs = { { 0.0f, 0.0f }, { 0.0f, 0.0f }, { 0.0f, 0.0f }, { 1.0f, 1.0f } };
	mesh.triangles = { { 0, 1, 2 } };
	const std::vector<std::uint8_t> stream = SheetStream(mesh);
	const std::vector<Vec3> deformed{ { 0.4f, 0.2f, 0.1f }, { 1.3f, 0.1f, -0.2f }, { 0.1f, 1.4f, 0.3f }, { 4.2f, 4.1f, 0.5f } };
	const std::vector<std::uint32_t> vertexToParticle = IdentityMap(mesh.restPositions.size());
	constexpr std::uint32_t kPoolOffset = 1;
	const std::vector<ClothGpu::Particle> pool = PoolParticles(deformed, kPoolOffset, 2);
	auto poolBuffer = MakeStatic(pool, "SmpPhysics::test clothout unusable pool");

	ClothFrameLayout layout;
	std::string layoutReason;
	REQUIRE(ReadClothFrameLayout(kBannerDesc, layout, layoutReason));
	const std::vector<ClothFrameVertex> restFrames = ReadClothRestFrames(stream.data(), stream.size(), mesh.restPositions.size(), layout);
	ClothFrameInputs inputs;
	inputs.vertexCount = static_cast<std::uint32_t>(mesh.restPositions.size());
	inputs.triangles = &mesh.triangles;
	inputs.vertexToParticle = &vertexToParticle;
	inputs.particles = &deformed;
	inputs.particleCount = static_cast<std::uint32_t>(deformed.size());
	inputs.restFrames = &restFrames;
	const std::vector<ClothFrame> expected = ComputeClothFrames(inputs);
	for (std::size_t vertex = 0; vertex < mesh.restPositions.size(); ++vertex)
		REQUIRE_FALSE(expected[vertex].usable);

	ClothVertexOutput output;
	std::string reason;
	ClothVertexOutput::FrameInput frameInput{ &mesh.triangles, &restFrames, kBannerDesc };
	std::unique_ptr<ClothVertexOutput::Target> target = output.CreateTarget(stream, kStride, 0, vertexToParticle, reason, &frameInput);
	REQUIRE(target);
	REQUIRE(target->HasFrames());
	const std::array<float, 12> rows = RotationScaleRows();
	REQUIRE(output.Dispatch(*target, poolBuffer->srv.get(), kPoolOffset, static_cast<std::uint32_t>(deformed.size()), rows));
	const std::vector<std::uint8_t> read = ReadBuffer(target->Buffer(), static_cast<std::uint32_t>(stream.size()));
	for (std::size_t vertex = 0; vertex < mesh.restPositions.size(); ++vertex) {
		INFO("vertex " << vertex);
		const float point[3] = { deformed[vertex].x, deformed[vertex].y, deformed[vertex].z };
		const std::array<float, 3> expectedPosition = TransformPoint(rows, point);
		float position[3]{};
		std::memcpy(position, read.data() + vertex * kStride, sizeof(position));
		CHECK(position[0] == Approx(expectedPosition[0]).margin(1e-3f));
		CHECK(position[1] == Approx(expectedPosition[1]).margin(1e-3f));
		CHECK(position[2] == Approx(expectedPosition[2]).margin(1e-3f));
		CHECK(std::memcmp(read.data() + vertex * kStride + 12, stream.data() + vertex * kStride + 12, kStride - 12) == 0);
	}
	CHECK(std::memcmp(read.data() + mesh.restPositions.size() * kStride,
			  stream.data() + mesh.restPositions.size() * kStride, kTrailingBytes) == 0);
}

TEST_CASE("A cloth layout without normals produces no frame writes and still runs positions", "[smpphysics][clothout]")
{
	WarpDevice gpu;
	const SheetMesh mesh = GridMesh(2, 2);
	const std::vector<std::uint8_t> stream = SheetStream(mesh);
	const std::vector<std::uint32_t> vertexToParticle = IdentityMap(mesh.restPositions.size());
	const std::vector<Vec3> deformed = DeformedPositions(mesh.restPositions);
	constexpr std::uint32_t kPoolOffset = 1;
	const std::vector<ClothGpu::Particle> pool = PoolParticles(deformed, kPoolOffset, 2);
	auto poolBuffer = MakeStatic(pool, "SmpPhysics::test clothout no normal pool");

	ClothFrameLayout layout;
	std::string layoutReason;
	REQUIRE(ReadClothFrameLayout(kBannerDesc, layout, layoutReason));
	const std::vector<ClothFrameVertex> restFrames = ReadClothRestFrames(stream.data(), stream.size(), mesh.restPositions.size(), layout);
	const std::uint64_t noNormalDesc = kBannerDesc & ~(std::uint64_t{ 1 } << (44u + 3u));

	ClothVertexOutput output;
	std::string reason;
	ClothVertexOutput::FrameInput frameInput{ &mesh.triangles, &restFrames, noNormalDesc };
	std::unique_ptr<ClothVertexOutput::Target> target = output.CreateTarget(stream, kStride, 0, vertexToParticle, reason, &frameInput);
	REQUIRE(target);
	CHECK_FALSE(target->HasFrames());
	CHECK_FALSE(target->FramesReason().empty());
	const std::array<float, 12> rows = RotationScaleRows();
	REQUIRE(output.Dispatch(*target, poolBuffer->srv.get(), kPoolOffset, static_cast<std::uint32_t>(deformed.size()), rows));
	const std::vector<std::uint8_t> read = ReadBuffer(target->Buffer(), static_cast<std::uint32_t>(stream.size()));
	for (std::size_t vertex = 0; vertex < mesh.restPositions.size(); ++vertex) {
		INFO("vertex " << vertex);
		const float point[3] = { deformed[vertex].x, deformed[vertex].y, deformed[vertex].z };
		const std::array<float, 3> expectedPosition = TransformPoint(rows, point);
		float position[3]{};
		std::memcpy(position, read.data() + vertex * kStride, sizeof(position));
		CHECK(position[0] == Approx(expectedPosition[0]).margin(1e-3f));
		CHECK(position[1] == Approx(expectedPosition[1]).margin(1e-3f));
		CHECK(position[2] == Approx(expectedPosition[2]).margin(1e-3f));
		CHECK(std::memcmp(read.data() + vertex * kStride + 12, stream.data() + vertex * kStride + 12, kStride - 12) == 0);
	}
	CHECK(std::memcmp(read.data() + mesh.restPositions.size() * kStride,
			  stream.data() + mesh.restPositions.size() * kStride, kTrailingBytes) == 0);
}

TEST_CASE("A declined cloth frame layout still draws positions through the cloth output pass", "[smpphysics][clothout]")
{
	WarpDevice gpu;
	const SheetMesh mesh = GridMesh(2, 2);
	const std::vector<std::uint8_t> stream = SheetStream(mesh);
	const std::vector<std::uint32_t> vertexToParticle = IdentityMap(mesh.restPositions.size());
	const std::vector<Vec3> deformed = DeformedPositions(mesh.restPositions);
	constexpr std::uint32_t kPoolOffset = 2;
	const std::vector<ClothGpu::Particle> pool = PoolParticles(deformed, kPoolOffset, 1);
	auto poolBuffer = MakeStatic(pool, "SmpPhysics::test clothout declined pool");

	ClothFrameLayout layout;
	std::string layoutReason;
	REQUIRE(ReadClothFrameLayout(kBannerDesc, layout, layoutReason));
	const std::vector<ClothFrameVertex> restFrames = ReadClothRestFrames(stream.data(), stream.size(), mesh.restPositions.size(), layout);
	std::vector<std::array<std::uint32_t, 3>> triangles = mesh.triangles;
	triangles.push_back({ 0, 1, static_cast<std::uint32_t>(mesh.restPositions.size()) });

	ClothVertexOutput output;
	std::string reason;
	ClothVertexOutput::FrameInput frameInput{ &triangles, &restFrames, kBannerDesc };
	std::unique_ptr<ClothVertexOutput::Target> target = output.CreateTarget(stream, kStride, 0, vertexToParticle, reason, &frameInput);
	REQUIRE(target);
	CHECK_FALSE(target->HasFrames());
	CHECK_FALSE(target->FramesReason().empty());
	const std::array<float, 12> rows = RotationScaleRows();
	REQUIRE(output.Dispatch(*target, poolBuffer->srv.get(), kPoolOffset, static_cast<std::uint32_t>(deformed.size()), rows));
	const std::vector<std::uint8_t> read = ReadBuffer(target->Buffer(), static_cast<std::uint32_t>(stream.size()));
	for (std::size_t vertex = 0; vertex < mesh.restPositions.size(); ++vertex) {
		INFO("vertex " << vertex);
		const float point[3] = { deformed[vertex].x, deformed[vertex].y, deformed[vertex].z };
		const std::array<float, 3> expectedPosition = TransformPoint(rows, point);
		float position[3]{};
		std::memcpy(position, read.data() + vertex * kStride, sizeof(position));
		CHECK(position[0] == Approx(expectedPosition[0]).margin(1e-3f));
		CHECK(position[1] == Approx(expectedPosition[1]).margin(1e-3f));
		CHECK(position[2] == Approx(expectedPosition[2]).margin(1e-3f));
		CHECK(std::memcmp(read.data() + vertex * kStride + 12, stream.data() + vertex * kStride + 12, kStride - 12) == 0);
	}
	CHECK(std::memcmp(read.data() + mesh.restPositions.size() * kStride,
			  stream.data() + mesh.restPositions.size() * kStride, kTrailingBytes) == 0);
}
