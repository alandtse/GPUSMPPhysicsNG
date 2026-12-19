// Host-level tests for ClothVertexOutput on a WARP device: the per-vertex particle mapping, the inverse skin
// transform, untouched vertex bytes, bytes past the vertices and an out-of-range particle index.

#include "Globals.h"
#include "Utils/D3D.h"
#include "d3d/ClothVertexOutput.h"
#include "d3d/SolverBuffers.h"
#include "shader_cache_dir.h"
#include "smp/ClothXpbdGpu.h"
#include "smp/GpuViews.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <d3d11.h>
#include <wrl/client.h>

#include <array>
#include <cmath>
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
