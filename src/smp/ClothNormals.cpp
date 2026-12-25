// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#include "ClothNormals.h"

#include "Utils/SkinVertexBlock.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace SmpPhysics
{
	namespace
	{
		constexpr float kUvDeterminantEpsilon = 1e-12f;
		constexpr std::uint32_t kVertexAttributeSlots = 10;

		[[nodiscard]] bool IsZero(const Vec3& a_value) noexcept
		{
			return a_value.x == 0.0f && a_value.y == 0.0f && a_value.z == 0.0f;
		}

		[[nodiscard]] bool RangeOverlaps(std::uint32_t a_begin, std::uint32_t a_end, std::uint32_t a_otherBegin, std::uint32_t a_otherEnd) noexcept
		{
			return a_begin < a_otherEnd && a_otherBegin < a_end;
		}
	}

	float UnpackUnitByte(std::uint8_t a_byte) noexcept
	{
		return static_cast<float>(a_byte) / 255.0f * 2.0f - 1.0f;
	}

	std::uint8_t PackUnitByte(float a_value) noexcept
	{
		if (!std::isfinite(a_value))
			return 128u;
		const float clamped = std::clamp(a_value, -1.0f, 1.0f);
		const float scaled = std::floor((clamped * 0.5f + 0.5f) * 255.0f + 0.5f);
		return static_cast<std::uint8_t>(std::clamp(scaled, 0.0f, 255.0f));
	}

	bool ValidateClothFrameLayout(std::uint64_t a_desc, const ClothFrameLayout& a_layout, std::string& a_reason) noexcept
	{
		if (VertexAttributeOffset(a_desc, VertexAttribute::Position) == SIZE_MAX) {
			a_reason = "the cloth vertex layout has no position";
			return false;
		}
		if (VertexAttributeOffset(a_desc, VertexAttribute::TexCoord0) == SIZE_MAX) {
			a_reason = "the cloth vertex layout has no texture coordinates";
			return false;
		}
		if (VertexAttributeOffset(a_desc, VertexAttribute::Normal) == SIZE_MAX) {
			a_reason = "the cloth vertex layout has no normal";
			return false;
		}
		if (VertexAttributeOffset(a_desc, VertexAttribute::Tangent) == SIZE_MAX) {
			a_reason = "the cloth vertex layout has no tangent";
			return false;
		}
		if (a_layout.stride == 0 || a_layout.stride % 4u != 0 || a_layout.positionOffset % 4u != 0 ||
			a_layout.normalOffset % 4u != 0 || a_layout.tangentOffset % 4u != 0 || a_layout.uvOffset % 4u != 0) {
			a_reason = "the cloth vertex layout is not 4-byte aligned";
			return false;
		}
		if (a_layout.stride < 16u || a_layout.positionOffset > a_layout.stride - 16u || a_layout.stride < 4u ||
			a_layout.normalOffset > a_layout.stride - 4u || a_layout.tangentOffset > a_layout.stride - 4u ||
			a_layout.uvOffset > a_layout.stride - 4u) {
			a_reason = "the cloth vertex attribute lies past its stride";
			return false;
		}

		std::uint32_t nextOffset = 0xFFFFFFFFu;
		for (std::uint32_t slot = 0; slot < kVertexAttributeSlots; ++slot) {
			const std::size_t offset = VertexAttributeOffset(a_desc, static_cast<VertexAttribute>(slot));
			if (offset == SIZE_MAX || offset > 0xFFFFFFFFu)
				continue;
			const auto value = static_cast<std::uint32_t>(offset);
			if (value > a_layout.positionOffset && value < nextOffset)
				nextOffset = value;
		}
		if (nextOffset != a_layout.positionOffset + 16u) {
			a_reason = "the cloth vertex position is not 16 bytes";
			return false;
		}

		const std::uint32_t positionEnd = a_layout.positionOffset + 16u;
		const std::uint32_t normalEnd = a_layout.normalOffset + 4u;
		const std::uint32_t tangentEnd = a_layout.tangentOffset + 4u;
		const std::uint32_t uvEnd = a_layout.uvOffset + 4u;
		if (RangeOverlaps(a_layout.positionOffset, positionEnd, a_layout.normalOffset, normalEnd) ||
			RangeOverlaps(a_layout.positionOffset, positionEnd, a_layout.tangentOffset, tangentEnd) ||
			RangeOverlaps(a_layout.positionOffset, positionEnd, a_layout.uvOffset, uvEnd) ||
			RangeOverlaps(a_layout.normalOffset, normalEnd, a_layout.tangentOffset, tangentEnd) ||
			RangeOverlaps(a_layout.normalOffset, normalEnd, a_layout.uvOffset, uvEnd) ||
			RangeOverlaps(a_layout.tangentOffset, tangentEnd, a_layout.uvOffset, uvEnd)) {
			a_reason = "the cloth vertex attributes overlap";
			return false;
		}
		return true;
	}

	bool ReadClothFrameLayout(std::uint64_t a_desc, ClothFrameLayout& a_layout, std::string& a_reason) noexcept
	{
		const auto offsetOf = [a_desc](VertexAttribute a_attribute) noexcept -> std::uint32_t {
			const std::size_t offset = VertexAttributeOffset(a_desc, a_attribute);
			return offset == SIZE_MAX ? 0u : static_cast<std::uint32_t>(offset);
		};
		a_layout = {};
		a_layout.stride = VertexStride(a_desc);
		a_layout.positionOffset = offsetOf(VertexAttribute::Position);
		a_layout.normalOffset = offsetOf(VertexAttribute::Normal);
		a_layout.tangentOffset = offsetOf(VertexAttribute::Tangent);
		a_layout.uvOffset = offsetOf(VertexAttribute::TexCoord0);
		return ValidateClothFrameLayout(a_desc, a_layout, a_reason);
	}

	std::vector<ClothFrameVertex> ReadClothRestFrames(const std::uint8_t* a_vertexBytes, std::size_t a_byteCount,
		std::size_t a_vertexCount, const ClothFrameLayout& a_layout) noexcept
	{
		std::vector<ClothFrameVertex> frames;
		if (!a_vertexBytes || a_layout.stride == 0 || a_vertexCount > a_byteCount / a_layout.stride)
			return frames;
		if (a_layout.positionOffset > a_layout.stride || a_layout.stride - a_layout.positionOffset < 16u ||
			a_layout.normalOffset > a_layout.stride || a_layout.stride - a_layout.normalOffset < 4u ||
			a_layout.tangentOffset > a_layout.stride || a_layout.stride - a_layout.tangentOffset < 4u ||
			a_layout.uvOffset > a_layout.stride || a_layout.stride - a_layout.uvOffset < 4u)
			return frames;
		frames.resize(a_vertexCount);
		for (std::size_t index = 0; index < a_vertexCount; ++index) {
			const std::uint8_t* vertex = a_vertexBytes + index * a_layout.stride;
			std::uint16_t halfU = 0;
			std::uint16_t halfV = 0;
			std::memcpy(&halfU, vertex + a_layout.uvOffset, sizeof(halfU));
			std::memcpy(&halfV, vertex + a_layout.uvOffset + sizeof(halfU), sizeof(halfV));
			ClothFrameVertex& frame = frames[index];
			frame.u = Util::HalfToFloat(halfU);
			frame.v = Util::HalfToFloat(halfV);

			const std::uint8_t* normal = vertex + a_layout.normalOffset;
			const std::uint8_t* tangent = vertex + a_layout.tangentOffset;
			float positionW = 0.0f;
			std::memcpy(&positionW, vertex + a_layout.positionOffset + 12, sizeof(positionW));
			const Vec3 normal0{ UnpackUnitByte(normal[0]), UnpackUnitByte(normal[1]), UnpackUnitByte(normal[2]) };
			const Vec3 tangent0{ positionW, UnpackUnitByte(normal[3]), UnpackUnitByte(tangent[3]) };
			const Vec3 bitangent0{ UnpackUnitByte(tangent[0]), UnpackUnitByte(tangent[1]), UnpackUnitByte(tangent[2]) };
			const float handednessDot = Dot(Cross(normal0, tangent0), bitangent0);
			frame.handedness = !std::isfinite(handednessDot) || handednessDot == 0.0f ? 1.0f : (handednessDot < 0.0f ? -1.0f : 1.0f);
		}
		return frames;
	}

	ClothFrameAdjacency BuildClothFrameAdjacency(std::uint32_t a_vertexCount,
		const std::vector<std::array<std::uint32_t, 3>>& a_triangles)
	{
		ClothFrameAdjacency adjacency;
		if (a_vertexCount == 0xFFFFFFFFu)
			return adjacency;
		adjacency.vertexTriStart.assign(static_cast<std::size_t>(a_vertexCount) + 1u, 0u);
		for (const std::array<std::uint32_t, 3>& corners : a_triangles) {
			if (corners[0] >= a_vertexCount || corners[1] >= a_vertexCount || corners[2] >= a_vertexCount)
				continue;
			++adjacency.vertexTriStart[corners[0] + 1u];
			++adjacency.vertexTriStart[corners[1] + 1u];
			++adjacency.vertexTriStart[corners[2] + 1u];
		}
		for (std::uint32_t vertex = 0; vertex < a_vertexCount; ++vertex)
			adjacency.vertexTriStart[vertex + 1u] += adjacency.vertexTriStart[vertex];
		adjacency.vertexTris.resize(adjacency.vertexTriStart[a_vertexCount]);
		std::vector<std::uint32_t> cursor(adjacency.vertexTriStart.begin(), adjacency.vertexTriStart.end() - 1);
		for (std::size_t triangle = 0; triangle < a_triangles.size(); ++triangle) {
			const std::array<std::uint32_t, 3>& corners = a_triangles[triangle];
			if (corners[0] >= a_vertexCount || corners[1] >= a_vertexCount || corners[2] >= a_vertexCount)
				continue;
			const auto index = static_cast<std::uint32_t>(triangle);
			adjacency.vertexTris[cursor[corners[0]]++] = index;
			adjacency.vertexTris[cursor[corners[1]]++] = index;
			adjacency.vertexTris[cursor[corners[2]]++] = index;
		}
		return adjacency;
	}

	std::vector<ClothFrame> ComputeClothFrames(const ClothFrameInputs& a_inputs)
	{
		std::vector<ClothFrame> frames(a_inputs.vertexCount);
		if (!a_inputs.triangles || !a_inputs.vertexToParticle || !a_inputs.particles || !a_inputs.restFrames)
			return frames;
		const std::vector<std::array<std::uint32_t, 3>>& triangles = *a_inputs.triangles;
		const std::vector<std::uint32_t>& vertexToParticle = *a_inputs.vertexToParticle;
		const std::vector<Vec3>& particles = *a_inputs.particles;
		const std::vector<ClothFrameVertex>& restFrames = *a_inputs.restFrames;
		const ClothFrameAdjacency adjacency = BuildClothFrameAdjacency(a_inputs.vertexCount, triangles);
		if (adjacency.vertexTriStart.size() <= a_inputs.vertexCount)
			return frames;

		for (std::uint32_t vertex = 0; vertex < a_inputs.vertexCount; ++vertex) {
			if (vertex >= vertexToParticle.size() || vertex >= restFrames.size())
				continue;
			Vec3 normalSum{};
			Vec3 tangentSum{};
			for (std::uint32_t slot = adjacency.vertexTriStart[vertex]; slot < adjacency.vertexTriStart[vertex + 1u]; ++slot) {
				const std::array<std::uint32_t, 3>& corners = triangles[adjacency.vertexTris[slot]];
				if (corners[0] >= vertexToParticle.size() || corners[1] >= vertexToParticle.size() || corners[2] >= vertexToParticle.size() ||
					corners[0] >= restFrames.size() || corners[1] >= restFrames.size() || corners[2] >= restFrames.size())
					continue;
				const std::uint32_t particle0 = vertexToParticle[corners[0]];
				const std::uint32_t particle1 = vertexToParticle[corners[1]];
				const std::uint32_t particle2 = vertexToParticle[corners[2]];
				if (particle0 >= a_inputs.particleCount || particle1 >= a_inputs.particleCount || particle2 >= a_inputs.particleCount ||
					particle0 >= particles.size() || particle1 >= particles.size() || particle2 >= particles.size())
					continue;
				const Vec3& point0 = particles[particle0];
				const Vec3 delta1 = particles[particle1] - point0;
				const Vec3 delta2 = particles[particle2] - point0;
				normalSum = normalSum + Cross(delta1, delta2);

				const ClothFrameVertex& uv0 = restFrames[corners[0]];
				const ClothFrameVertex& uv1 = restFrames[corners[1]];
				const ClothFrameVertex& uv2 = restFrames[corners[2]];
				const float du1 = uv1.u - uv0.u;
				const float dv1 = uv1.v - uv0.v;
				const float du2 = uv2.u - uv0.u;
				const float dv2 = uv2.v - uv0.v;
				const float det = du1 * dv2 - du2 * dv1;
				if (!(std::fabs(det) > kUvDeterminantEpsilon) || !std::isfinite(det))
					continue;
				const float sign = det < 0.0f ? -1.0f : 1.0f;
				tangentSum = tangentSum + (delta1 * dv2 - delta2 * dv1) * sign;
			}
			if (!IsFiniteVector(normalSum))
				continue;
			const Vec3 normal = Normalized(normalSum);
			if (IsZero(normal) || !IsFiniteVector(normal))
				continue;
			if (!IsFiniteVector(tangentSum))
				continue;
			const Vec3 tangent = Normalized(tangentSum - normal * Dot(normal, tangentSum));
			if (IsZero(tangent) || !IsFiniteVector(tangent))
				continue;
			ClothFrame& frame = frames[vertex];
			frame.normal = normal;
			frame.tangent = tangent;
			frame.bitangent = Cross(normal, tangent) * restFrames[vertex].handedness;
			frame.usable = true;
		}
		return frames;
	}
}
