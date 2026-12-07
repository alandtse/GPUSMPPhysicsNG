// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#include "Utils/HavokTriangles.h"

#include "Utils/ActorUtils.h"
#include "Utils/ShapeSurvey.h"
#include "Utils/ShapeTriangles.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <iterator>
#include <limits>
#include <utility>

namespace Util::HavokTriangles
{
	namespace
	{
		constexpr float kHullPlaneTolerance = 0.1f;  ///< Havok units a convex hull vertex may lie off its plane.
		constexpr int kVerticesPerRecord = 4;
		constexpr std::size_t kScaledMoppOriginalCode = 0x70;  ///< hkScaledMoppBvTreeShape's pointer to the unscaled code, past hkpMoppBvTreeShape.

		CompressedMesh::Point ToPoint(const RE::hkVector4& a_vector)
		{
			alignas(16) float values[4];
			_mm_store_ps(values, a_vector.quad);
			return { values[0], values[1], values[2] };
		}

		std::array<float, 4> ToFloat4(const RE::hkVector4& a_vector)
		{
			alignas(16) float values[4];
			_mm_store_ps(values, a_vector.quad);
			return { values[0], values[1], values[2], values[3] };
		}

		CompressedMesh::QsTransform ToQs(const RE::hkQsTransform& a_transform)
		{
			alignas(16) float rotation[4];
			_mm_store_ps(rotation, a_transform.rotation.vec.quad);
			return { ToPoint(a_transform.translation), { rotation[0], rotation[1], rotation[2], rotation[3] }, ToPoint(a_transform.scale) };
		}

		bool HasNegativeScale(const CompressedMesh::QsTransform& a_transform)
		{
			return a_transform.scale[0] * a_transform.scale[1] * a_transform.scale[2] < 0.0f;
		}

		/** @brief Appends local triangles under a chunk or big-triangle transform, swapping two corners when it mirrors. */
		void AppendPlaced(std::vector<CompressedMesh::Point>& a_local, const CompressedMesh::QsTransform* a_transform,
			std::vector<CompressedMesh::Point>& a_out)
		{
			const bool mirrored = a_transform && HasNegativeScale(*a_transform);
			for (std::size_t at = 0; at + 2 < a_local.size(); at += 3) {
				CompressedMesh::Point a = a_local[at];
				CompressedMesh::Point b = a_local[at + 1];
				CompressedMesh::Point c = a_local[at + 2];
				if (a_transform) {
					a = CompressedMesh::Apply(*a_transform, a);
					b = CompressedMesh::Apply(*a_transform, b);
					c = CompressedMesh::Apply(*a_transform, c);
				}
				if (mirrored)
					std::swap(b, c);
				a_out.insert(a_out.end(), { a, b, c });
			}
			a_local.clear();
		}

		void MarkUnsupported(RE::hkpShapeType a_type, ShapeStats& a_stats)
		{
			++a_stats.unsupported;
			++a_stats.unsupportedTypes[static_cast<int>(a_type)];
		}

		void AppendConvexVertices(const RE::hkpConvexVerticesShape& a_shape, ShapeStats& a_stats, std::vector<CompressedMesh::Point>& a_out)
		{
			if (a_shape.planeEquations.empty()) {
				MarkUnsupported(RE::hkpShapeType::kConvexVertices, a_stats);
				return;
			}

			std::vector<CompressedMesh::Point> vertices;
			const std::size_t vertexCount = static_cast<std::size_t>(std::max(0, a_shape.numVertices));
			const std::size_t recordCount = (vertexCount + kVerticesPerRecord - 1) / kVerticesPerRecord;
			const std::size_t available = static_cast<std::size_t>(a_shape.rotatedVertices.size());
			vertices.reserve(vertexCount);
			for (std::size_t record = 0; record < recordCount && record < available; ++record) {
				const RE::hkFourTransposedPoints& transposed = a_shape.rotatedVertices[static_cast<int>(record)];
				alignas(16) float x[kVerticesPerRecord];
				alignas(16) float y[kVerticesPerRecord];
				alignas(16) float z[kVerticesPerRecord];
				_mm_store_ps(x, transposed.x.quad);
				_mm_store_ps(y, transposed.y.quad);
				_mm_store_ps(z, transposed.z.quad);
				for (int lane = 0; lane < kVerticesPerRecord; ++lane) {
					if (record * kVerticesPerRecord + lane >= vertexCount)
						break;
					vertices.push_back({ x[lane], y[lane], z[lane] });
				}
			}

			std::vector<std::array<float, 4>> planes;
			planes.reserve(static_cast<std::size_t>(a_shape.planeEquations.size()));
			for (const RE::hkVector4& plane : a_shape.planeEquations)
				planes.push_back(ToFloat4(plane));
			if (!ShapeTriangles::AppendHull(vertices, planes, a_shape.radius, kHullPlaneTolerance, a_out))
				MarkUnsupported(RE::hkpShapeType::kConvexVertices, a_stats);
		}

		void AppendBox(const RE::hkpBoxShape& a_shape, std::vector<CompressedMesh::Point>& a_out)
		{
			const CompressedMesh::Point half = ToPoint(a_shape.halfExtents);
			ShapeTriangles::AppendBox({ half[0] + a_shape.radius, half[1] + a_shape.radius, half[2] + a_shape.radius }, a_out);
		}

		/** @brief Appends a compressed mesh's triangles in the mesh's own frame, in havok units, three points each. */
		void AppendMeshTriangles(const RE::hkpCompressedMeshShape& a_mesh, std::vector<CompressedMesh::Point>& a_out)
		{
			const auto transformCount = static_cast<std::size_t>(a_mesh.transforms.size());
			const auto chunkCount = static_cast<std::size_t>(a_mesh.chunks.size());
			std::vector<CompressedMesh::Point> local;
			const auto place = [&](std::uint16_t a_transformIndex) {
				if (a_transformIndex < transformCount) {
					const CompressedMesh::QsTransform transform = ToQs(a_mesh.transforms[a_transformIndex]);
					AppendPlaced(local, &transform, a_out);
				} else {
					AppendPlaced(local, nullptr, a_out);
				}
			};

			for (const auto& chunk : a_mesh.chunks) {
				// A chunk that names another one is an instance of it: that chunk's geometry under this chunk's transform.
				const auto& source = chunk.reference < chunkCount ? a_mesh.chunks[chunk.reference] : chunk;
				CompressedMesh::DecodeChunk({ source.vertices.data(), static_cast<std::size_t>(source.vertices.size()) },
					{ source.indices.data(), static_cast<std::size_t>(source.indices.size()) },
					{ source.stripLengths.data(), static_cast<std::size_t>(source.stripLengths.size()) }, ToPoint(source.offset), a_mesh.error, local);
				place(chunk.transformIndex);
			}

			const auto bigVertexCount = static_cast<std::size_t>(a_mesh.bigVertices.size());
			for (const auto& triangle : a_mesh.bigTriangles) {
				if (triangle.a >= bigVertexCount || triangle.b >= bigVertexCount || triangle.c >= bigVertexCount)
					continue;
				local = { ToPoint(a_mesh.bigVertices[triangle.a]), ToPoint(a_mesh.bigVertices[triangle.b]), ToPoint(a_mesh.bigVertices[triangle.c]) };
				place(triangle.transformIndex);
			}
		}

		/** @brief The scale the engine applies to a MOPP's mesh: 1 unless it is the shape it makes for a scaled reference. */
		float ScaleOf(const RE::hkpMoppBvTreeShape& a_shape)
		{
			static const REL::Relocation<std::uintptr_t> scaled{ RE::VTABLE_hkScaledMoppBvTreeShape[0] };
			if (*reinterpret_cast<const std::uintptr_t*>(&a_shape) != scaled.address() || !a_shape.code)
				return 1.0f;
			const auto* original = *reinterpret_cast<const RE::hkpMoppCode* const*>(reinterpret_cast<const std::byte*>(&a_shape) + kScaledMoppOriginalCode);
			return original ? ShapeSurvey::MoppScale(ToFloat4(original->info.offset)[3], ToFloat4(a_shape.code->info.offset)[3]) : 1.0f;
		}

		void AppendShape(const RE::hkpShape& a_shape, int a_depth, ShapeStats& a_stats, std::vector<CompressedMesh::Point>& a_out)
		{
			if (a_depth > kMaxShapeDepth) {
				MarkUnsupported(a_shape.type, a_stats);
				return;
			}
			switch (a_shape.type) {
			case RE::hkpShapeType::kMOPP:
				{
					const auto& mopp = static_cast<const RE::hkpMoppBvTreeShape&>(a_shape);
					const std::size_t before = a_out.size();
					if (const auto* child = mopp.child.childShape)
						AppendShape(*child, a_depth + 1, a_stats, a_out);
					const float scale = ScaleOf(mopp);
					for (std::size_t at = before; at < a_out.size(); ++at)
						a_out[at] = { a_out[at][0] * scale, a_out[at][1] * scale, a_out[at][2] * scale };
					return;
				}
			case RE::hkpShapeType::kList:
				{
					const auto& list = static_cast<const RE::hkpListShape&>(a_shape);
					constexpr std::size_t kWordBits = std::numeric_limits<std::uint32_t>::digits;
					const std::size_t children = static_cast<std::size_t>(list.childInfo.size());
					for (std::size_t index = 0; index < children; ++index) {
						if (list.numDisabledChildren > 0 && index < std::size(list.enabledChildren) * kWordBits && (list.enabledChildren[index / kWordBits] & (1u << (index % kWordBits))) == 0)
							continue;
						if (const auto* child = list.childInfo[static_cast<int>(index)].shape)
							AppendShape(*child, a_depth + 1, a_stats, a_out);
					}
					return;
				}
			case RE::hkpShapeType::kCompressedMesh:
				AppendMeshTriangles(static_cast<const RE::hkpCompressedMeshShape&>(a_shape), a_out);
				return;
			case RE::hkpShapeType::kBox:
				AppendBox(static_cast<const RE::hkpBoxShape&>(a_shape), a_out);
				return;
			case RE::hkpShapeType::kConvexVertices:
				AppendConvexVertices(static_cast<const RE::hkpConvexVerticesShape&>(a_shape), a_stats, a_out);
				return;
			default:
				MarkUnsupported(a_shape.type, a_stats);
				return;
			}
		}
	}

	std::pair<std::array<float, 3>, std::array<float, 3>> GameBounds(const RE::hkpShape& a_shape, const RE::hkTransform& a_transform)
	{
		RE::hkAabb bounds;
		a_shape.GetAabbImpl(a_transform, 0.0f, bounds);
		const float scale = RE::bhkWorld::GetWorldScaleInverse();
		const auto scaled = [scale](const RE::hkVector4& a_vector) {
			const CompressedMesh::Point point = ToPoint(a_vector);
			return std::array<float, 3>{ point[0] * scale, point[1] * scale, point[2] * scale };
		};
		return { scaled(bounds.min), scaled(bounds.max) };
	}

	void AppendShapeTriangles(const RE::hkpShape& a_shape, const RE::hkTransform& a_transform, std::vector<CompressedMesh::Point>& a_out,
		ShapeStats& a_stats)
	{
		std::vector<CompressedMesh::Point> local;
		AppendShape(a_shape, 0, a_stats, local);
		a_out.reserve(a_out.size() + local.size());
		for (const CompressedMesh::Point& point : local) {
			const RE::NiPoint3 world = Util::TransformHavokPoint(a_transform, RE::hkVector4{ point[0], point[1], point[2], 0.0f });
			a_out.push_back({ world.x, world.y, world.z });
		}
	}
}
