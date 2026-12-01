// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#include "Utils/HavokShapeSurvey.h"

#include "Utils/ActorUtils.h"
#include "Utils/CompressedMesh.h"
#include "Utils/ObjectCapsule.h"
#include "Utils/ShapeSurvey.h"

#include <chrono>
#include <map>
#include <set>

namespace Util::HavokShapeSurvey
{
	namespace
	{
		constexpr float kCandidateRadius = 4000.0f;  ///< A wall or floor's origin can be far from the part of it beside the actor.
		constexpr float kChestHeight = 64.0f;
		constexpr int kMaxShapeDepth = 8;
		constexpr float kBoundsTolerance = 4.0f;               ///< Game units a decoded point may lie outside its shape's bounds: the shape's radius and rounding.
		constexpr std::size_t kScaledMoppOriginalCode = 0x70;  ///< hkScaledMoppBvTreeShape's pointer to the unscaled code, past hkpMoppBvTreeShape.

		struct Totals
		{
			std::map<std::string, std::size_t> leaves;
			std::size_t meshTriangles = 0;
			std::size_t meshConvexPieces = 0;
			std::size_t convexVertices = 0;
			std::size_t instancedChunks = 0;
			std::vector<CompressedMesh::Point> triangles;  ///< Decoded mesh triangles in world space, three points each; filled only when asked.
		};

		struct Placement
		{
			const RE::hkTransform* body = nullptr;  ///< Null when the triangles are not wanted.
			float scale = 1.0f;                     ///< Applied to a mesh's own points before the body's transform.
		};

		CompressedMesh::Point ToPoint(const RE::hkVector4& a_vector)
		{
			alignas(16) float values[4];
			_mm_store_ps(values, a_vector.quad);
			return { values[0], values[1], values[2] };
		}

		CompressedMesh::QsTransform ToQs(const RE::hkQsTransform& a_transform)
		{
			alignas(16) float rotation[4];
			_mm_store_ps(rotation, a_transform.rotation.vec.quad);
			return { ToPoint(a_transform.translation), { rotation[0], rotation[1], rotation[2], rotation[3] }, ToPoint(a_transform.scale) };
		}

		/** @brief Appends a compressed mesh's triangles in world space, in game units. */
		void DecodeMesh(const RE::hkpCompressedMeshShape& a_mesh, const Placement& a_placement, Totals& a_totals)
		{
			const auto transformCount = static_cast<std::size_t>(a_mesh.transforms.size());
			std::vector<CompressedMesh::Point> local;
			const auto flush = [&](std::uint16_t a_transformIndex) {
				for (CompressedMesh::Point point : local) {
					if (a_transformIndex < transformCount)
						point = CompressedMesh::Apply(ToQs(a_mesh.transforms[a_transformIndex]), point);
					const float scale = a_placement.scale;
					const RE::NiPoint3 world = Util::TransformHavokPoint(*a_placement.body, RE::hkVector4{ point[0] * scale, point[1] * scale, point[2] * scale, 0.0f });
					a_totals.triangles.push_back({ world.x, world.y, world.z });
				}
				local.clear();
			};
			const auto chunkCount = static_cast<std::size_t>(a_mesh.chunks.size());
			for (const auto& chunk : a_mesh.chunks) {
				// A chunk that names another one is an instance of it: that chunk's geometry under this chunk's transform.
				const auto& source = chunk.reference < chunkCount ? a_mesh.chunks[chunk.reference] : chunk;
				a_totals.instancedChunks += &source != &chunk ? 1 : 0;
				CompressedMesh::DecodeChunk({ source.vertices.data(), static_cast<std::size_t>(source.vertices.size()) }, { source.indices.data(), static_cast<std::size_t>(source.indices.size()) },
					{ source.stripLengths.data(), static_cast<std::size_t>(source.stripLengths.size()) }, ToPoint(source.offset), a_mesh.error, local);
				flush(chunk.transformIndex);
			}
			const auto bigVertexCount = static_cast<std::size_t>(a_mesh.bigVertices.size());
			for (const auto& triangle : a_mesh.bigTriangles) {
				if (triangle.a >= bigVertexCount || triangle.b >= bigVertexCount || triangle.c >= bigVertexCount)
					continue;
				local = { ToPoint(a_mesh.bigVertices[triangle.a]), ToPoint(a_mesh.bigVertices[triangle.b]), ToPoint(a_mesh.bigVertices[triangle.c]) };
				flush(triangle.transformIndex);
			}
		}

		const char* ShapeName(RE::hkpShapeType a_type)
		{
			switch (a_type) {
			case RE::hkpShapeType::kSphere:
				return "sphere";
			case RE::hkpShapeType::kCylinder:
				return "cylinder";
			case RE::hkpShapeType::kTriangle:
				return "triangle";
			case RE::hkpShapeType::kBox:
				return "box";
			case RE::hkpShapeType::kCapsule:
				return "capsule";
			case RE::hkpShapeType::kConvexVertices:
				return "convexVertices";
			case RE::hkpShapeType::kConvexTranslate:
				return "convexTranslate";
			case RE::hkpShapeType::kConvexTransform:
				return "convexTransform";
			case RE::hkpShapeType::kSampledHeightField:
				return "heightField";
			case RE::hkpShapeType::kTransform:
				return "transform";
			case RE::hkpShapeType::kCompressedMesh:
				return "compressedMesh";
			default:
				return nullptr;
			}
		}

		/** @brief The scale the engine applies to a MOPP's mesh: 1 unless it is the shape it makes for a scaled reference. */
		float ScaleOf(const RE::hkpMoppBvTreeShape& a_shape)
		{
			static const REL::Relocation<std::uintptr_t> scaled{ RE::VTABLE_hkScaledMoppBvTreeShape[0] };
			if (*reinterpret_cast<const std::uintptr_t*>(&a_shape) != scaled.address() || !a_shape.code)
				return 1.0f;
			const auto* original = *reinterpret_cast<const RE::hkpMoppCode* const*>(reinterpret_cast<const std::byte*>(&a_shape) + kScaledMoppOriginalCode);
			const auto w = [](const RE::hkVector4& a_vector) { return a_vector.quad.m128_f32[3]; };
			return original ? ShapeSurvey::MoppScale(w(original->info.offset), w(a_shape.code->info.offset)) : 1.0f;
		}

		void CountShape(const RE::hkpShape* a_shape, int a_depth, const Placement& a_placement, Totals& a_totals)
		{
			if (!a_shape || a_depth > kMaxShapeDepth)
				return;
			switch (a_shape->type) {
			case RE::hkpShapeType::kMOPP:
				{
					const auto& mopp = static_cast<const RE::hkpMoppBvTreeShape&>(*a_shape);
					CountShape(mopp.child.childShape, a_depth + 1, { a_placement.body, a_placement.scale * ScaleOf(mopp) }, a_totals);
					return;
				}
			case RE::hkpShapeType::kList:
				for (const auto& child : static_cast<const RE::hkpListShape*>(a_shape)->childInfo)
					CountShape(child.shape, a_depth + 1, a_placement, a_totals);
				return;
			case RE::hkpShapeType::kCompressedMesh:
				{
					const auto* mesh = static_cast<const RE::hkpCompressedMeshShape*>(a_shape);
					a_totals.meshTriangles += static_cast<std::size_t>(mesh->bigTriangles.size());
					for (const auto& chunk : mesh->chunks)
						a_totals.meshTriangles += ShapeSurvey::ChunkTriangles(static_cast<std::size_t>(chunk.indices.size()), { chunk.stripLengths.data(), static_cast<std::size_t>(chunk.stripLengths.size()) });
					a_totals.meshConvexPieces += static_cast<std::size_t>(mesh->convexPieces.size());
					if (a_placement.body)
						DecodeMesh(*mesh, a_placement, a_totals);
					break;
				}
			case RE::hkpShapeType::kConvexVertices:
				a_totals.convexVertices += static_cast<std::size_t>(std::max(0, static_cast<const RE::hkpConvexVerticesShape*>(a_shape)->numVertices));
				break;
			default:
				break;
			}
			const char* name = ShapeName(a_shape->type);
			++a_totals.leaves[name ? name : std::format("type{}", static_cast<int>(a_shape->type))];
		}

		void CollectBodies(RE::NiAVObject* a_object, std::set<RE::hkpRigidBody*>& a_bodies)
		{
			if (!a_object)
				return;
			if (auto* collision = a_object->GetCollisionObject()) {
				if (auto* body = collision->GetRigidBody(); body && body->GetRigidBody())
					a_bodies.insert(body->GetRigidBody());
			}
			if (auto* node = a_object->AsNode()) {
				for (auto& child : node->GetChildren())
					CollectBodies(child.get(), a_bodies);
			}
		}

		const char* MotionName(RE::hkpRigidBody& a_body)
		{
			const auto motion = static_cast<ObjectCapsule::Motion>(a_body.motion.type.get());
			if (motion == ObjectCapsule::Motion::kFixed)
				return "fixed";
			if (motion == ObjectCapsule::Motion::kKeyframed)
				return "keyframed";
			return ObjectCapsule::IsLoose(motion) ? "loose" : "other";
		}
	}

	json Near(RE::Actor* a_actor, float a_radius, bool a_decode, bool a_ownBodies)
	{
		auto* tes = RE::TES::GetSingleton();
		auto* cell = a_actor ? a_actor->GetParentCell() : nullptr;
		auto* world = cell ? cell->GetbhkWorld() : nullptr;
		if (!tes || !world || !a_actor->Is3DLoaded())
			return { { "error", "the actor has no 3D loaded or its cell has no havok world" } };

		const auto began = std::chrono::steady_clock::now();
		std::set<RE::hkpRigidBody*> bodies;
		std::size_t references = 0;
		if (a_ownBodies) {
			CollectBodies(a_actor->Get3D(), bodies);
		} else {
			tes->ForEachReferenceInRange(a_actor, kCandidateRadius, [&](RE::TESObjectREFR* a_reference) {
				if (a_reference && !a_reference->As<RE::Actor>() && a_reference->Is3DLoaded()) {
					++references;
					CollectBodies(a_reference->Get3D(), bodies);
				}
				return RE::BSContainer::ForEachResult::kContinue;
			});
		}
		const auto collected = std::chrono::steady_clock::now();

		const RE::NiPoint3 position = a_actor->GetPosition();
		const std::array<float, 3> centre{ position.x, position.y, position.z + kChestHeight };
		const float toGame = RE::bhkWorld::GetWorldScaleInverse();
		std::map<std::string, std::size_t> motions;
		Totals totals;
		std::size_t inReach = 0;
		std::size_t trianglesInReach = 0;
		std::size_t pointsOutsideBounds = 0;
		std::chrono::steady_clock::duration decodeTime{};
		{
			const RE::BSReadLockGuard lock(world->worldLock);
			for (RE::hkpRigidBody* body : bodies) {
				const RE::hkpShape* shape = body->collidable.GetShape();
				if (!shape)
					continue;
				RE::hkAabb bounds;
				shape->GetAabbImpl(body->motion.motionState.transform, 0.0f, bounds);
				alignas(16) float low[4];
				alignas(16) float high[4];
				_mm_store_ps(low, bounds.min.quad);
				_mm_store_ps(high, bounds.max.quad);
				const std::array<float, 3> boundsLow{ low[0] * toGame, low[1] * toGame, low[2] * toGame };
				const std::array<float, 3> boundsHigh{ high[0] * toGame, high[1] * toGame, high[2] * toGame };
				if (!a_ownBodies && !ShapeSurvey::BoxTouchesSphere(boundsLow, boundsHigh, centre, a_radius))
					continue;
				++inReach;
				++motions[MotionName(*body)];
				const auto decodeBegan = std::chrono::steady_clock::now();
				const std::size_t before = totals.triangles.size();
				CountShape(shape, 0, { a_decode ? &body->motion.motionState.transform : nullptr }, totals);
				decodeTime += a_decode ? std::chrono::steady_clock::now() - decodeBegan : std::chrono::steady_clock::duration{};
				for (std::size_t at = before; at + 2 < totals.triangles.size(); at += 3) {
					std::array<float, 3> triangleLow = totals.triangles[at], triangleHigh = totals.triangles[at];
					for (std::size_t corner = 0; corner < 3; ++corner) {
						const auto& point = totals.triangles[at + corner];
						for (std::size_t axis = 0; axis < 3; ++axis) {
							triangleLow[axis] = std::min(triangleLow[axis], point[axis]);
							triangleHigh[axis] = std::max(triangleHigh[axis], point[axis]);
							pointsOutsideBounds += point[axis] < boundsLow[axis] - kBoundsTolerance || point[axis] > boundsHigh[axis] + kBoundsTolerance ? 1 : 0;
						}
					}
					trianglesInReach += ShapeSurvey::BoxTouchesSphere(triangleLow, triangleHigh, centre, a_radius) ? 1 : 0;
				}
			}
		}
		const auto ended = std::chrono::steady_clock::now();
		const auto microseconds = [](auto a_span) { return std::chrono::duration_cast<std::chrono::microseconds>(a_span).count(); };
		return { { "radius", a_radius }, { "referencesScanned", references }, { "bodiesScanned", bodies.size() }, { "bodiesInReach", inReach },
			{ "motions", motions }, { "leafShapes", totals.leaves }, { "meshTriangles", totals.meshTriangles }, { "meshConvexPieces", totals.meshConvexPieces },
			{ "convexVertices", totals.convexVertices }, { "collectMicroseconds", microseconds(collected - began) }, { "classifyMicroseconds", microseconds(ended - collected) },
			{ "decoded", a_decode }, { "trianglesDecoded", totals.triangles.size() / 3 }, { "trianglesInReach", trianglesInReach }, { "pointsOutsideBounds", pointsOutsideBounds },
			{ "instancedChunks", totals.instancedChunks }, { "decodeMicroseconds", microseconds(decodeTime) } };
	}
}
