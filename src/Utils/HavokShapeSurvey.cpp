// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#include "Utils/HavokShapeSurvey.h"

#include "Utils/ActorUtils.h"
#include "Utils/CompressedMesh.h"
#include "Utils/HavokTriangles.h"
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

		struct Totals
		{
			std::map<std::string, std::size_t> leaves;
			std::size_t meshTriangles = 0;
			std::size_t meshConvexPieces = 0;
			std::size_t convexVertices = 0;
			std::size_t instancedChunks = 0;
			std::vector<CompressedMesh::Point> triangles;  ///< Decoded triangles in world space, three points each; filled only when asked.
		};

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

		void CountShape(const RE::hkpShape* a_shape, int a_depth, Totals& a_totals)
		{
			if (!a_shape || a_depth > HavokTriangles::kMaxShapeDepth)
				return;
			switch (a_shape->type) {
			case RE::hkpShapeType::kMOPP:
				CountShape(static_cast<const RE::hkpMoppBvTreeShape*>(a_shape)->child.childShape, a_depth + 1, a_totals);
				return;
			case RE::hkpShapeType::kList:
				for (const auto& child : static_cast<const RE::hkpListShape*>(a_shape)->childInfo)
					CountShape(child.shape, a_depth + 1, a_totals);
				return;
			case RE::hkpShapeType::kCompressedMesh:
				{
					const auto* mesh = static_cast<const RE::hkpCompressedMeshShape*>(a_shape);
					a_totals.meshTriangles += static_cast<std::size_t>(mesh->bigTriangles.size());
					for (const auto& chunk : mesh->chunks)
						a_totals.meshTriangles += ShapeSurvey::ChunkTriangles(static_cast<std::size_t>(chunk.indices.size()), { chunk.stripLengths.data(), static_cast<std::size_t>(chunk.stripLengths.size()) });
					a_totals.meshConvexPieces += static_cast<std::size_t>(mesh->convexPieces.size());
					const std::size_t chunkCount = static_cast<std::size_t>(mesh->chunks.size());
					for (const auto& chunk : mesh->chunks)
						a_totals.instancedChunks += static_cast<std::size_t>(chunk.reference) < chunkCount && &mesh->chunks[chunk.reference] != &chunk ? 1 : 0;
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
				const auto [boundsLow, boundsHigh] = HavokTriangles::GameBounds(*shape, body->motion.motionState.transform);
				if (!a_ownBodies && !ShapeSurvey::BoxTouchesSphere(boundsLow, boundsHigh, centre, a_radius))
					continue;
				++inReach;
				++motions[MotionName(*body)];
				CountShape(shape, 0, totals);
				const std::size_t before = totals.triangles.size();
				if (a_decode) {
					const auto decodeBegan = std::chrono::steady_clock::now();
					HavokTriangles::ShapeStats undecoded;
					HavokTriangles::AppendShapeTriangles(*shape, body->motion.motionState.transform, totals.triangles, undecoded);
					decodeTime += std::chrono::steady_clock::now() - decodeBegan;
				}
				for (std::size_t at = before; at + 2 < totals.triangles.size(); at += 3) {
					std::array<float, 3> triangleLow = totals.triangles[at], triangleHigh = totals.triangles[at];
					for (std::size_t corner = 0; corner < 3; ++corner) {
						const auto& point = totals.triangles[at + corner];
						for (std::size_t axis = 0; axis < 3; ++axis) {
							triangleLow[axis] = std::min(triangleLow[axis], point[axis]);
							triangleHigh[axis] = std::max(triangleHigh[axis], point[axis]);
							pointsOutsideBounds += point[axis] < boundsLow[axis] - ShapeSurvey::kBoundsTolerance || point[axis] > boundsHigh[axis] + ShapeSurvey::kBoundsTolerance ? 1 : 0;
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
