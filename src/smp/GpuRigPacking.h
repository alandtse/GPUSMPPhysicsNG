#pragma once

#include "ClothTriangles.h"
#include "GroundHeights.h"
#include "Math.h"
#include "SkinnedSurface.h"
#include "SmpRig.h"
#include "SolverCommon.h"
#include "TriangleBvh.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <span>
#include <utility>
#include <vector>

/**
 * @brief The immutable records the GPU solver compute shader reads, packed once per claim.
 *
 * Pure data and pure functions: no D3D11, no RE/SKSE, so the packing can be unit tested against
 * the rig it came from. The record layout is mirrored by ContactCS.hlsl -- a field added
 * here needs the matching field there, in the same order.
 */
namespace SmpPhysics::GpuRig
{
	struct Float4
	{
		float x{};
		float y{};
		float z{};
		float w{};
	};

	struct Uint4
	{
		std::uint32_t x{};
		std::uint32_t y{};
		std::uint32_t z{};
		std::uint32_t w{};
	};

	/** @brief One rig bone's static state: its joint frames in both bodies, its body, and its joint's springs. */
	struct BoneStatic
	{
		Float4 rotationA{};
		Float4 originA{};
		Float4 rotationB{};
		Float4 originB{};
		Float4 body{};         ///< mass, mean inertia, angular damping, gravity factor
		Float4 stiffness{};    ///< xyz joint stiffness, w non-zero when the springs are enabled
		Float4 damping{};      ///< xyz joint damping
		Float4 equilibrium{};  ///< xyz joint equilibrium angles
		Float4 lower{};        ///< xyz joint lower limits
		Float4 upper{};        ///< xyz joint upper limits
		Float4 wind{};         ///< xyz the strand's direction in the bone's frame, w the wind-facing area
		Uint4 topology{};      ///< x parent bone, y parent is kinematic, z the bone's wind factor as float bits
	};
	static_assert(sizeof(BoneStatic) == 192);

	/** @brief One dynamic tree: its slice of the parent-first order, the kinematic bone it hangs from, and the collision range it shares with its claim. */
	struct TreeStatic
	{
		Uint4 range{};    ///< x first order slot, y order count, z kinematic parent bone
		Uint4 contact{};  ///< x first collider slot, y collider count, z first driver slot, w driver count
	};
	static_assert(sizeof(TreeStatic) == 32);

	/** @brief One dynamic bone's slice of the claim's sphere list, and a sphere enclosing all of it. */
	struct BoneSpheres
	{
		Uint4 range{};   ///< x first sphere in the sphere list, y how many; 0 for a bone whose cluster is empty; w 1 when z holds the surfaces the bone may touch, one bit each
		Float4 bound{};  ///< xyz centre in the bone's rest frame, w radius
	};
	static_assert(sizeof(BoneSpheres) == 32);

	inline constexpr std::uint32_t kCullSkip = 0u;   ///< mirrors kCullSkip in ContactCS.hlsl
	inline constexpr std::uint32_t kCullEmpty = 1u;  ///< mirrors kCullEmpty in ContactCS.hlsl
	inline constexpr std::uint32_t kCullWork = 2u;   ///< mirrors kCullWork in ContactCS.hlsl

	/** @brief How the contact cull split the bones that own spheres, and those spheres, by kCull state. */
	struct CullSummary
	{
		std::array<std::uint32_t, 3> bones{};
		std::array<std::uint32_t, 3> spheres{};
		std::uint32_t worldBones{};  ///< bones kCullWork whose bound reaches the world hierarchy
	};

	/** @brief Tallies a_cull, one uint4 per bone slot as ContactCull writes it, against the sphere count each slot's BoneSpheres holds. */
	[[nodiscard]] inline CullSummary SummariseCull(std::span<const std::array<std::uint32_t, 4>> a_cull, std::span<const BoneSpheres> a_spheres) noexcept
	{
		CullSummary summary;
		const std::size_t count = std::min(a_cull.size(), a_spheres.size());
		for (std::size_t slot = 0; slot < count; ++slot) {
			const std::uint32_t spheres = a_spheres[slot].range.y;
			if (spheres == 0u)
				continue;
			const std::uint32_t state = std::min(a_cull[slot][1], kCullWork);
			++summary.bones[state];
			summary.spheres[state] += spheres;
			if (state == kCullWork && a_cull[slot][3] != 0u)
				++summary.worldBones;
		}
		return summary;
	}

	inline constexpr std::uint32_t kNoSphereBone = 0xFFFFFFFFu;  ///< mirrors kNoSphereBone in ContactCS.hlsl

	/** @brief One per-vertex collision sphere, in its bone's own rest frame. */
	struct SphereRecord
	{
		Float4 centreRadius{};                                                          ///< xyz centre, w radius
		Uint4 exempt{};                                                                 ///< x one bit per claim-local collider this sphere was authored inside, z 1 when it leaves per-vertex surfaces to its shape's triangles, w the surfaces its shape may touch
		Float4 other[4]{};                                                              ///< per other skin bone: xyz the vertex in that bone's rest frame, w its weight
		Uint4 otherBone{ kNoSphereBone, kNoSphereBone, kNoSphereBone, kNoSphereBone };  ///< the other bones' slots
		Float4 weights{ 1.0f, 1.0f, 0.0f, 0.0f };                                       ///< x the owning bone's weight, y the depth scale
	};
	static_assert(sizeof(SphereRecord) == 128);

	/** @brief One sphere's contact at the start of a substep, as ContactCS.hlsl's HairSphereHit holds it. */
	struct SphereHit
	{
		Float4 normalDepth{};
		Float4 centreCollider{};
		Float4 velocityValid{};    ///< xyz the surface point's velocity, w 1 when its driver was known
		std::uint32_t key{};       ///< the contacted driver's slot plus one, 0 when unknown
		std::uint32_t keyOther{};  ///< a second driver the hit face is weighted to, 0 when none
		std::uint32_t face{};      ///< the hit posed face's global slot plus one, 0 when the hit is not on a face
		float reach{};             ///< distance from the centre to the contact point, against the normal
	};
	static_assert(sizeof(SphereHit) == 64);

	/** @brief A collider kind, mirroring Collider::Type in Collision.h and the shader's own check. */
	enum class ColliderKind : std::uint32_t
	{
		Ellipsoid = 0,
		Capsule = 1,
		Plane = 2
	};

	/** @brief The driver slot of a collider that follows no node, which the shader skips as QueryColliders does. */
	inline constexpr std::uint32_t kInvalidDriverSlot = 0xFFFFFFFFu;

	/** @brief Bones in one tree the compute solver serves; the shader's wind and contact ancestry stop here, so a longer chain is declined. */
	inline constexpr std::uint32_t kMaxTreeBones = 64;

	/** @brief One analytic collision proxy, expressed in the frame of the driver it follows. */
	struct ColliderPacked
	{
		Float4 orientation{};  ///< ellipsoid: its axes in the driver's frame
		Float4 center{};       ///< ellipsoid centre, or a point on the plane
		Float4 halfExtents{};  ///< xyz ellipsoid half extents, w the capsule radius
		Float4 segmentA{};     ///< capsule end in the driver's frame
		Float4 segmentB{};     ///< capsule end in the driver's frame
		Float4 normal{};       ///< xyz plane normal, w the penetration allowance
		Uint4 kind{};          ///< x a ColliderKind, y the driver slot or kInvalidDriverSlot
	};
	static_assert(sizeof(ColliderPacked) == 112);

	/** @brief One driver's world transform, refreshed every submitted frame. */
	struct DriverWorld
	{
		Float4 rotation{};
		Float4 translation{};
	};
	static_assert(sizeof(DriverWorld) == 32);

	/** @brief A driver pose a_t of the way from a_from to a_to: the translation linearly, the rotation by normalised lerp along the shorter arc. */
	[[nodiscard]] inline DriverWorld LerpDriverWorld(const DriverWorld& a_from, const DriverWorld& a_to, float a_t) noexcept
	{
		DriverWorld result;
		const float dot = a_from.rotation.x * a_to.rotation.x + a_from.rotation.y * a_to.rotation.y + a_from.rotation.z * a_to.rotation.z +
		                  a_from.rotation.w * a_to.rotation.w;
		const float sign = dot < 0.0f ? -1.0f : 1.0f;
		float x = a_from.rotation.x + (sign * a_to.rotation.x - a_from.rotation.x) * a_t;
		float y = a_from.rotation.y + (sign * a_to.rotation.y - a_from.rotation.y) * a_t;
		float z = a_from.rotation.z + (sign * a_to.rotation.z - a_from.rotation.z) * a_t;
		float w = a_from.rotation.w + (sign * a_to.rotation.w - a_from.rotation.w) * a_t;
		const float length = std::sqrt(x * x + y * y + z * z + w * w);
		if (length > 1e-6f) {
			x /= length;
			y /= length;
			z /= length;
			w /= length;
		} else {
			x = a_to.rotation.x;
			y = a_to.rotation.y;
			z = a_to.rotation.z;
			w = a_to.rotation.w;
		}
		result.rotation = { x, y, z, w };
		result.translation = { a_from.translation.x + (a_to.translation.x - a_from.translation.x) * a_t,
			a_from.translation.y + (a_to.translation.y - a_from.translation.y) * a_t,
			a_from.translation.z + (a_to.translation.z - a_from.translation.z) * a_t, 0.0f };
		return result;
	}

	/** @brief How one driver moved over the step: the rigid map from its pose when the bodies last stepped to its pose now, and 1 / the step's duration. */
	struct DriverDelta
	{
		Float4 rotation{ 1.0f, 0.0f, 0.0f, 0.0f };  ///< w, x, y, z lane order
		Float4 translation{};                       ///< xyz the translation, w 1 / the step's duration, 0 when the driver has no delta
	};
	static_assert(sizeof(DriverDelta) == 32);

	/** @brief The delta that carries a point posed by a_from to where a_to poses it; a_total is the seconds between the two poses. */
	[[nodiscard]] inline DriverDelta MakeDriverDelta(const DriverWorld& a_from, const DriverWorld& a_to, float a_total) noexcept
	{
		const auto load = [](const DriverWorld& a_world) {
			Transform transform;
			transform.rotation = Quat{ a_world.rotation.x, a_world.rotation.y, a_world.rotation.z, a_world.rotation.w }.Normalized();
			transform.translation = { a_world.translation.x, a_world.translation.y, a_world.translation.z };
			return transform;
		};
		DriverDelta result;
		if (!(a_total > 0.0f))
			return result;
		const Transform delta = load(a_to) * load(a_from).Inverse();
		result.rotation = { delta.rotation.w, delta.rotation.x, delta.rotation.y, delta.rotation.z };
		result.translation = { delta.translation.x, delta.translation.y, delta.translation.z, 1.0f / a_total };
		return result;
	}

	/** @brief A run of driver slots, as an offset and a count. */
	using DriverRange = std::pair<std::uint32_t, std::uint32_t>;

	/** @brief Sets each slot of a_ranges in a_out to the pose a_t of the way from a_from to a_to; every other slot of a_out is left as it was. */
	inline void BlendDriverRanges(const std::vector<DriverWorld>& a_from, const std::vector<DriverWorld>& a_to, const std::vector<DriverRange>& a_ranges, float a_t,
		std::vector<DriverWorld>& a_out) noexcept
	{
		const std::size_t size = std::min({ a_from.size(), a_to.size(), a_out.size() });
		for (const auto& [offset, count] : a_ranges) {
			for (std::size_t slot = offset; slot < std::size_t{ offset } + count && slot < size; ++slot)
				a_out[slot] = LerpDriverWorld(a_from[slot], a_to[slot], a_t);
		}
	}

	/** @brief Sets each slot of a_ranges in a_out to the delta from a_from to a_to over a_total seconds; every other slot of a_out is left as it was. */
	inline void FillDriverDeltas(const std::vector<DriverWorld>& a_from, const std::vector<DriverWorld>& a_to, const std::vector<DriverRange>& a_ranges, float a_total,
		std::vector<DriverDelta>& a_out) noexcept
	{
		const std::size_t size = std::min({ a_from.size(), a_to.size(), a_out.size() });
		for (const auto& [offset, count] : a_ranges) {
			for (std::size_t slot = offset; slot < std::size_t{ offset } + count && slot < size; ++slot)
				a_out[slot] = MakeDriverDelta(a_from[slot], a_to[slot], a_total);
		}
	}

	/** @brief The velocity of a_point, a world position the driver carried, under a_delta; zero when the delta is empty. */
	[[nodiscard]] inline Vec3 DriverPointVelocity(const DriverDelta& a_delta, const Vec3& a_point) noexcept
	{
		if (!(a_delta.translation.w > 0.0f))
			return {};
		Transform delta;
		delta.rotation = { a_delta.rotation.x, a_delta.rotation.y, a_delta.rotation.z, a_delta.rotation.w };
		delta.translation = { a_delta.translation.x, a_delta.translation.y, a_delta.translation.z };
		return (delta.TransformPoint(a_point) - a_point) * a_delta.translation.w;
	}

	/** @brief One posed collision surface's hierarchy, as a frame's AppendSurfaces writes it. */
	struct SurfaceMeta
	{
		Uint4 dimensions{};  ///< xyz zero, w the triangle count
		Uint4 base{};        ///< x first triangle, y first node, z node count, in the frame's shared arrays; w 1 for a surface built from a per-vertex shape
		Float4 contact{};    ///< x the surface margin, y its contact penetration allowance, z how far behind a one-sided face it holds a sphere
	};
	static_assert(sizeof(SurfaceMeta) == 48);

	/** @brief One posed triangle, in leaf order: its corners, its unit face normal with twice its area in w, and its source index in a.w; b.w holds the global driver slot plus one that moves the face, 0 when unknown. */
	struct SurfaceTriangle
	{
		Float4 a{};  ///< corner; w the source triangle index bit-cast to float
		Float4 b{};
		Float4 c{};
		Float4 normalArea{};  ///< xyz the unit face normal, w twice the area; zero when the triangle is unusable
	};
	static_assert(sizeof(SurfaceTriangle) == 64);

	/** @brief Writes a triangle's corners, unit normal and twice its area; false and untouched when it is degenerate. */
	inline bool FillSurfaceTriangle(SurfaceTriangle& a_record, const Vec3& a_a, const Vec3& a_b, const Vec3& a_c, float a_sourceBits) noexcept
	{
		const Vec3 cross = Cross(a_b - a_a, a_c - a_a);
		const float twiceArea = Length(cross);
		if (!(twiceArea > kMinimumTriangleArea))
			return false;
		a_record.a = { a_a.x, a_a.y, a_a.z, a_sourceBits };
		a_record.b = { a_b.x, a_b.y, a_b.z, 0.0f };
		a_record.c = { a_c.x, a_c.y, a_c.z, 0.0f };
		a_record.normalArea = { cross.x / twiceArea, cross.y / twiceArea, cross.z / twiceArea, twiceArea };
		return true;
	}

	/**
	 * @brief Fills one record per leaf slot from each source triangle's corners, keeping the leaf order.
	 * @param a_corners Writes the three corners of a source triangle and returns whether the indices were usable.
	 * @return Whether any record is usable.
	 */
	template <class CornerAt>
	bool PackSurfaceTriangleRecords(std::span<const std::uint32_t> a_leafOrder, CornerAt&& a_corners, std::vector<SurfaceTriangle>& a_out)
	{
		a_out.assign(a_leafOrder.size(), SurfaceTriangle{});
		bool anyUsable = false;
		for (std::size_t slot = 0; slot < a_leafOrder.size(); ++slot) {
			const std::uint32_t source = a_leafOrder[slot];
			const float sourceBits = std::bit_cast<float>(source);
			SurfaceTriangle& record = a_out[slot];
			record.a.w = sourceBits;
			Vec3 a;
			Vec3 b;
			Vec3 c;
			if (!a_corners(source, a, b, c))
				continue;
			if (!IsFiniteVector(a) || !IsFiniteVector(b) || !IsFiniteVector(c))
				continue;
			if (FillSurfaceTriangle(record, a, b, c, sourceBits))
				anyUsable = true;
		}
		return anyUsable;
	}

	/** @brief Every claim's posed surfaces for one frame, concatenated; a surface's nodes index its own triangles. */
	struct SurfaceFrame
	{
		std::vector<SurfaceMeta> metas;
		std::vector<SurfaceTriangle> triangles;
		std::vector<BvhNode> nodes;

		/** @brief Empties every array but keeps their capacity, so a frame that reuses it does not reallocate. */
		void Clear() noexcept
		{
			metas.clear();
			triangles.clear();
			nodes.clear();
		}
	};

	/**
	 * @brief Poses one surface, builds or refits its hierarchy, and appends it to a_frame; a surface with no usable
	 *        triangle adds nothing.
	 * @param a_bvh The surface's own hierarchy, built on first use and refitted on every later call.
	 */
	void AppendSurface(SurfaceFrame& a_frame, const SkinnedSurface& a_surface,
		const std::vector<Transform>& a_driverWorld, TriangleBvh& a_bvh);

	/**
	 * @brief Poses a claim's surfaces from the drivers' world transforms, builds a hierarchy per surface, and appends the result.
	 * @details A surface with no usable triangle is left out. A caller that rebuilds every frame keeps a TriangleBvh
	 *          per surface and calls AppendSurface, so the topology is built once.
	 * @param a_firstMeta Receives the index of the claim's first record in a_frame.metas.
	 * @param a_metaCount Receives how many records the claim added.
	 */
	void AppendSurfaces(SurfaceFrame& a_frame, const std::vector<SkinnedSurface>& a_surfaces,
		const std::vector<Transform>& a_driverWorld, std::uint32_t& a_firstMeta, std::uint32_t& a_metaCount);

	/**
	 * @brief Appends a frame AppendSurfaces built on its own, moving each record's buffer bases to where it now sits.
	 * @param a_firstMeta Receives the index of the first appended record in a_frame.metas.
	 */
	void MergeSurfaceFrame(SurfaceFrame& a_frame, const SurfaceFrame& a_part, std::uint32_t& a_firstMeta);

	/** @brief One cloth triangle, as ContactCS.hlsl's HairClothTriangle holds it. */
	struct ClothTriangleRecord
	{
		Uint4 corners{};   ///< xyz the corners in the cloth vertex list, w a simulated bone that owns the triangle, which names its tree
		Float4 contact{};  ///< x the margin, y the signed penetration, z the surfaces it may touch as the bits of a uint
	};
	static_assert(sizeof(ClothTriangleRecord) == 32);

	/**
	 * @brief Entries of the cloth bone list one thread folds; a bone's slice is padded to a multiple of it, so a chunk holds one bone's entries.
	 * @note Mirrored by kClothFoldChunk in ContactCS.hlsl.
	 */
	inline constexpr std::uint32_t kClothFoldChunk = 64;

	/** @brief One bone's slice of the claim's cloth bone list. */
	struct BoneCloth
	{
		Uint4 range{};  ///< x first entry in the cloth bone list, a multiple of kClothFoldChunk; y how many, the padding after them left out
	};
	static_assert(sizeof(BoneCloth) == 16);

	/** @brief One triangle a bone takes contacts from. */
	struct ClothBoneEntry
	{
		std::uint32_t triangle{};
		float flexible{};         ///< scales the depth
		std::uint32_t corners{};  ///< how many times the contact is added; zero marks the padding that fills a bone's last chunk
		std::uint32_t padding{};
	};
	static_assert(sizeof(ClothBoneEntry) == 16);

	/** @brief One lane of one folded chunk of the cloth bone list, as ContactCS.hlsl's HairClothFold lays it out. */
	struct ClothFold
	{
		float weight{};
		float normalSum[3]{};
		float positionSum[3]{};
		float velocitySum[3]{};
		std::uint32_t velocityMissing{};
		float deepest{};
		std::int32_t collider{ -1 };
		std::uint32_t key{};
	};
	static_assert(sizeof(ClothFold) == 56);

	/** @brief One claim's collision proxies, in the claim's own bone and collider index space. */
	struct CollisionData
	{
		std::vector<BoneSpheres> spheres;      ///< one per rig bone, indexed by bone
		std::vector<SphereRecord> sphereList;  ///< every bone's spheres, bone after bone; BoneSpheres::range.x indexes it
		std::vector<ColliderPacked> colliders;
		std::uint32_t driverCount{};  ///< how many drivers the colliders index

		std::vector<SphereRecord> clothVertices;          ///< the cloth triangles' vertices in a sphere's blend layout: centreRadius.w is unused and exempt.y the owning bone
		std::vector<ClothTriangleRecord> clothTriangles;  ///< each naming its corners in clothVertices
		std::vector<BoneCloth> boneCloth;                 ///< one per rig bone; empty for a claim without cloth triangles
		std::vector<ClothBoneEntry> clothBoneList;        ///< every bone's triangles, bone after bone; BoneCloth::range.x indexes it
	};

	/** @brief One tree's contact inputs for a single frame. */
	struct TreeInput
	{
		Float4 contact{};  ///< z contact skin, w what AppendGround returned for the claim, or 0 for a plane collider that is a plane
		Uint4 surface{};   ///< x first surface record this frame's AppendSurfaces gave the tree's claim, y how many, z 1 when the rigid solver owns the tree and the contact passes run for it every substep, w the claim's bone span
	};
	static_assert(sizeof(TreeInput) == 32);

	/** @brief One bone's world transform while a tree is being stepped. */
	struct BoneWorld
	{
		Float4 rotation{};
		Float4 translation{};
	};
	static_assert(sizeof(BoneWorld) == 32);

	/** @brief One lane of a bone's contacts at the start of a substep, as the shader's contact pass writes it: kContactLanes per bone, lane l of bone b at b * kContactLanes + l. */
	struct BoneContact
	{
		float depth{};
		float deepest{};
		std::int32_t collider{ -1 };
		float normal[3]{};
		float position[3]{};
		float velocity[3]{};  ///< the contacted surface's velocity at the contact, from its driver's pose change over the step
		std::uint32_t velocityValid{};
	};
	static_assert(sizeof(BoneContact) == 52);

	/** @brief One bone's root-relative result, which the host turns back into a world transform. */
	struct BoneOutput
	{
		Float4 rotation{};
		Float4 translation{};
		Uint4 status{};  ///< x the tree stopped being finite and was reset
	};
	static_assert(sizeof(BoneOutput) == 48);

	/** @brief Everything immutable about one claim that the shader needs. */
	struct RigData
	{
		std::vector<BoneStatic> bones;     ///< one per rig bone, indexed by bone
		std::vector<TreeStatic> trees;     ///< one per dynamic tree
		std::vector<std::uint32_t> order;  ///< every dynamic bone, parent first inside each tree
		CollisionData collision;           ///< empty until SetCollision packs the claim's proxies
	};

	/**
	 * @brief Derives the shader records from a rig and its rest pose.
	 * @details Joint frames are resolved from the rest pose with ResolveJointFrames, and the order is
	 *          BuildParentFirstOrder restricted to each tree in turn.
	 * @return Empty records when the rig and the rest pose disagree in size.
	 */
	[[nodiscard]] RigData BuildRigData(const SmpRig& a_rig, const std::vector<Transform>& a_restWorld, const std::vector<float>& a_windAreas = {});

	/**
	 * @brief Packs a claim's collision proxies.
	 * @param a_spheres One sphere list per rig bone; a list longer than kMaxContactSpheresPerBone is truncated
	 *                  the same way SetCollision truncates it, so both solvers see the same spheres.
	 * @param a_colliders The proxies, each naming its driver by that driver's index in the frame's driver list.
	 * @param a_driverCount The size of that list, which is what a collider's driver index is checked against.
	 * @param a_boneSurfaceMask Per rig bone, the first 32 surfaces it may touch, one bit each; empty lets every bone touch every surface.
	 */
	[[nodiscard]] CollisionData PackCollision(const std::vector<std::vector<BoneSphere>>& a_spheres,
		const std::vector<Collider>& a_colliders, std::uint32_t a_driverCount, const std::vector<std::uint32_t>& a_boneSurfaceMask = {});

	/**
	 * @brief Packs a claim's cloth triangles next to its spheres, replacing any packed before.
	 * @details A bone's list is not capped the way its spheres are; it holds every triangle the bone owns.
	 */
	void PackClothTriangles(CollisionData& a_data, const ClothTriangleSet& a_cloth);

	/** @brief One collider packed for the compute shader; a collider with no driver packs as one the shader skips. */
	[[nodiscard]] ColliderPacked PackCollider(const Collider& a_collider);

	/** @brief A driver's world transform as the compute shaders read it: the rotation as (w, x, y, z) and the translation with a zero w. */
	[[nodiscard]] DriverWorld PackDriverWorld(const Transform& a_world) noexcept;

	/** @brief Whether two packed collider lists hold the same bytes, so the second need not be uploaded over the first. */
	[[nodiscard]] inline bool SameColliders(const std::vector<ColliderPacked>& a_left, const std::vector<ColliderPacked>& a_right) noexcept
	{
		return a_left.size() == a_right.size() && (a_left.empty() || std::memcmp(a_left.data(), a_right.data(), a_left.size() * sizeof(ColliderPacked)) == 0);
	}

	/**
	 * @brief Installs a claim's collision proxies, giving every tree the range of them it shares with the claim.
	 * @details A rig with no proxies keeps a zero count on every tree, which is what turns the shader's contact
	 *          path off exactly as a solver with no colliders leaves it off.
	 */
	void SetCollision(RigData& a_rig, CollisionData a_collision) noexcept;

	/**
	 * @brief The bone, collider and driver slots one claim's records occupy, in that order from the base
	 *        ShiftToSlotBase is handed, so two claims never overlap.
	 */
	[[nodiscard]] std::uint32_t SlotSpan(const RigData& a_rig) noexcept;

	constexpr std::uint32_t kNoTree = 0xFFFFFFFFu;  ///< The tree slot of a kinematic bone, which no tree carries.

	/** @brief Per rig bone, the slot of the tree that carries it (a_boneOffset plus the tree index), or kNoTree for a kinematic bone. */
	[[nodiscard]] std::vector<std::uint32_t> BoneTreeSlots(const RigData& a_rig, std::uint32_t a_boneOffset, std::uint32_t a_boneCount);

	/** @brief One claim's static records in the shared slot space, each ready to be written at the claim's own slots. */
	struct ClaimStatics
	{
		std::vector<BoneStatic> bones;          ///< at the bone slots
		std::vector<TreeStatic> trees;          ///< at the bone slots, one per tree
		std::vector<std::uint32_t> order;       ///< at the bone slots
		std::vector<BoneSpheres> spheres;       ///< at the bone slots, each range moved past the sphere base; empty for a rig without collision
		std::vector<SphereRecord> sphereList;   ///< the claim's records, each naming its bone slot, to append at the sphere base
		std::vector<ColliderPacked> colliders;  ///< at the collider slots
		std::vector<std::uint32_t> boneTrees;   ///< at the bone slots

		std::vector<SphereRecord> clothVertices;          ///< each naming its bone slots, to append at the cloth vertex base
		std::vector<ClothTriangleRecord> clothTriangles;  ///< each naming its vertices in the shared list, to append at the cloth triangle base
		std::vector<BoneCloth> boneCloth;                 ///< at the bone slots, each range moved past the cloth bone list base; one per bone even without cloth
		std::vector<ClothBoneEntry> clothBoneList;        ///< each naming its triangle in the shared list, to append at the cloth bone list base
	};

	/** @brief Where a claim's cloth records start in the shared lists. */
	struct ClothBase
	{
		std::uint32_t vertex{};
		std::uint32_t triangle{};
		std::uint32_t boneList{};
	};

	/**
	 * @brief Packs one claim's statics for the shared buffers, from a rig already shifted to its slot base.
	 * @details A rebuild of every claim and the append of one claim both write exactly this, so an appended claim
	 *          lands as a rebuild would lay it out.
	 * @param a_sphereBase Where the claim's sphere records start in the shared sphere list.
	 */
	[[nodiscard]] ClaimStatics PackClaimStatics(const RigData& a_rig, std::uint32_t a_boneOffset, std::uint32_t a_boneCount, std::uint32_t a_sphereBase,
		const ClothBase& a_clothBase = {});

	/**
	 * @brief Moves a claim's records out of their own index space and into the shared slot space the shaders
	 *        index: every stored bone index and order offset gains a_base, a collider's driver index gains the
	 *        driver base, and each tree's collision range gains the collider and driver bases.
	 */
	void ShiftToSlotBase(RigData& a_rig, std::uint32_t a_base) noexcept;

	/**
	 * @brief For every bone, the kinematic bone its dynamic tree hangs from, which is the frame the
	 *        shader's output is expressed in; a kinematic bone maps to itself.
	 */
	[[nodiscard]] std::vector<int> BuildTreeKinematicParents(const SmpRig& a_rig);

	/**
	 * @brief For every dynamic bone, the farthest its kinematic root may place it: the rest length of the joint
	 *        chain from the root to the bone, times a_slack, plus a_margin. A kinematic bone gets zero.
	 * @details A limited linear axis adds its window times a_linearScale to its joint's length; a free one has no reach limit.
	 */
	[[nodiscard]] std::vector<float> BuildBoneReach(const SmpRig& a_rig, const std::vector<Transform>& a_restPose, float a_slack, float a_margin,
		float a_linearScale = 1.0f);

	/** @brief Whether every dynamic bone of a solver pose is finite; a size mismatch counts as finite. */
	[[nodiscard]] bool PoseIsFinite(const SmpRig& a_rig, const std::vector<Transform>& a_bones);

	/** @brief Packs one tree's contact input: the claim's surface records and bone span, and whether the rigid solver owns the tree. */
	[[nodiscard]] TreeInput MakeTreeInput(std::uint32_t a_firstSurface, std::uint32_t a_surfaceCount, bool a_rigidContacts, std::uint32_t a_boneSpan, std::uint32_t a_ground = 0u) noexcept;

	/** @brief Adds a claim's ground to the heights the shaders read. @return One past its first value, as TreeInput names it. */
	[[nodiscard]] std::uint32_t AppendGround(std::vector<float>& a_heights, const GroundHeights& a_ground);

	/** @brief One surface vertex's bind position and the global skin-bone slot of each of its four bone weights. */
	struct SurfacePrepVertex
	{
		Float4 position{};  ///< xyz bind position
		Uint4 bones{};      ///< one global skin-bone index per slot, or kInvalidDriverSlot when the slot carries no bone
		Float4 weights{};
	};
	static_assert(sizeof(SurfacePrepVertex) == 48);

	/** @brief One skin bone's bind transform and the global driver slot it follows. */
	struct SurfacePrepBone
	{
		Float4 rotation{};                             ///< skinToBone rotation in w, x, y, z lane order, matching DriverWorld
		Float4 translation{ 0.0f, 0.0f, 0.0f, 1.0f };  ///< xyz skinToBone translation; w the scale of the rotated vertex, see SkinnedSurface::skinScale
		Uint4 driver{};                                ///< x the global driver slot, or kInvalidDriverSlot when the bone is undriven; y the bits of the bone's weight threshold; z the global slot of the claim's own simulated bone it is, plus one, or 0
	};
	static_assert(sizeof(SurfacePrepBone) == 48);

	/** @brief One BVH leaf slot's triangle as global vertex indices, so the same record serves every surface. */
	struct SurfacePrepTriangle
	{
		Uint4 corners{};  ///< xyz global vertex indices, or kInvalidDriverSlot in all three; w the source triangle index
	};
	static_assert(sizeof(SurfacePrepTriangle) == 16);

	inline constexpr std::uint32_t kFaceCreditValid = 0x80000000u;     ///< Set in the first key of a SurfaceFaceCredit once it was packed, so a zeroed record falls back to the per-corner walk.
	inline constexpr std::uint32_t kFaceCreditCredited = 0x40000000u;  ///< Set when some bone of the face's corners is credited, even one the sphere's own bone then leaves out.
	inline constexpr std::uint32_t kFaceCreditOverflow = 0x20000000u;  ///< Set when the face holds more distinct credits than a record keeps, so the per-corner walk gives them.
	inline constexpr std::uint32_t kFaceCreditKeyMask = 0x1FFFFFFFu;
	inline constexpr std::uint32_t kFaceCreditCountBits = 4u;
	inline constexpr std::uint32_t kFaceCreditSlots = 4u;

	/** @brief The bones a body face credits a sphere's hit to, worked out once from its corners' weights and bone thresholds. */
	struct SurfaceFaceCredit
	{
		Uint4 first{};   ///< x key of slot 0 with the flag bits above kFaceCreditKeyMask, y its own-bone slot plus one shifted up by kFaceCreditCountBits over its count, then the same for slot 1
		Uint4 second{};  ///< slots 2 and 3; an unused slot has a count of 0
	};
	static_assert(sizeof(SurfaceFaceCredit) == 32);

	/** @brief Works out the credit record of a face from its corners' global vertex slots in the arrays packed so far. */
	[[nodiscard]] SurfaceFaceCredit PackFaceCredit(const std::vector<SurfacePrepVertex>& a_vertices, const std::vector<SurfacePrepBone>& a_bones, const std::array<std::uint32_t, 3>& a_corners);

	/** @brief One BVH node's topology: skip stays surface-relative for the traversal, the children index the shared node array. */
	struct SurfacePrepNode
	{
		Uint4 topology{};  ///< x surface-relative skip as the shader traverses it, y leaf field, z first child or kInvalidDriverSlot, w second child or kInvalidDriverSlot (both global)
	};
	static_assert(sizeof(SurfacePrepNode) == 16);

	/** @brief One BVH leaf node's slice of the shared triangle array. */
	struct SurfacePrepLeaf
	{
		Uint4 range{};  ///< x global node index, y global first triangle slot, z triangle count, w zero
	};
	static_assert(sizeof(SurfacePrepLeaf) == 16);

	/** @brief One internal BVH node's children and depth, which orders the refit dispatches. */
	struct SurfacePrepRefit
	{
		Uint4 link{};  ///< x global node index, y first child global, z second child global, w depth
	};
	static_assert(sizeof(SurfacePrepRefit) == 16);

	/** @brief Most refit dispatch levels a surface may need; a deeper hierarchy is refused rather than mis-dispatched. */
	inline constexpr std::uint32_t kMaxRefitLevels = 32;

	/** @brief Every claim's collision surfaces packed once, in the shared slot space the surface shaders index. */
	struct SurfacePrepData
	{
		std::vector<SurfacePrepVertex> vertices;
		std::vector<SurfacePrepBone> bones;
		std::vector<SurfacePrepTriangle> triangles;  ///< one per BVH leaf slot, in leaf order, from a meta's base.x
		std::vector<SurfaceFaceCredit> credits;      ///< one per entry of triangles
		std::vector<SurfacePrepNode> nodes;
		std::vector<SurfacePrepLeaf> leaves;
		std::vector<SurfacePrepRefit> refit;  ///< every internal node, deepest dispatch first after FinalizeSurfacePrep
		std::vector<SurfaceMeta> metas;
		std::vector<std::uint32_t> refitLevelStart;  ///< first refit index of each dispatch, then refit.size()
		std::uint32_t refitLevels{};

		/** @brief Empties every array but keeps their capacity. */
		void Clear() noexcept;
	};

	/**
	 * @brief Appends one surface's vertices, skin bones, leaf-order triangles, hierarchy topology and refit work list,
	 *        moving every index into the shared arrays.
	 * @param a_driverOffset The global slot a_surface's driver 0 occupies.
	 * @param a_driverCount How many drivers the surface owns, which validates each bone's driver index.
	 * @param a_boneOffset The global slot the claim's rig bone 0 occupies, for the skin bones that are the claim's own bones.
	 * @return false, leaving a_data untouched, when the hierarchy is not ready, does not cover the surface's triangles,
	 *         or has an internal node deeper than kMaxRefitLevels.
	 */
	[[nodiscard]] bool AppendSurfacePrep(SurfacePrepData& a_data, const SkinnedSurface& a_surface, const TriangleBvh& a_bvh,
		std::uint32_t a_driverOffset, std::uint32_t a_driverCount, std::uint32_t a_boneOffset = 0u);

	/**
	 * @brief Orders the refit work list deepest dispatch first and recomputes the per-dispatch ranges.
	 * @details Call again after further surfaces were appended; the levels are rebuilt from scratch.
	 */
	void FinalizeSurfacePrep(SurfacePrepData& a_data);

	/**
	 * @brief The shader's posing, triangle build and hierarchy refit, run on the CPU as their reference.
	 * @details Expects FinalizeSurfacePrep to have ordered a_data.refit. Produces exactly what PoseSurface,
	 *          AppendSurface and TriangleBvh::Refit produce from the same pose.
	 * @param a_driverWorldBySlot One world transform per global driver slot.
	 * @param a_triangles Receives one record per global triangle slot.
	 * @param a_nodes Receives one record per node: skip and leaf from the topology, low and high from the pose.
	 */
	void ReferenceSurfacePrep(const SurfacePrepData& a_data, const std::vector<Transform>& a_driverWorldBySlot,
		std::vector<SurfaceTriangle>& a_triangles, std::vector<BvhNode>& a_nodes);

	/** @brief The absolute floor of the difference still reported as a match, in the record's own units. */
	inline constexpr float kSurfacePrepTolerance = 1e-4f;

	/** @brief What the tolerance adds per unit of coordinate magnitude, since world positions carry float rounding that grows with distance from the origin. */
	inline constexpr float kSurfacePrepRelativeTolerance = 1e-5f;

	/** @brief The floor of how much a unit-normal component and, as a fraction, a triangle's twice-area may differ across rounding. */
	inline constexpr float kSurfacePrepNormalTolerance = 1e-3f;

	/** @brief The rounding in a corner position per unit of its magnitude (a few dozen ulps), which a triangle's normal and area inherit divided by its edge length. */
	inline constexpr float kSurfacePrepRoundingPerMagnitude = 6.4e-6f;

	/** @brief A triangle of twice this area or less is too ill-conditioned for its normal and area to be compared across rounding. */
	inline constexpr float kSurfacePrepConditionedArea = 1.0f;

	/** @brief A box component above this magnitude is an empty-box sentinel rather than a bound. */
	inline constexpr float kSurfacePrepEmptySentinel = 1e29f;

	/** @brief How a GPU surface prep pass differed from ReferenceSurfacePrep. */
	struct SurfacePrepComparison
	{
		std::uint32_t triangles{};           ///< triangle records compared
		std::uint32_t nodes{};               ///< node records compared
		float maxTriangleError{};            ///< largest absolute difference of any triangle corner component
		float maxNormalError{};              ///< largest absolute difference of any unit-normal component of a well-conditioned triangle
		std::uint32_t triangleMismatches{};  ///< records whose corners, source index, usability, or normal and area differ beyond tolerance
		float maxNodeError{};                ///< largest absolute difference of any box component compared
		std::uint32_t nodeMismatches{};      ///< nodes whose box differs beyond tolerance
		std::uint32_t topologyMismatches{};  ///< nodes whose skip or leaf differs
	};

	/**
	 * @brief Compares actual surface prep output against the reference for the same pose.
	 * @details A box component is compared only when both sides are bounds; two empty-box sentinels carry no
	 *          information. A record present on only one side counts as a mismatch.
	 */
	[[nodiscard]] SurfacePrepComparison CompareSurfacePrep(const std::vector<SurfaceTriangle>& a_expectedTriangles,
		const std::vector<BvhNode>& a_expectedNodes, const SurfaceTriangle* a_actualTriangles, const BvhNode* a_actualNodes,
		std::uint32_t a_actualTriangleCount, std::uint32_t a_actualNodeCount) noexcept;
}
