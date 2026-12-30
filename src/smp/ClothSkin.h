// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "CardSkin.h"
#include "ClothMeshBuild.h"
#include "Math.h"

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace SmpPhysics
{
	/** @brief Drops ASCII whitespace from both ends of a_text. */
	[[nodiscard]] std::string_view TrimAscii(std::string_view a_text) noexcept;

	/** @brief Whether a_name is a bone hdtSMP renamed for one armor's physics file. */
	[[nodiscard]] bool IsRenamedBoneName(std::string_view a_name) noexcept;

	/** @brief The name a rig knows a bone by: hdtSMP renames a bone per armor, "hdtSSEPhysics_AutoRename_Armor_00000006 CB 01 1", and the rest after the first space is "CB 01 1". */
	[[nodiscard]] std::string_view OriginalBoneName(std::string_view a_name) noexcept;

	struct ClothSkinBone
	{
		std::string name;    // the bone node's name, matched against the cloth-mesh pin bones
		BindTransform bind;  // skin space to bone space: bone = bind.scale * bind.rotation * skin + bind.translation
	};

	struct ClothSkin
	{
		std::vector<ClothSkinBone> bones;                     // in skin-instance order
		std::vector<SkinnedVertex> vertices;                  // skin space; SkinnedVertex::bone indexes `bones`, -1 for an unused influence
		std::vector<std::array<std::uint32_t, 3>> triangles;  // vertex indices
	};

	/** @brief a_bind followed by the bone's world scale, which a solver Transform cannot hold. */
	[[nodiscard]] BindTransform ScaledBind(const BindTransform& a_bind, float a_boneScale) noexcept;

	/** @brief Sum of the mesh's triangle areas in its skin space; non-finite or degenerate triangles add nothing. */
	[[nodiscard]] float ClothSkinArea(const ClothSkin& a_skin);

	/** @brief World position of every vertex under one world transform per skin bone; a vertex with no valid influence or a non-finite result keeps its skin-space position. */
	[[nodiscard]] std::vector<Vec3> SkinClothVertices(const ClothSkin& a_skin, const std::vector<Transform>& a_boneWorld);

	/** @brief Per vertex, 0..1: the share of normalized weight carried by bones whose trimmed name matches a trimmed pin bone ASCII case-insensitively; 0 with no valid influence. */
	[[nodiscard]] std::vector<float> ClothPinWeights(const ClothSkin& a_skin, const std::vector<std::string>& a_pinBones);

	/** @brief A source mesh posed by a_boneWorld, with pinWeight from a_pinBones and windFactor left empty. */
	[[nodiscard]] ClothSourceMesh MakeClothSource(const ClothSkin& a_skin, const std::vector<Transform>& a_boneWorld, const std::vector<std::string>& a_pinBones);

	inline constexpr std::uint32_t kNoPinVertex = 0xFFFFFFFFu;

	struct ClothPinBinding
	{
		std::uint32_t particle{};
		std::uint32_t vertex{};  ///< The lowest-index vertex welded into the particle whose pin weight reaches the threshold.
	};

	/** @brief Once per cloth: for each pinned particle, in particle order, the vertex whose skinning places it. */
	[[nodiscard]] std::vector<ClothPinBinding> ClothPinBindings(const ClothBuild& a_build, const std::vector<float>& a_pinWeights, float a_pinThreshold);

	/** @brief Each frame: skins only the bound vertices, so the cost follows the pin count and not the mesh size. */
	[[nodiscard]] std::vector<std::pair<std::uint32_t, Vec3>> ClothPinTargets(
		const std::vector<ClothPinBinding>& a_bindings, const ClothSkin& a_skin, const std::vector<Transform>& a_boneWorld);

	/** @brief The first vertex welded into each particle. */
	[[nodiscard]] std::vector<std::uint32_t> ClothParticleVertices(const ClothBuild& a_build);

	/** @brief Horizontal offsets shorter than this say nothing about which side of the pins the cloth hangs on, in Skyrim units. */
	inline constexpr float kClothSideMinOffset = 4.0f;

	/** @brief Cosine below which the cloth's horizontal offset from the pins and the skinned mesh's count as opposite sides. */
	inline constexpr float kClothSideFlipCosine = -0.5f;

	/** @brief Whether the cloth hangs on the other side of the pins from where its skinned mesh does: both horizontal offsets reach kClothSideMinOffset and point apart past kClothSideFlipCosine. */
	[[nodiscard]] bool ClothSideFlipped(const Vec3& a_actualOffset, const Vec3& a_skinnedOffset);

	/** @brief The height the cloth moves with its character this frame: the change in the skeleton root's height while grounded in both frames, so a step is ridden and a jump still swings the cloth. */
	[[nodiscard]] float ClothRideLift(float a_previousZ, float a_currentZ, bool a_grounded);

	/// The bones that carry a cloth's pins, and in skin space the spine between them and the direction from it to the free cloth's middle. No bones when the middle rests at the spine.
	struct ClothFacingBinding
	{
		std::vector<std::pair<std::uint32_t, float>> bones;  ///< Skin bone and its share of the pins' weight.
		Vec3 spine{};
		Vec3 rest{};
	};

	/** @brief Below this cosine between the wearer's up and the world's, the wearer is lying or swimming and has no upright line to lag around. */
	inline constexpr float kClothUprightCosine = 0.5f;

	/** @brief Once per cloth. */
	[[nodiscard]] ClothFacingBinding BindClothFacing(const ClothBuild& a_build, const ClothSkin& a_skin, const std::vector<ClothPinBinding>& a_pins);

	/** @brief Each frame: where the wearer's spine is and which way the cloth should hang from it, or a zero direction when the wearer is not upright. */
	[[nodiscard]] ClothFacing PoseClothFacing(const ClothFacingBinding& a_binding, const ClothSkin& a_skin, const std::vector<Transform>& a_boneWorld);

	struct ClothSwingBinding
	{
		std::uint32_t particle{};
		std::uint32_t vertex{};  ///< The lowest-index vertex welded into the particle.
		float radius{};          ///< How far the particle may stray from the vertex's animated position.
	};

	/** @brief Once per cloth: each free particle with a tether, the vertex that places it and its radius, its tether length times a_swing (radians). Empty when a_swing is not positive. */
	[[nodiscard]] std::vector<ClothSwingBinding> ClothSwingBindings(const ClothBuild& a_build, float a_swing);

	/** @brief Each frame: skins only the bound vertices. */
	[[nodiscard]] std::vector<ClothSwing> ClothSwingTargets(const std::vector<ClothSwingBinding>& a_bindings, const ClothSkin& a_skin, const std::vector<Transform>& a_boneWorld);

	/** @brief Packs three vertex indices per triangle, dropping a trailing partial triple. */
	[[nodiscard]] std::vector<std::array<std::uint32_t, 3>> ClothTrianglesFromIndices(const std::vector<std::uint16_t>& a_indices);
}
