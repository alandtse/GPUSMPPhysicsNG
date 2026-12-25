#pragma once

#include "smp/CardSkin.h"
#include "smp/ClothSkin.h"
#include "smp/SmpRig.h"

#include <vector>

namespace SmpPhysics
{
	/** @brief A skin bone's bind transform copied from the engine's skin-to-bone transform. */
	[[nodiscard]] BindTransform MakeBindTransform(const RE::NiTransform& a_transform) noexcept;

	/** @brief Maps a skin instance's bones onto the rig's dynamic bones and copies their bind transforms; the vertices are read separately. */
	[[nodiscard]] CardSkin MakeCardSkin(const RE::NiSkinInstance& a_skin, const std::vector<RE::NiPointer<RE::NiAVObject>>& a_nodes, const SmpRig& a_rig);

	/** @brief Each skin bone's node name and bind transform, in skin-instance order. */
	[[nodiscard]] std::vector<ClothSkinBone> MakeClothSkinBones(const RE::NiSkinInstance& a_skin);
}
