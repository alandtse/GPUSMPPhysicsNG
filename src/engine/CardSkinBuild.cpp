#include "engine/CardSkinBuild.h"

#include "RE/N/NiSkinData.h"
#include "RE/N/NiSkinInstance.h"

#include <cstdint>
#include <utility>

namespace SmpPhysics
{
	BindTransform MakeBindTransform(const RE::NiTransform& a_transform) noexcept
	{
		BindTransform bind;
		for (int row = 0; row < 3; ++row) {
			for (int column = 0; column < 3; ++column)
				bind.rotation[row][column] = a_transform.rotate.entry[row][column];
		}
		bind.scale = a_transform.scale;
		bind.translation = { a_transform.translate.x, a_transform.translate.y, a_transform.translate.z };
		return bind;
	}

	CardSkin MakeCardSkin(const RE::NiSkinInstance& a_skin, const std::vector<RE::NiPointer<RE::NiAVObject>>& a_nodes, const SmpRig& a_rig)
	{
		CardSkin card;
		const std::uint32_t count = a_skin.skinData->GetBoneCount();
		card.rigBone.assign(count, -1);
		card.bind.resize(count);
		for (std::uint32_t bone = 0; bone < count; ++bone) {
			for (std::size_t rigBone = 0; rigBone < a_nodes.size(); ++rigBone) {
				if (a_nodes[rigBone].get() == a_skin.bones[bone] && !a_rig.bones[rigBone].kinematic) {
					card.rigBone[bone] = static_cast<int>(rigBone);
					break;
				}
			}
			card.bind[bone] = MakeBindTransform(a_skin.skinData->GetBoneDataSkinToBone(bone));
		}
		return card;
	}

	std::vector<ClothSkinBone> MakeClothSkinBones(const RE::NiSkinInstance& a_skin)
	{
		std::vector<ClothSkinBone> bones;
		if (!a_skin.skinData)
			return bones;
		const std::uint32_t count = a_skin.skinData->GetBoneCount();
		bones.reserve(count);
		for (std::uint32_t bone = 0; bone < count; ++bone) {
			const RE::NiAVObject* node = a_skin.bones ? a_skin.bones[bone] : nullptr;
			ClothSkinBone skinBone;
			skinBone.name = node ? OriginalBoneName(node->name.c_str()) : std::string_view{};
			skinBone.bind = ScaledBind(MakeBindTransform(a_skin.skinData->GetBoneDataSkinToBone(bone)), node ? node->world.scale : 1.0f);
			bones.push_back(std::move(skinBone));
		}
		return bones;
	}
}
