// Unit tests for resolving a rig bone to the node its mesh is skinned to (src/smp/BoundBones.h).
// Pure logic; no game/D3D dependency.

#include "smp/BoundBones.h"

#include <catch2/catch_test_macros.hpp>

#include <string_view>
#include <vector>

using namespace SmpPhysics;

TEST_CASE("A rig bone resolves to the node its mesh is skinned to before the skeleton's", "[smpphysics][boundbones]")
{
	// A severed head: the skeleton keeps its head bone and the mesh is bound to the clone in the limb node.
	int skeletonHead = 0;
	int clonedHead = 0;
	int skeletonSpine = 0;
	BoundBones<int> bound;
	bound.Add("NPC Head [Head]", &clonedHead);

	CHECK(bound.Resolve("NPC Head [Head]", &skeletonHead) == &clonedHead);
	CHECK(bound.Resolve("NPC Spine2 [Spn2]", &skeletonSpine) == &skeletonSpine);
	CHECK(bound.Resolve("Absent", nullptr) == nullptr);
}

TEST_CASE("The first node bound under a name is kept, and empty entries are ignored", "[smpphysics][boundbones]")
{
	int first = 0;
	int second = 0;
	int skeleton = 0;
	BoundBones<int> bound;
	bound.Add("Bone", &first);
	bound.Add("Bone", &second);
	bound.Add("", &second);
	bound.Add("Null", nullptr);

	CHECK(bound.Resolve("Bone", &skeleton) == &first);
	CHECK(bound.Resolve("", &skeleton) == &skeleton);
	CHECK(bound.Resolve("Null", &skeleton) == &skeleton);
}

namespace
{
	struct Item
	{
		Item* parent{};
		std::string_view name{};
	};
	Item* ParentOf(Item* a_item) { return a_item->parent; }

	Item* BoneTheGameAnimates(Item* a_node, Item* a_skeleton, std::vector<Item*> a_scene)
	{
		return AnimatedBone(
			a_node, a_skeleton, ParentOf, [](const Item* a_item) { return a_item->name; },
			[&a_scene](Item* a_root, std::string_view a_name) -> Item* {
				for (Item* item : a_scene) {
					for (Item* above = item; above && item->name == a_name; above = above->parent) {
						if (above == a_root)
							return item;
					}
				}
				return nullptr;
			});
	}
}

TEST_CASE("Unbound rig bones are looked up in the subtree most bound bones hang in", "[smpphysics][boundbones]")
{
	// scene > skeleton root > { NPC > head > hair, limb > clonedHead > clonedHair }
	Item scene;
	Item skeletonRoot{ &scene };
	Item npc{ &skeletonRoot };
	Item head{ &npc };
	Item hair{ &head };
	Item limb{ &skeletonRoot };
	Item clonedHead{ &limb };
	Item clonedHair{ &clonedHead };
	Item stray;

	CHECK(SubtreeRoot(&hair, &npc, ParentOf) == &npc);
	CHECK(SubtreeRoot(&npc, &npc, ParentOf) == &npc);
	CHECK(SubtreeRoot(&clonedHair, &npc, ParentOf) == &limb);
	CHECK(SubtreeRoot(&stray, &npc, ParentOf) == nullptr);

	BoundBones<Item> ordinary;
	ordinary.Add("Head", &head);
	ordinary.Add("Hair", &hair);
	CHECK(ordinary.CommonRoot(&npc, ParentOf) == &npc);

	BoundBones<Item> severed;
	severed.Add("Head", &clonedHead);
	severed.Add("Hair", &clonedHair);
	severed.Add("Spine", &npc);
	CHECK(severed.CommonRoot(&npc, ParentOf) == &limb);

	CHECK(BoundBones<Item>{}.CommonRoot(&npc, ParentOf) == &npc);
}

TEST_CASE("A clone hdtSMP64 made of a bone gives way to the bone the game animates", "[smpphysics][boundbones]")
{
	// scene > skeleton root > { NPC > { head, cloned head, cloned cape bone }, limb > { severed head, its cloned head } }
	Item scene;
	Item skeletonRoot{ &scene };
	Item npc{ &skeletonRoot, "NPC" };
	Item head{ &npc, "NPC Head [Head]" };
	Item clonedHead{ &npc, "hdtSSEPhysics_AutoRename_Armor_00000005 NPC Head [Head]" };
	Item capeBone{ &npc, "hdtSSEPhysics_AutoRename_Armor_00000005 CB 01 2" };
	Item limb{ &skeletonRoot, "limb" };
	Item severedHead{ &limb, "NPC Head [Head]" };
	Item severedClone{ &limb, "hdtSSEPhysics_AutoRename_Head_00000005 NPC Head [Head]" };
	Item stray{ nullptr, "hdtSSEPhysics_AutoRename_Armor_00000005 NPC Head [Head]" };
	const std::vector<Item*> all{ &npc, &head, &clonedHead, &capeBone, &limb, &severedHead, &severedClone };

	CHECK(BoneTheGameAnimates(&clonedHead, &npc, all) == &head);
	CHECK(BoneTheGameAnimates(&severedClone, &npc, all) == &severedHead);
	CHECK(BoneTheGameAnimates(&head, &npc, all) == &head);
	CHECK(BoneTheGameAnimates(&severedHead, &npc, all) == &severedHead);
	CHECK(BoneTheGameAnimates(&capeBone, &npc, all) == &capeBone);
	CHECK(BoneTheGameAnimates(&stray, &npc, all) == &stray);
	CHECK(BoneTheGameAnimates(nullptr, &npc, all) == nullptr);
}
