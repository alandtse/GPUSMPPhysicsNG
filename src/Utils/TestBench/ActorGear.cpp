#include "ActorGear.h"

#include "RE/E/ExtraEnchantment.h"
#include "RE/E/ExtraHealth.h"
#include "RE/E/ExtraUniqueID.h"
#include "RE/E/ExtraWorn.h"
#include "RE/E/ExtraWornLeft.h"

#undef GetObject  // Windows.h turns BGSDefaultObjectManager::GetObject into GetObjectA.

namespace TestBench
{
	namespace
	{
		ItemInstance InstanceOf(const RE::ExtraDataList& a_extra)
		{
			ItemInstance instance;
			if (const auto* health = a_extra.GetByType<RE::ExtraHealth>())
				instance.health = health->health;
			if (const auto* enchantment = a_extra.GetByType<RE::ExtraEnchantment>(); enchantment && enchantment->enchantment)
				instance.enchantment = enchantment->enchantment->GetFormID();
			if (const auto* unique = a_extra.GetByType<RE::ExtraUniqueID>())
				instance.uniqueId = unique->uniqueID;
			return instance;
		}

		/** @brief The extra data of the copy of a_worn.item that is worn in that hand, or of a spare copy when a_spare. */
		RE::ExtraDataList* FindCopy(RE::Actor& a_actor, const WornItem& a_worn, bool a_spare)
		{
			auto* changes = a_actor.GetInventoryChanges();
			if (!changes || !changes->entryList)
				return nullptr;
			for (const RE::InventoryEntryData* entry : *changes->entryList) {
				if (!entry || !entry->object || entry->object->GetFormID() != a_worn.item || !entry->extraLists)
					continue;
				for (RE::ExtraDataList* extra : *entry->extraLists) {
					if (!extra || InstanceOf(*extra) != a_worn.instance)
						continue;
					const bool right = extra->HasType<RE::ExtraWorn>();
					const bool left = extra->HasType<RE::ExtraWornLeft>();
					if (a_spare ? !right && !left : (a_worn.leftHand ? left : right))
						return extra;
				}
			}
			return nullptr;
		}

		/** @brief The hand to name to the engine: only items either hand can hold need one. */
		const RE::BGSEquipSlot* SlotFor(const RE::TESBoundObject& a_object, bool a_leftHand)
		{
			using DefaultObject = RE::BGSDefaultObjectManager::DefaultObject;
			const auto* equip = a_object.As<RE::BGSEquipType>();
			auto* defaults = RE::BGSDefaultObjectManager::GetSingleton();
			if (!equip || !defaults || equip->GetEquipSlot() != defaults->GetObject<RE::BGSEquipSlot>(DefaultObject::kEitherHandEquip))
				return nullptr;
			return defaults->GetObject<RE::BGSEquipSlot>(a_leftHand ? DefaultObject::kLeftHandEquip : DefaultObject::kRightHandEquip);
		}

		std::uint32_t CountToEquip(RE::Actor& a_actor, RE::TESBoundObject& a_object)
		{
			if (!a_object.Is(RE::FormType::Ammo))
				return 1;
			const auto counts = a_actor.GetInventoryCounts([&a_object](RE::TESBoundObject& a_candidate) { return &a_candidate == &a_object; });
			const auto found = counts.find(&a_object);
			return found == counts.end() ? 1u : static_cast<std::uint32_t>(std::max(found->second, 1));
		}
	}

	GearView ReadGear(RE::Actor& a_actor)
	{
		GearView view;
		const auto inventory = a_actor.GetInventory([](RE::TESBoundObject& a_object) { return a_object.Is(RE::FormType::Armor, RE::FormType::Weapon, RE::FormType::Ammo, RE::FormType::Light); });
		for (const auto& [object, entry] : inventory) {
			if (!object)
				continue;
			const RE::FormID item = object->GetFormID();
			view.counts[item] = entry.first;
			if (!entry.second || !entry.second->extraLists)
				continue;
			for (const RE::ExtraDataList* extra : *entry.second->extraLists) {
				if (!extra)
					continue;
				if (extra->HasType<RE::ExtraWorn>())
					view.worn.push_back({ item, false, InstanceOf(*extra) });
				if (extra->HasType<RE::ExtraWornLeft>())
					view.worn.push_back({ item, true, InstanceOf(*extra) });
			}
		}
		return view;
	}

	void PutOn(RE::Actor& a_actor, const WornItem& a_worn)
	{
		auto* object = RE::TESForm::LookupByID<RE::TESBoundObject>(a_worn.item);
		if (object)
			RE::ActorEquipManager::GetSingleton()->EquipObject(&a_actor, object, FindCopy(a_actor, a_worn, true), CountToEquip(a_actor, *object), SlotFor(*object, a_worn.leftHand), false, true, false, true);
	}

	bool RemoveOne(RE::Actor& a_actor, RE::TESBoundObject& a_object)
	{
		const auto count = [&] {
			const auto counts = a_actor.GetInventoryCounts([&a_object](RE::TESBoundObject& a_candidate) { return &a_candidate == &a_object; });
			const auto found = counts.find(&a_object);
			return found == counts.end() ? 0 : found->second;
		};
		const auto before = count();
		a_actor.RemoveItem(&a_object, 1, RE::ITEM_REMOVE_REASON::kRemove, FindCopy(a_actor, { a_object.GetFormID(), false, {} }, true), nullptr);
		return count() < before;
	}

	void TakeOff(RE::Actor& a_actor, const WornItem& a_worn)
	{
		auto* object = RE::TESForm::LookupByID<RE::TESBoundObject>(a_worn.item);
		if (object)
			RE::ActorEquipManager::GetSingleton()->UnequipObject(&a_actor, object, FindCopy(a_actor, a_worn, false), CountToEquip(a_actor, *object), SlotFor(*object, a_worn.leftHand), false, true, false, true);
	}
}
