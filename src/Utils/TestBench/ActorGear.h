#pragma once

#include "ChangeLedger.h"

#include "RE/Skyrim.h"

namespace TestBench
{
	/** @brief What a_actor wears (armor, weapons, ammo and torches) and how many of each it has. Game thread only. */
	[[nodiscard]] GearView ReadGear(RE::Actor& a_actor);

	/** @brief Equips the copy of a_worn.item that a_worn names, in the hand it names; any copy when that one is gone. Game thread only. */
	void PutOn(RE::Actor& a_actor, const WornItem& a_worn);

	/** @brief Unequips a_worn from the hand it is in. Game thread only. */
	void TakeOff(RE::Actor& a_actor, const WornItem& a_worn);

	/** @brief Removes one copy of a_object, a plain one that is not worn when there is one. @return Whether the actor has one less. Game thread only. */
	bool RemoveOne(RE::Actor& a_actor, RE::TESBoundObject& a_object);
}
