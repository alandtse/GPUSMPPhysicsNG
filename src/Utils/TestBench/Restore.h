#pragma once

#include "ChangeLedger.h"

#include "RE/Skyrim.h"

#include <cstddef>
#include <functional>
#include <string>

namespace TestBench
{
	/**
	 * @brief Removes the test characters and puts every other character and NPC base the test tool changed back as it was before the first change.
	 * @details Safe from any thread and safe to repeat: the work runs on the game thread and only undoes what is still changed.
	 *          Saving the game does the same for everything but the test characters, which are never written to a save.
	 */
	void RestoreEverything();
	/** @brief What the last restore put back and what it could not, in a sentence. Safe from any thread. */
	[[nodiscard]] std::string RestoreReport();
	/** @brief How many characters and NPC bases are changed now, test characters included. Safe from any thread. */
	[[nodiscard]] std::size_t ActiveChanges();

	/** @brief Registers the save, load and revert callbacks. Call once while the plugin loads. */
	void InstallSaveCallbacks();
	/** @brief Starts watching for characters that load with a restore still due. Call once the game data is loaded. */
	void WatchForDueRestores();
	/** @brief The game is about to write a save: puts back everything a save keeps, before it returns. */
	void BeforeSave();
	/** @brief The game is about to load a save: NPC bases outlive a load, so they are put back here. */
	void BeforeLoad();

	/** @brief What the tools that change characters call, so every change is recorded first. Game thread only. */
	class Restorer
	{
	public:
		/** @brief Records a_actor's gear before its first change. */
		void BeforeGearChange(RE::Actor& a_actor);
		void NoteAdded(const RE::Actor& a_actor, const RE::TESBoundObject& a_object);
		void NotePutOn(const RE::Actor& a_actor, const RE::TESBoundObject& a_object);
		/** @return Whether the tool had added a_object to a_actor; it no longer counts as added. */
		[[nodiscard]] bool TakeAdded(const RE::Actor& a_actor, const RE::TESBoundObject& a_object);
		/** @brief Puts a_actor's gear back. @return Whether it is all back; if not, it is finished when the character loads next. */
		bool RestoreGear(RE::Actor& a_actor);
		/** @brief Forgets a_actor's record when nothing on it is changed any more. */
		void ForgetIfSettled(RE::Actor& a_actor);
		/** @brief Forgets a test character that is being removed. */
		void ForgetActor(RE::FormID a_actor);

		/** @brief Gives a_base a_part, recording its own head parts first. */
		void GiveHeadPart(RE::TESNPC& a_base, RE::BGSHeadPart& a_part);
		/** @return Whether a_base had been given a head part and has its own back. */
		bool RestoreHeadParts(RE::TESNPC& a_base);
		/** @brief Sets a_base's hair colour, recording its own first. */
		void GiveHairColor(RE::TESNPC& a_base, RE::BGSColorForm& a_color);
		/** @return Whether a_base's hair colour had been set and is its own again. */
		bool RestoreHairColor(RE::TESNPC& a_base);
		[[nodiscard]] bool HasGivenHairColor(RE::FormID a_base) const;
		[[nodiscard]] bool HasGivenHeadParts(RE::FormID a_base) const;
		/** @return Whether a tool gave or put a_item on a_actor since it was last restored. */
		[[nodiscard]] bool HasGivenItem(RE::FormID a_actor, RE::FormID a_item) const;
		/** @brief The bases changed now. */
		[[nodiscard]] std::vector<RE::TESNPC*> ChangedBases() const;

		/** @brief Records how many deaths of a_base the game has counted, before a test character made from it is killed. */
		void BeforeKill(RE::TESNPC& a_base);

	private:
		friend struct RestorerAccess;
		void Publish();
		ChangeLedger ledger;
	};

	[[nodiscard]] Restorer& GetRestorer();

	/** @brief What a save keeps of a_actor and the tools can change, for comparing before and after; an error when it is not loaded. */
	[[nodiscard]] json ActorState(RE::FormID a_actor);
}
