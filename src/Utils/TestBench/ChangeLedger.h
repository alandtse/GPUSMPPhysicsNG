#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <vector>

namespace TestBench
{
	/** @brief What tells one copy of an item from another: its temper, its own enchantment and the ID mods give it. */
	struct ItemInstance
	{
		float health = 1.0f;
		std::uint32_t enchantment = 0;
		std::uint16_t uniqueId = 0;

		bool operator==(const ItemInstance&) const = default;
	};

	/** @brief One worn copy of an item. */
	struct WornItem
	{
		std::uint32_t item = 0;
		bool leftHand = false;
		ItemInstance instance;

		bool operator==(const WornItem&) const = default;
	};

	/** @brief What a character wears and how many of each item it has. */
	struct GearView
	{
		std::vector<WornItem> worn;
		std::map<std::uint32_t, std::int32_t> counts;
	};

	/** @brief What the test tool did to one character, and what it wore before. */
	struct ActorRecord
	{
		std::vector<WornItem> worn;     ///< From before the first change.
		std::set<std::uint32_t> added;  ///< Items the tool put in the inventory, one copy each.
		std::set<std::uint32_t> putOn;  ///< Items the tool equipped, whoever owns them.
		bool due = false;               ///< A restore was asked for but could not finish; it is finished when the character loads.

		bool operator==(const ActorRecord&) const = default;
	};

	/** @brief The steps that put a character back, in the order to take them. */
	struct RestorePlan
	{
		std::vector<WornItem> takeOff;
		std::vector<std::uint32_t> remove;  ///< One copy of each.
		std::vector<WornItem> putOn;
		std::vector<std::uint32_t> missing;  ///< Items the character wore and no longer has.

		/** @return Whether nothing is left to do; an item that is gone cannot be put back on, so it does not count. */
		[[nodiscard]] bool Settled() const noexcept { return takeOff.empty() && remove.empty() && putOn.empty(); }
		/** @return Whether all that is left is to swap a copy for another of the same item in the same hand: the one worn before was changed since, so it cannot be told again. */
		[[nodiscard]] bool OnlyCopiesDiffer() const;
	};

	/** @brief What it takes to bring a_now back to a_record: only gear the tool added or put on comes off, and no more than the one copy it added is removed. */
	[[nodiscard]] RestorePlan PlanActorRestore(const ActorRecord& a_record, const GearView& a_now);

	/** @brief What the test tool changed on an NPC base, which every character made from it shares. */
	struct BaseRecord
	{
		std::optional<std::vector<std::uint32_t>> headParts;
		std::optional<std::uint32_t> hairColor;  ///< 0 for a base that had none.
		bool faceInSave = false;                 ///< The game already kept this base's face in the save before the first change.
	};

	/**
	 * @brief Everything the test tool changed on characters and NPC bases, as it was before the first change.
	 * @details Knows form IDs only. Test characters are recorded like any other until they are removed.
	 */
	class ChangeLedger
	{
	public:
		/** @brief Records what a_actor wears unless it is recorded already; a restore still due is called off, since it is being changed again. */
		void NoteActor(std::uint32_t a_actor, const std::function<std::vector<WornItem>()>& a_readWorn);
		void NoteAdded(std::uint32_t a_actor, std::uint32_t a_item);
		void NotePutOn(std::uint32_t a_actor, std::uint32_t a_item);
		/** @return Whether the tool had added a_item to a_actor; it no longer counts as added. */
		[[nodiscard]] bool TakeAdded(std::uint32_t a_actor, std::uint32_t a_item);
		void MarkDue(std::uint32_t a_actor);
		void ForgetActor(std::uint32_t a_actor);
		[[nodiscard]] const ActorRecord* FindActor(std::uint32_t a_actor) const;
		[[nodiscard]] std::vector<std::uint32_t> Actors() const;

		void NoteHeadParts(std::uint32_t a_base, std::vector<std::uint32_t> a_parts, bool a_faceInSave);
		void NoteHairColor(std::uint32_t a_base, std::uint32_t a_color, bool a_faceInSave);
		[[nodiscard]] const BaseRecord* FindBase(std::uint32_t a_base) const;
		[[nodiscard]] std::vector<std::uint32_t> Bases() const;
		/** @return The base's record when nothing on it is changed any more, so the caller can also undo the save flag. */
		std::optional<BaseRecord> ForgetHeadParts(std::uint32_t a_base);
		/** @copydoc ForgetHeadParts */
		std::optional<BaseRecord> ForgetHairColor(std::uint32_t a_base);

		/** @brief Records how many deaths of a_base the game had counted, unless recorded already. */
		void NoteDeaths(std::uint32_t a_base, std::uint16_t a_count) { deaths.try_emplace(a_base, a_count); }
		[[nodiscard]] std::map<std::uint32_t, std::uint16_t> TakeDeaths();

		void Clear();
		[[nodiscard]] std::size_t Size() const noexcept { return actors.size() + bases.size() + deaths.size(); }

		/** @brief The characters whose restore is still due, as bytes for a save. */
		[[nodiscard]] std::vector<std::uint8_t> EncodeDue() const;
		/**
		 * @brief Adds the characters EncodeDue wrote, all due.
		 * @param a_resolve Turns a form ID of the save into one of this load order, or nothing when its plugin is gone.
		 * @return How many characters were read, or nothing when the bytes are not whole; what was read before the damage is kept.
		 */
		std::optional<std::size_t> DecodeDue(std::span<const std::uint8_t> a_bytes, const std::function<std::optional<std::uint32_t>(std::uint32_t)>& a_resolve);

	private:
		std::optional<BaseRecord> DropIfUnchanged(std::uint32_t a_base);

		std::map<std::uint32_t, ActorRecord> actors;
		std::map<std::uint32_t, BaseRecord> bases;
		std::map<std::uint32_t, std::uint16_t> deaths;
	};
}
