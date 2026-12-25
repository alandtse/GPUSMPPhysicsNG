#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace TestBench
{
	enum class GearKind
	{
		Hair,  ///< A hair head part, which belongs to the character's base.
		Wig,   ///< An armor in a hair slot.
		Cloak,
		Armor,      ///< Covers the body.
		Accessory,  ///< Any other armor.
		BodyPart    ///< An armor the player cannot wear, such as a race's skin or a tail.
	};
	inline constexpr std::size_t kGearKinds = 6;

	[[nodiscard]] std::string_view GearKindName(GearKind a_kind);

	/** @brief One piece of gear with physics. */
	struct GearPiece
	{
		std::string key;  ///< "plugin|0xLOCALID", the same in every load order.
		std::string name;
		GearKind kind = GearKind::Accessory;
		std::uint32_t slots = 0;            ///< The biped slots it covers, one bit each.
		std::vector<std::string> files;     ///< Its physics files.
		std::size_t bones = 0;              ///< In all its physics files.
		std::vector<std::uint64_t> bodies;  ///< The bodies (race and sex) it fits, sorted.
		std::size_t variants = 1;           ///< How many pieces it stands for, itself included.
	};

	/** @brief A character gear can be put on. */
	struct Wearer
	{
		std::string key;
		std::uint64_t body = 0;
	};

	/** @brief Something to choose, with what makes it different from the others. */
	struct CoverItem
	{
		std::string key;
		std::vector<std::string> traits;
	};

	/**
	 * @brief Orders items so that the first ones differ as much as possible: each pick is the item whose traits were seen least so far.
	 * @details The same items and seed give the same order whatever order they come in; the seed settles ties.
	 * @param a_limit Stop after this many.
	 */
	[[nodiscard]] std::vector<std::size_t> CoverOrder(std::span<const CoverItem> a_items, std::uint32_t a_seed, std::size_t a_limit);

	/** @brief CoverOrder over all of a_pieces, by physics file, kind, slots, plugin, rig size and the bodies they fit. */
	[[nodiscard]] std::vector<std::size_t> SampleOrder(std::span<const GearPiece> a_pieces, std::uint32_t a_seed);

	/** @brief Keeps one of each set of pieces with the same kind, slots, physics files and bodies: the one with the smallest key, counting the others as its variants. */
	[[nodiscard]] std::vector<GearPiece> MergeVariants(std::vector<GearPiece> a_pieces);

	/** @brief One character of a planned crowd and what it wears. */
	struct PlannedCharacter
	{
		std::size_t wearer = 0;
		std::vector<std::size_t> pieces;
	};

	struct CrowdPlan
	{
		std::vector<PlannedCharacter> characters;
		std::vector<std::size_t> left;  ///< The pieces that found no place, in order.
	};

	[[nodiscard]] bool FitsAnyone(const GearPiece& a_piece, std::span<const Wearer> a_wearers);

	/**
	 * @brief Puts pieces on characters in order, each on the first one it fits whose slots are free.
	 * @details A wearer is used once at most, since a hair head part belongs to the base every copy of a character shares.
	 */
	[[nodiscard]] CrowdPlan PlanCrowd(std::span<const GearPiece> a_pieces, std::span<const std::size_t> a_order, std::span<const Wearer> a_wearers, std::size_t a_maxCharacters, std::size_t a_maxPieces);
}
