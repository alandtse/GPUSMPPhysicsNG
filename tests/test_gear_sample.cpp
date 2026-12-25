#include "Utils/TestBench/GearSample.h"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <ranges>
#include <set>

using namespace TestBench;

namespace
{
	constexpr std::uint64_t kNordWoman = 3;
	constexpr std::uint64_t kNordMan = 2;
	constexpr std::uint64_t kLizardMan = 8;
	constexpr std::uint32_t kBodySlot = 4;
	constexpr std::uint32_t kHairSlot = 2;
	constexpr std::uint32_t kCloakSlot = 1u << 16;

	GearPiece Piece(std::string a_key, GearKind a_kind, std::uint32_t a_slots, std::string a_file, std::size_t a_bones = 20, std::vector<std::uint64_t> a_bodies = { kNordMan, kNordWoman })
	{
		return { std::move(a_key), "", a_kind, a_slots, { std::move(a_file) }, a_bones, std::move(a_bodies), 1 };
	}

	/** Forty recolours of one armor from one mod, then a few pieces that are each different. */
	std::vector<GearPiece> LopsidedGear()
	{
		std::vector<GearPiece> pieces;
		for (int index = 0; index < 40; ++index)
			pieces.push_back(Piece("Big.esp|0x" + std::to_string(100 + index), GearKind::Armor, kBodySlot, "skirt.xml"));
		pieces.push_back(Piece("Hair.esp|0x800", GearKind::Wig, kHairSlot, "hair.xml", 60));
		pieces.push_back(Piece("Cloaks.esp|0x801", GearKind::Cloak, kCloakSlot, "cloak.xml", 120));
		pieces.push_back(Piece("Men.esp|0x802", GearKind::Armor, kBodySlot, "kilt.xml", 5, { kNordMan }));
		pieces.push_back(Piece("Tail.esp|0x803", GearKind::BodyPart, 1u << 10, "tail.xml", 12, { kLizardMan }));
		return pieces;
	}

	std::vector<std::string> Keys(const std::vector<GearPiece>& a_pieces, const std::vector<std::size_t>& a_order)
	{
		std::vector<std::string> keys;
		for (const std::size_t index : a_order)
			keys.push_back(a_pieces[index].key);
		return keys;
	}

	const std::vector<Wearer> kWearers{ { "w", kNordWoman }, { "m", kNordMan }, { "l", kLizardMan }, { "w2", kNordWoman } };
}

TEST_CASE("A sample takes every different piece before a second recolour of one", "[testbench][crowd]")
{
	const auto pieces = LopsidedGear();
	for (std::uint32_t seed = 0; seed < 20; ++seed) {
		std::set<std::string> files;
		for (const std::size_t index : SampleOrder(pieces, seed) | std::views::take(5))
			files.insert(pieces[index].files.front());
		CHECK(files.size() == 5);
	}
}

TEST_CASE("A sample depends on the seed and the pieces, not on their order", "[testbench][crowd]")
{
	auto pieces = LopsidedGear();
	const auto first = Keys(pieces, SampleOrder(pieces, 7));
	CHECK(Keys(pieces, SampleOrder(pieces, 8)) != first);
	std::ranges::reverse(pieces);
	CHECK(Keys(pieces, SampleOrder(pieces, 7)) == first);
	CHECK(std::set(first.begin(), first.end()).size() == pieces.size());
}

TEST_CASE("The order a seed gives stays the same between builds", "[testbench][crowd]")
{
	const std::vector<CoverItem> items{ { "a", { "x" } }, { "b", { "x" } }, { "c", { "y" } }, { "d", { "y" } } };
	const auto order = CoverOrder(items, 1, 3);
	REQUIRE(order.size() == 3);
	CHECK(items[order[0]].traits != items[order[1]].traits);
	CHECK(order == CoverOrder(items, 1, 3));
	CHECK(CoverOrder({}, 1, 3).empty());
}

TEST_CASE("Recolours count as variants of one piece", "[testbench][crowd]")
{
	const auto merged = MergeVariants(LopsidedGear());
	REQUIRE(merged.size() == 5);
	CHECK(merged.front().key == "Big.esp|0x100");
	CHECK(merged.front().variants == 40);
}

TEST_CASE("Pieces go only where their slots are free and the body fits", "[testbench][crowd]")
{
	const auto pieces = MergeVariants(LopsidedGear());
	const auto order = SampleOrder(pieces, 3);
	const CrowdPlan plan = PlanCrowd(pieces, order, kWearers, 10, 4);
	CHECK(plan.left.empty());
	std::set<std::size_t> wearers;
	for (const PlannedCharacter& character : plan.characters) {
		CHECK(wearers.insert(character.wearer).second);
		std::uint32_t slots = 0;
		for (const std::size_t index : character.pieces) {
			CHECK((slots & pieces[index].slots) == 0);
			slots |= pieces[index].slots;
			CHECK(std::ranges::contains(pieces[index].bodies, kWearers[character.wearer].body));
		}
	}
}

TEST_CASE("Planning what is left again and again covers every piece once", "[testbench][crowd]")
{
	const auto pieces = LopsidedGear();
	auto left = SampleOrder(pieces, 5);
	std::multiset<std::size_t> placed;
	std::size_t batches = 0;
	while (!left.empty()) {
		REQUIRE(++batches <= pieces.size());
		const CrowdPlan plan = PlanCrowd(pieces, left, kWearers, 3, 2);
		CHECK(plan.characters.size() <= 3);
		for (const PlannedCharacter& character : plan.characters) {
			CHECK(character.pieces.size() <= 2);
			placed.insert(character.pieces.begin(), character.pieces.end());
		}
		left = plan.left;
	}
	CHECK(placed.size() == pieces.size());
	CHECK(std::set(placed.begin(), placed.end()).size() == pieces.size());
}

TEST_CASE("A piece no wearer fits is left over", "[testbench][crowd]")
{
	const std::vector<GearPiece> pieces{ Piece("Tail.esp|0x803", GearKind::BodyPart, 1, "tail.xml", 12, { kLizardMan }) };
	const std::vector<Wearer> women{ { "w", kNordWoman } };
	const std::vector<std::size_t> order{ 0 };
	CHECK_FALSE(FitsAnyone(pieces.front(), women));
	CHECK(FitsAnyone(pieces.front(), kWearers));
	CHECK(PlanCrowd(pieces, order, women, 5, 4).left == order);
}
