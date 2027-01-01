#include "Utils/TestBench/ChangeLedger.h"

#include <catch2/catch_test_macros.hpp>

using namespace TestBench;

namespace
{
	constexpr std::uint32_t kPlayer = 0x14;
	constexpr std::uint32_t kHelmet = 0x100;
	constexpr std::uint32_t kSword = 0x200;
	constexpr std::uint32_t kWig = 0x300;

	const WornItem kWornHelmet{ kHelmet, false, {} };
	const WornItem kTemperedRight{ kSword, false, { 1.3f, 0, 0 } };
	const WornItem kPlainLeft{ kSword, true, {} };
	const WornItem kWornWig{ kWig, false, {} };

	std::optional<std::uint32_t> Same(std::uint32_t a_id)
	{
		return a_id;
	}

	ActorRecord WigOverHelmet(bool a_owned)
	{
		ActorRecord record;
		record.worn = { kWornHelmet };
		if (!a_owned)
			record.added = { kWig };
		record.putOn = { kWig };
		return record;
	}
}

TEST_CASE("A wig the tool added is removed and the helmet it pushed off goes back on", "[testbench][restore]")
{
	const RestorePlan plan = PlanActorRestore(WigOverHelmet(false), { { kWornWig }, { { kHelmet, 1 }, { kWig, 1 } } });
	CHECK(plan.takeOff == std::vector{ kWornWig });
	CHECK(plan.remove == std::vector{ kWig });
	CHECK(plan.putOn == std::vector{ kWornHelmet });
	CHECK(plan.missing.empty());
}

TEST_CASE("An item the character already owned comes off but stays in the inventory", "[testbench][restore]")
{
	const RestorePlan plan = PlanActorRestore(WigOverHelmet(true), { { kWornWig }, { { kHelmet, 1 }, { kWig, 2 } } });
	CHECK(plan.takeOff == std::vector{ kWornWig });
	CHECK(plan.remove.empty());
}

TEST_CASE("Only the one added copy is removed when the character has gained more since", "[testbench][restore]")
{
	const RestorePlan plan = PlanActorRestore(WigOverHelmet(false), { { kWornHelmet }, { { kHelmet, 1 }, { kWig, 3 } } });
	CHECK(plan.remove == std::vector{ kWig });
	CHECK(plan.takeOff.empty());
}

TEST_CASE("Each hand gets its own copy back", "[testbench][restore]")
{
	ActorRecord record;
	record.worn = { kTemperedRight, kPlainLeft };
	record.putOn = { kSword };
	SECTION("both hands empty")
	{
		CHECK(PlanActorRestore(record, { {}, { { kSword, 2 } } }).putOn == record.worn);
	}
	SECTION("the plain copy sits in the right hand")
	{
		const WornItem plainRight{ kSword, false, {} };
		const RestorePlan plan = PlanActorRestore(record, { { plainRight }, { { kSword, 2 } } });
		CHECK(plan.takeOff == std::vector{ plainRight });
		CHECK(plan.putOn == record.worn);
	}
}

TEST_CASE("Gear the user put on during the test stays on", "[testbench][restore]")
{
	const WornItem boots{ 0x400, false, {} };
	const RestorePlan plan = PlanActorRestore(WigOverHelmet(false), { { kWornHelmet, boots }, { { kHelmet, 1 }, { 0x400, 1 } } });
	CHECK(plan.Settled());
}

TEST_CASE("A worn item that is gone is reported and does not keep the restore open", "[testbench][restore]")
{
	const RestorePlan plan = PlanActorRestore(WigOverHelmet(false), { {}, {} });
	CHECK(plan.missing == std::vector{ kHelmet });
	CHECK(plan.Settled());
}

TEST_CASE("One of two worn copies that is gone is reported and only the other goes back on", "[testbench][restore]")
{
	const WornItem right{ kSword, false, {} };
	ActorRecord record;
	record.worn = { right, kPlainLeft };
	const RestorePlan both = PlanActorRestore(record, { {}, { { kSword, 1 } } });
	CHECK(both.putOn == std::vector{ right });
	CHECK(both.missing == std::vector{ kSword });
	const RestorePlan after = PlanActorRestore(record, { { right }, { { kSword, 1 } } });
	CHECK(after.Settled());
	CHECK(after.missing == std::vector{ kSword });
}

TEST_CASE("A copy tempered since does not keep the restore open", "[testbench][restore]")
{
	ActorRecord record;
	record.worn = { { kSword, false, {} } };
	record.putOn = { kSword };
	const RestorePlan plan = PlanActorRestore(record, { { kTemperedRight }, { { kSword, 1 } } });
	CHECK_FALSE(plan.Settled());
	CHECK(plan.OnlyCopiesDiffer());
	CHECK_FALSE(PlanActorRestore(record, { {}, { { kSword, 1 } } }).OnlyCopiesDiffer());
	CHECK_FALSE(PlanActorRestore(WigOverHelmet(false), { { kWornHelmet }, { { kHelmet, 1 }, { kWig, 1 } } }).OnlyCopiesDiffer());
}

TEST_CASE("A restored character has nothing left to do", "[testbench][restore]")
{
	CHECK(PlanActorRestore(WigOverHelmet(false), { { kWornHelmet }, { { kHelmet, 1 } } }).Settled());
}

TEST_CASE("The ledger keeps what was worn before the first change only", "[testbench][restore]")
{
	ChangeLedger ledger;
	ledger.NoteActor(kPlayer, [] { return std::vector{ kWornHelmet }; });
	ledger.NoteActor(kPlayer, [] { return std::vector{ kWornWig }; });
	CHECK(ledger.FindActor(kPlayer)->worn == std::vector{ kWornHelmet });
}

TEST_CASE("Changing a character again calls off its due restore", "[testbench][restore]")
{
	ChangeLedger ledger;
	const auto worn = [] { return std::vector{ kWornHelmet }; };
	ledger.NoteActor(kPlayer, worn);
	ledger.MarkDue(kPlayer);
	CHECK(ledger.FindActor(kPlayer)->due);
	ledger.NoteActor(kPlayer, worn);
	CHECK_FALSE(ledger.FindActor(kPlayer)->due);
}

TEST_CASE("An item the tool added is taken back once, from its own owner", "[testbench][restore]")
{
	ChangeLedger ledger;
	ledger.NoteAdded(kPlayer, kWig);
	ledger.NoteAdded(kPlayer, kWig);
	CHECK_FALSE(ledger.TakeAdded(kPlayer, kHelmet));
	CHECK_FALSE(ledger.TakeAdded(0x15, kWig));
	CHECK(ledger.TakeAdded(kPlayer, kWig));
	CHECK_FALSE(ledger.TakeAdded(kPlayer, kWig));
}

TEST_CASE("A base is dropped once its hair and its colour are both back, with its first save flag", "[testbench][restore]")
{
	ChangeLedger ledger;
	ledger.NoteHeadParts(0xA2C8E, { 1, 2 }, false);
	ledger.NoteHeadParts(0xA2C8E, { 1, 3 }, true);
	ledger.NoteHairColor(0xA2C8E, 0, true);
	CHECK(ledger.FindBase(0xA2C8E)->headParts == std::vector<std::uint32_t>{ 1, 2 });
	CHECK_FALSE(ledger.ForgetHeadParts(0xA2C8E));
	const auto dropped = ledger.ForgetHairColor(0xA2C8E);
	REQUIRE(dropped);
	CHECK_FALSE(dropped->faceInSave);
	CHECK(ledger.Size() == 0);
	CHECK_FALSE(ledger.ForgetHairColor(0xA2C8E));
}

TEST_CASE("Only restores still due go to the save and come back the same", "[testbench][restore]")
{
	ChangeLedger ledger;
	ledger.NoteActor(kPlayer, [] { return std::vector{ kTemperedRight, kPlainLeft }; });
	ledger.NoteAdded(kPlayer, kWig);
	ledger.NotePutOn(kPlayer, kWig);
	CHECK(ledger.EncodeDue().empty());
	ledger.MarkDue(kPlayer);
	ledger.NoteActor(0x99, [] { return std::vector<WornItem>{}; });

	ChangeLedger later;
	CHECK(later.DecodeDue(ledger.EncodeDue(), Same) == 1);
	CHECK(later.Actors() == std::vector{ kPlayer });
	CHECK(*later.FindActor(kPlayer) == *ledger.FindActor(kPlayer));
}

TEST_CASE("A load order without an item's plugin drops the item, and without the character's drops the character", "[testbench][restore]")
{
	ChangeLedger ledger;
	ledger.NoteActor(kPlayer, [] { return std::vector{ kWornHelmet, kWornWig }; });
	ledger.MarkDue(kPlayer);
	const auto bytes = ledger.EncodeDue();

	ChangeLedger noWig;
	CHECK(noWig.DecodeDue(bytes, [](std::uint32_t a_id) { return a_id == kWig ? std::nullopt : std::optional(a_id); }) == 1);
	CHECK(noWig.FindActor(kPlayer)->worn == std::vector{ kWornHelmet });

	ChangeLedger noActor;
	CHECK(noActor.DecodeDue(bytes, [](std::uint32_t a_id) { return a_id == kPlayer ? std::nullopt : std::optional(a_id); }) == 0);
	CHECK(noActor.Size() == 0);
}

TEST_CASE("Damaged bytes are refused at any length", "[testbench][restore]")
{
	ChangeLedger ledger;
	ledger.NoteActor(kPlayer, [] { return std::vector{ kWornHelmet }; });
	ledger.MarkDue(kPlayer);
	const auto bytes = ledger.EncodeDue();
	for (std::size_t length = 1; length < bytes.size(); ++length) {
		ChangeLedger later;
		CHECK_FALSE(later.DecodeDue(std::span(bytes).first(length), Same));
	}
	ChangeLedger later;
	CHECK_FALSE(later.DecodeDue(std::vector<std::uint8_t>(8, 0xFF), Same));
	CHECK(later.DecodeDue({}, Same) == 0);
}
