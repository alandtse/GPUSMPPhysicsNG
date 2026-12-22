// Unit tests for keeping another body's capsule in the collider slot it had, so its driver moves with it.

#include "smp/ExternalSlots.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <array>
#include <limits>
#include <vector>

using Catch::Approx;
using SmpPhysics::AssignExternalSlots;
using SmpPhysics::ExternalProxy;
using SmpPhysics::ExternalSlot;
using SmpPhysics::kExternalColliderSlots;
using SmpPhysics::Vec3;

namespace
{
	constexpr float kMaxMove = 24.0f;
	using Slots = std::array<ExternalSlot, kExternalColliderSlots>;

	ExternalProxy Capsule(std::uint32_t a_owner, const Vec3& a_middle, const Vec3& a_half, float a_radius = 3.0f)
	{
		return { a_owner, a_middle - a_half, a_middle + a_half, a_radius };
	}

	int SlotHolding(const Slots& a_slots, std::uint32_t a_owner, float a_radius)
	{
		for (std::size_t slot = 0; slot < a_slots.size(); ++slot) {
			if (a_slots[slot].used && a_slots[slot].proxy.owner == a_owner && a_slots[slot].proxy.radius == a_radius)
				return static_cast<int>(slot);
		}
		return -1;
	}
}

TEST_CASE("Capsules new to their slots are all fresh", "[externalslots]")
{
	Slots slots{};
	const std::vector<ExternalProxy> proxies{ Capsule(1, { 0, 0, 0 }, { 0, 0, 5 }), Capsule(2, { 50, 0, 0 }, { 5, 0, 0 }) };
	const std::uint32_t fresh = AssignExternalSlots(slots, proxies, kMaxMove);
	CHECK(fresh == 0b11u);
	CHECK(slots[0].used);
	CHECK(slots[1].used);
	CHECK_FALSE(slots[2].used);
}

TEST_CASE("A capsule that moved a little keeps its slot and is not fresh, whatever order it arrives in", "[externalslots]")
{
	Slots slots{};
	AssignExternalSlots(slots, std::vector<ExternalProxy>{ Capsule(1, { 0, 0, 0 }, { 0, 0, 5 }, 3.0f), Capsule(2, { 50, 0, 0 }, { 5, 0, 0 }, 4.0f) }, kMaxMove);
	const int first = SlotHolding(slots, 1, 3.0f);
	const int second = SlotHolding(slots, 2, 4.0f);

	const std::uint32_t fresh = AssignExternalSlots(slots, std::vector<ExternalProxy>{ Capsule(2, { 52, 1, 0 }, { 5, 0, 0 }, 4.0f), Capsule(1, { 3, 0, 0 }, { 0, 0, 5 }, 3.0f) }, kMaxMove);
	CHECK(fresh == 0u);
	CHECK(SlotHolding(slots, 1, 3.0f) == first);
	CHECK(SlotHolding(slots, 2, 4.0f) == second);
}

TEST_CASE("Two capsules of one owner each continue the slot nearest them", "[externalslots]")
{
	Slots slots{};
	AssignExternalSlots(slots, std::vector<ExternalProxy>{ Capsule(7, { 0, 0, 0 }, { 0, 0, 5 }), Capsule(7, { 20, 0, 0 }, { 0, 0, 5 }) }, kMaxMove);
	const std::uint32_t fresh = AssignExternalSlots(slots, std::vector<ExternalProxy>{ Capsule(7, { 21, 0, 0 }, { 0, 0, 5 }), Capsule(7, { 1, 0, 0 }, { 0, 0, 5 }) }, kMaxMove);
	CHECK(fresh == 0u);
	CHECK(slots[0].proxy.segmentA.x == Approx(1.0f));
	CHECK(slots[1].proxy.segmentA.x == Approx(21.0f));
}

TEST_CASE("Another owner, a far jump or another radius makes a slot fresh", "[externalslots]")
{
	Slots slots{};
	AssignExternalSlots(slots, std::vector<ExternalProxy>{ Capsule(1, { 0, 0, 0 }, { 0, 0, 5 }) }, kMaxMove);
	CHECK(AssignExternalSlots(slots, std::vector<ExternalProxy>{ Capsule(2, { 0, 0, 0 }, { 0, 0, 5 }) }, kMaxMove) != 0u);
	CHECK(AssignExternalSlots(slots, std::vector<ExternalProxy>{ Capsule(2, { 100, 0, 0 }, { 0, 0, 5 }) }, kMaxMove) != 0u);
	CHECK(AssignExternalSlots(slots, std::vector<ExternalProxy>{ Capsule(2, { 100, 0, 0 }, { 0, 0, 5 }, 9.0f) }, kMaxMove) != 0u);
	CHECK(AssignExternalSlots(slots, std::vector<ExternalProxy>{ Capsule(2, { 101, 0, 0 }, { 0, 0, 5 }, 9.0f) }, kMaxMove) == 0u);
}

TEST_CASE("A slot left empty is fresh when a capsule returns to it", "[externalslots]")
{
	Slots slots{};
	AssignExternalSlots(slots, std::vector<ExternalProxy>{ Capsule(1, { 0, 0, 0 }, { 0, 0, 5 }) }, kMaxMove);
	CHECK(AssignExternalSlots(slots, std::vector<ExternalProxy>{}, kMaxMove) == 0u);
	CHECK_FALSE(slots[0].used);
	CHECK(AssignExternalSlots(slots, std::vector<ExternalProxy>{ Capsule(1, { 0, 0, 0 }, { 0, 0, 5 }) }, kMaxMove) == 0b1u);
}

TEST_CASE("The slot's driver puts the local capsule back where the proxy is", "[externalslots]")
{
	Slots slots{};
	const ExternalProxy proxy = Capsule(1, { 10, 20, 30 }, { 3, 4, 0 });
	AssignExternalSlots(slots, std::vector<ExternalProxy>{ proxy }, kMaxMove);
	const SmpPhysics::Transform world = SmpPhysics::ExternalSlotWorld(slots[0]);
	const SmpPhysics::Collider local = SmpPhysics::ExternalSlotCollider(slots[0], 5);
	CHECK(local.driverIndex == 5);
	CHECK(local.radius == 3.0f);
	const Vec3 a = world.TransformPoint(local.segmentA);
	const Vec3 b = world.TransformPoint(local.segmentB);
	CHECK(a.x == Approx(proxy.segmentA.x).margin(1e-4));
	CHECK(a.y == Approx(proxy.segmentA.y).margin(1e-4));
	CHECK(a.z == Approx(proxy.segmentA.z).margin(1e-4));
	CHECK(b.x == Approx(proxy.segmentB.x).margin(1e-4));
	CHECK(b.y == Approx(proxy.segmentB.y).margin(1e-4));
	CHECK(b.z == Approx(proxy.segmentB.z).margin(1e-4));
}

TEST_CASE("A capsule that swings through pointing straight down keeps its ends", "[externalslots]")
{
	Slots slots{};
	// Swing the axis from +Z through -Z in steps: a rotation rebuilt from +Z each frame would flip near -Z.
	const float half = 5.0f;
	Vec3 previousEnd{};
	for (int step = 0; step <= 24; ++step) {
		const float angle = 3.14159265f * 2.0f * static_cast<float>(step) / 24.0f;
		const ExternalProxy proxy = Capsule(1, { 0, 0, 0 }, { std::sin(angle) * half, 0.0f, std::cos(angle) * half });
		const std::uint32_t fresh = AssignExternalSlots(slots, std::vector<ExternalProxy>{ proxy }, kMaxMove);
		CHECK((fresh != 0u) == (step == 0));
		const SmpPhysics::Transform world = SmpPhysics::ExternalSlotWorld(slots[0]);
		const Vec3 end = world.TransformPoint(SmpPhysics::ExternalSlotCollider(slots[0], 0).segmentB);
		CHECK(end.x == Approx(proxy.segmentB.x).margin(1e-3));
		CHECK(end.z == Approx(proxy.segmentB.z).margin(1e-3));
		// A point off the axis turns smoothly with it: a flip would throw it across the capsule.
		const Vec3 side = world.TransformPoint({ 3.0f, 0.0f, 0.0f });
		if (step > 0)
			CHECK(SmpPhysics::Length(side - previousEnd) < 2.0f);
		previousEnd = side;
	}
}

TEST_CASE("The shortest arc turns one direction into another, a half turn included", "[externalslots]")
{
	const Vec3 up{ 0, 0, 1 };
	const Vec3 turned = SmpPhysics::ShortestArc(up, { 1, 0, 0 }).Rotate(up);
	CHECK(turned.x == Approx(1.0f).margin(1e-5));
	const Vec3 flipped = SmpPhysics::ShortestArc(up, { 0, 0, -1 }).Rotate(up);
	CHECK(flipped.z == Approx(-1.0f).margin(1e-4));
}

TEST_CASE("The shortest arc leaves a non-finite direction unrotated", "[externalslots]")
{
	const float nan = std::numeric_limits<float>::quiet_NaN();
	const Vec3 up{ 0, 0, 1 };
	const Vec3 same = SmpPhysics::ShortestArc(up, { nan, 0, 0 }).Rotate(up);
	CHECK(same.z == Approx(1.0f).margin(1e-6));
}
