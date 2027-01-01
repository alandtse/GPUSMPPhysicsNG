// Unit tests for how a held Activate key takes hold of hair and cloth (src/engine/ActivateGateLogic.h).

#include "engine/ActivateGateLogic.h"

#include <catch2/catch_test_macros.hpp>

using namespace SmpPhysics::ActivateGate;
using Answer = HoldLatch::Answer;

namespace
{
	constexpr float kGameSeconds = 0.2f;
	constexpr std::uint64_t kStart = 1000;
}

TEST_CASE("A short press on hair is the game's", "[activategate]")
{
	HoldLatch latch;
	CHECK(latch.Press(kStart) == Answer::Pass);
	CHECK(latch.IsDown(kStart));
	CHECK(latch.Hold(kStart + 100, 0.1f, kGameSeconds, Aim::Person) == Answer::Pass);
	CHECK(latch.Release() == Answer::Pass);
	CHECK_FALSE(latch.IsClosed());
	CHECK_FALSE(latch.IsDown(kStart + 100));
}

TEST_CASE("A press held on hair takes it, and its release does not activate", "[activategate]")
{
	HoldLatch latch;
	REQUIRE(latch.Press(kStart) == Answer::Pass);
	CHECK(latch.Hold(kStart + 400, 0.4f, kGameSeconds, Aim::Person) == Answer::Pass);
	CHECK_FALSE(latch.IsClosed());
	CHECK(latch.Hold(kStart + 500, kPersonHoldSeconds, kGameSeconds, Aim::Person) == Answer::Swallow);
	CHECK(latch.IsClosed());
	CHECK(latch.Hold(kStart + 600, 0.6f, kGameSeconds, Aim::None) == Answer::Swallow);
	CHECK(latch.Release() == Answer::Finish);
	CHECK(latch.IsClosed());
}

TEST_CASE("What nobody wears is taken as soon as the game would take an object", "[activategate]")
{
	HoldLatch latch;
	REQUIRE(latch.Press(kStart) == Answer::Pass);
	CHECK(latch.Hold(kStart + 190, 0.19f, kGameSeconds, Aim::Thing) == Answer::Pass);
	CHECK(latch.Hold(kStart + 200, kGameSeconds, kGameSeconds, Aim::Thing) == Answer::Swallow);
	CHECK(latch.IsClosed());
}

TEST_CASE("A game set to wait longer than the person delay is waited for", "[activategate]")
{
	HoldLatch latch;
	REQUIRE(latch.Press(kStart) == Answer::Pass);
	CHECK(latch.Hold(kStart + 700, 0.7f, 1.0f, Aim::Person) == Answer::Pass);
	CHECK(latch.Hold(kStart + 1000, 1.0f, 1.0f, Aim::Person) == Answer::Swallow);
}

TEST_CASE("The next press lets go, and the game sees none of it", "[activategate]")
{
	HoldLatch latch;
	REQUIRE(latch.Press(kStart) == Answer::Pass);
	REQUIRE(latch.Hold(kStart + 300, 0.3f, kGameSeconds, Aim::Thing) == Answer::Swallow);
	REQUIRE(latch.Release() == Answer::Finish);

	CHECK(latch.Press(kStart + 2000) == Answer::Swallow);
	CHECK_FALSE(latch.IsClosed());
	CHECK_FALSE(latch.IsDown(kStart + 2000));
	CHECK(latch.Hold(kStart + 2900, 0.9f, kGameSeconds, Aim::Thing) == Answer::Swallow);
	CHECK_FALSE(latch.IsClosed());
	CHECK(latch.Release() == Answer::Swallow);

	CHECK(latch.Press(kStart + 4000) == Answer::Pass);
	CHECK(latch.Release() == Answer::Pass);
}

TEST_CASE("Hair that slips away is not taken again by the same press", "[activategate]")
{
	HoldLatch latch;
	REQUIRE(latch.Press(kStart) == Answer::Pass);
	REQUIRE(latch.Hold(kStart + 600, 0.6f, kGameSeconds, Aim::Person) == Answer::Swallow);
	latch.LetGo();
	CHECK(latch.Hold(kStart + 700, 0.7f, kGameSeconds, Aim::Person) == Answer::Swallow);
	CHECK_FALSE(latch.IsClosed());
	CHECK(latch.Release() == Answer::Finish);
	CHECK(latch.Press(kStart + 2000) == Answer::Pass);
}

TEST_CASE("A press whose release a menu took is forgotten", "[activategate]")
{
	HoldLatch latch;
	REQUIRE(latch.Press(kStart) == Answer::Pass);
	CHECK(latch.IsDown(kStart + kKeyStaleMilliseconds - 1));
	CHECK_FALSE(latch.IsDown(kStart + kKeyStaleMilliseconds));

	REQUIRE(latch.Hold(kStart + 600, 0.6f, kGameSeconds, Aim::Person) == Answer::Swallow);
	latch.LetGo();
	CHECK(latch.Press(kStart + 9000) == Answer::Pass);
	CHECK(latch.Hold(kStart + 9100, 0.1f, kGameSeconds, Aim::Person) == Answer::Pass);
	CHECK(latch.Release() == Answer::Pass);
}
