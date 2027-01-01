// Unit tests for the claim policy (src/smp/ClaimPolicy.h). Pure; no game dependency.

#include "smp/ClaimPolicy.h"
#include "smp/ExternalSlots.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

using Catch::Approx;
using SmpPhysics::ActorStateRules;
using SmpPhysics::ComesToRest;
using SmpPhysics::HasNoCollisionGeometry;
using SmpPhysics::IdleForActorState;
using SmpPhysics::kSettleLimitSeconds;
using SmpPhysics::kSettleSeconds;
using SmpPhysics::kSettleStillMove;
using SmpPhysics::kSettleWakeMove;
using SmpPhysics::MayClaimWithoutCollision;
using SmpPhysics::ResolveRule;
using SmpPhysics::RuleMode;
using SmpPhysics::Settle;
using SmpPhysics::Settling;
using SmpPhysics::ShortestArc;
using SmpPhysics::Transform;

TEST_CASE("A collision add-on with dynamic bones runs without its absent meshes", "[smpphysics][claimpolicy]")
{
	CHECK(MayClaimWithoutCollision(true, 7));
}

TEST_CASE("A rig with nothing to simulate is still declined", "[smpphysics][claimpolicy]")
{
	CHECK_FALSE(MayClaimWithoutCollision(true, 0));
}

TEST_CASE("A rig whose meshes were found is not a fallback case", "[smpphysics][claimpolicy]")
{
	CHECK_FALSE(MayClaimWithoutCollision(false, 7));
}

TEST_CASE("A hair that shares skin bones with its rig but weights none to a dynamic bone has no collision geometry", "[smpphysics][claimpolicy]")
{
	CHECK(HasNoCollisionGeometry(24, 0));
}

TEST_CASE("A mesh sharing no skin bone with the rig, or one that built spheres, is not a no-geometry case", "[smpphysics][claimpolicy]")
{
	CHECK_FALSE(HasNoCollisionGeometry(0, 0));
	CHECK_FALSE(HasNoCollisionGeometry(24, 90));
}

TEST_CASE("A dead actor's claim idles only under skipDeadActors and never for the player", "[smpphysics][claimpolicy]")
{
	const ActorStateRules on{ true, false, false };
	CHECK(IdleForActorState(on, false, true, false));
	CHECK_FALSE(IdleForActorState(on, true, true, false));
	CHECK_FALSE(IdleForActorState(on, false, false, false));
	CHECK_FALSE(IdleForActorState(ActorStateRules{}, false, true, false));
}

TEST_CASE("A dead wearer's cape comes to rest where their other meshes idle", "[smpphysics][claimpolicy]")
{
	const ActorStateRules cape{ true, false, false, true };
	CHECK_FALSE(IdleForActorState(cape, false, true, false));
	CHECK(ComesToRest(cape, false, true));
	CHECK_FALSE(ComesToRest(cape, true, true));
	CHECK_FALSE(ComesToRest(cape, false, false));
	CHECK_FALSE(ComesToRest(ActorStateRules{ false, false, false, true }, false, true));
	CHECK_FALSE(ComesToRest(ActorStateRules{ true, false, false, false }, false, true));
}

TEST_CASE("A cape stops once its body has lain still, and settles again when the body is moved", "[smpphysics][claimpolicy]")
{
	constexpr float kFrame = 0.1f;
	Settling state;
	Transform body;
	const auto secondsToStop = [&](const auto& a_move) {
		float seconds = 0.0f;
		for (; seconds < 60.0f; seconds += kFrame) {
			a_move(seconds);
			if (Settle(state, body, kFrame))
				break;
		}
		return seconds;
	};
	CHECK(secondsToStop([&](float a_seconds) { body.translation.x = a_seconds < 3.0f ? 50.0f * a_seconds : 150.0f; }) == Approx(3.0f + kSettleSeconds).margin(0.3f));
	body.translation.x += 0.9f * kSettleWakeMove;
	CHECK(Settle(state, body, kFrame));
	body.translation.x += 0.2f * kSettleWakeMove;
	CHECK_FALSE(Settle(state, body, kFrame));
	CHECK(secondsToStop([](float) {}) == Approx(kSettleSeconds).margin(0.3f));
	body.rotation = ShortestArc({ 0.0f, 0.0f, 1.0f }, { 1.0f, 0.0f, 0.0f });
	CHECK_FALSE(Settle(state, body, kFrame));
	CHECK(secondsToStop([&](float) { body.translation.x += 1.5f * kSettleStillMove; }) == Approx(kSettleLimitSeconds).margin(0.3f));
}

TEST_CASE("An invisible actor's hair idles under hideSMPHairWhenInvisible, other meshes keep simulating", "[smpphysics][claimpolicy]")
{
	CHECK(IdleForActorState(ActorStateRules{ false, true, true }, false, false, true));
	CHECK(IdleForActorState(ActorStateRules{ false, true, true }, true, false, true));
	CHECK_FALSE(IdleForActorState(ActorStateRules{ false, true, false }, false, false, true));
	CHECK_FALSE(IdleForActorState(ActorStateRules{ false, true, true }, false, false, false));
	CHECK_FALSE(IdleForActorState(ActorStateRules{ false, false, true }, false, false, true));
}

TEST_CASE("A rule follows hdtSMP64 by default and can be forced either way", "[smpphysics][claimpolicy]")
{
	CHECK(ResolveRule(static_cast<int>(RuleMode::Mirror), true));
	CHECK_FALSE(ResolveRule(static_cast<int>(RuleMode::Mirror), false));
	CHECK(ResolveRule(static_cast<int>(RuleMode::On), false));
	CHECK_FALSE(ResolveRule(static_cast<int>(RuleMode::Off), true));
	CHECK(ResolveRule(99, true));
	CHECK_FALSE(ResolveRule(-1, false));
}

TEST_CASE("Only an invisibility effect that is neither inactive nor dispelled hides its actor", "[smpphysics][claimpolicy]")
{
	CHECK(SmpPhysics::EffectHidesActor(true, false, false));
	CHECK_FALSE(SmpPhysics::EffectHidesActor(false, false, false));
	CHECK_FALSE(SmpPhysics::EffectHidesActor(true, true, false));
	CHECK_FALSE(SmpPhysics::EffectHidesActor(true, false, true));
}
