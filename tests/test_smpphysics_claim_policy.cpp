// Unit tests for the claim policy (src/smp/ClaimPolicy.h). Pure; no game dependency.

#include "smp/ClaimPolicy.h"

#include <catch2/catch_test_macros.hpp>

using SmpPhysics::ActorStateRules;
using SmpPhysics::HasNoCollisionGeometry;
using SmpPhysics::IdleForActorState;
using SmpPhysics::MayClaimWithoutCollision;
using SmpPhysics::ResolveRule;
using SmpPhysics::RuleMode;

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
