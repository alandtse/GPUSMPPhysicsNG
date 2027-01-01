#pragma once

#include "smp/SolverCommon.h"

#include <cstddef>

namespace SmpPhysics
{
	/**
	 * @brief Whether a rig whose collision could not be built may still be claimed, without collision.
	 * @param a_noGeometry The rig's meshes gave no collision geometry: a collision add-on whose meshes are not on the actor, or a hair whose
	 *                     mesh matches the rig but weights no vertex to a dynamic bone above the file's threshold.
	 * @details hdtSMP64 simulates such a rig without collision, and its dynamic bones still move on their own. A rig with no dynamic bone
	 *          has nothing to simulate.
	 */
	[[nodiscard]] constexpr bool MayClaimWithoutCollision(bool a_noGeometry, int a_dynamicBones) noexcept
	{
		return a_noGeometry && a_dynamicBones > 0;
	}

	/**
	 * @brief Whether a hair mesh that built no collision spheres is a valid rig with nothing to collide, not a mesh that does not belong to it.
	 * @details A mesh sharing no skin bone with the rig is the wrong mesh for the file; one that shares bones but has no vertex weighted
	 *          to a dynamic bone above the threshold is a hair the file simply gives no collision to.
	 */
	[[nodiscard]] constexpr bool HasNoCollisionGeometry(std::size_t a_mappedSkinBones, int a_sphereCount) noexcept
	{
		return a_sphereCount == 0 && a_mappedSkinBones > 0;
	}

	/** @brief How a rule that hdtSMP64 has a setting for is decided here. */
	enum class RuleMode : int
	{
		Mirror,  ///< Follows hdtSMP64's own setting.
		On,
		Off,
	};

	/** @brief The rule's value for a mode; a stored value outside the modes mirrors hdtSMP64. */
	[[nodiscard]] constexpr bool ResolveRule(int a_mode, bool a_hdtValue) noexcept
	{
		switch (static_cast<RuleMode>(a_mode)) {
		case RuleMode::On:
			return true;
		case RuleMode::Off:
			return false;
		default:
			return a_hdtValue;
		}
	}

	/** @brief Whether one active effect is hiding its actor: an invisibility effect that is neither inactive nor dispelled. */
	[[nodiscard]] constexpr bool EffectHidesActor(bool a_isInvisibility, bool a_inactive, bool a_dispelled) noexcept
	{
		return a_isInvisibility && !a_inactive && !a_dispelled;
	}

	/** @brief What the actor's state says about a claim, as hdtSMP64's skipDeadActors and hideSMPHairWhenInvisible rules. */
	struct ActorStateRules
	{
		bool skipDead{};           ///< hdtSMP64's skipDeadActors.
		bool hideWhenInvisible{};  ///< hdtSMP64's hideSMPHairWhenInvisible.
		bool headPart{};           ///< The claim is a head part; only hair is hidden for invisibility.
		bool cape{};               ///< The claim is a cape, which drapes over a dead wearer before it stops; see ComesToRest.
	};

	/**
	 * @brief Whether the actor's state leaves a claim idle, drawn by the engine and not simulated.
	 * @details The player is never skipped for being dead, as in hdtSMP64. An idle hair is the engine's own geometry, which the
	 *          invisibility shader hides, where a GPU-skinned hair would escape it.
	 */
	[[nodiscard]] constexpr bool IdleForActorState(const ActorStateRules& a_rules, bool a_isPlayer, bool a_isDead, bool a_isInvisible) noexcept
	{
		return (a_rules.skipDead && !a_rules.cape && !a_isPlayer && a_isDead) || (a_rules.hideWhenInvisible && a_rules.headPart && a_isInvisible);
	}

	/** @brief Whether the actor's death lets a claim settle over the body and then stop, instead of leaving it idle at once. */
	[[nodiscard]] constexpr bool ComesToRest(const ActorStateRules& a_rules, bool a_isPlayer, bool a_isDead) noexcept
	{
		return a_rules.skipDead && a_rules.cape && !a_isPlayer && a_isDead;
	}

	inline constexpr float kSettleSeconds = 5.0f;        ///< How long a body lies still before its cape stops; a dropped cape was steady after about 4.
	inline constexpr float kSettleLimitSeconds = 20.0f;  ///< A cape stops after this long even over a body that never lies quite still.
	inline constexpr float kSettleStillMove = 2.0f;      ///< A body that moves no farther than this lies still.
	inline constexpr float kSettleWakeMove = 8.0f;       ///< A body that moves farther than this takes a stopped cape's drape out of place.
	inline constexpr float kSettleWakeTurn = 0.35f;      ///< The same for a turn, in radians.

	/** @brief How far a cape over a dead body has come to rest. */
	struct Settling
	{
		Transform body{};  ///< Where the body was when it last moved, or when the cape stopped.
		float still{};     ///< Seconds the body has lain still.
		float elapsed{};   ///< Seconds since the cape last started to settle.
		bool started{};
		bool stopped{};
	};

	/** @brief Advances a_state by a frame and returns whether the cape stays stopped in its drape. */
	[[nodiscard]] inline bool Settle(Settling& a_state, const Transform& a_body, float a_delta) noexcept
	{
		const float moved = Length(a_body.translation - a_state.body.translation);
		const float turned = TurnAngle(a_state.body.rotation, a_body.rotation);
		if (a_state.stopped && moved <= kSettleWakeMove && turned <= kSettleWakeTurn)
			return true;
		if (!a_state.started || a_state.stopped)
			a_state = { .body = a_body, .started = true };
		a_state.elapsed += a_delta;
		a_state.still += a_delta;
		if (moved > kSettleStillMove || turned > kSettleWakeTurn) {
			a_state.body = a_body;
			a_state.still = 0.0f;
		}
		a_state.stopped = a_state.still >= kSettleSeconds || a_state.elapsed >= kSettleLimitSeconds;
		if (a_state.stopped)
			a_state.body = a_body;
		return a_state.stopped;
	}
}
