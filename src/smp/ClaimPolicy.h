#pragma once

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
	};

	/**
	 * @brief Whether the actor's state leaves a claim idle, drawn by the engine and not simulated.
	 * @details The player is never skipped for being dead, as in hdtSMP64. An idle hair is the engine's own geometry, which the
	 *          invisibility shader hides, where a GPU-skinned hair would escape it.
	 */
	[[nodiscard]] constexpr bool IdleForActorState(const ActorStateRules& a_rules, bool a_isPlayer, bool a_isDead, bool a_isInvisible) noexcept
	{
		return (a_rules.skipDead && !a_isPlayer && a_isDead) || (a_rules.hideWhenInvisible && a_rules.headPart && a_isInvisible);
	}
}
