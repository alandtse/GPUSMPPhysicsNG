// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "ClothXpbd.h"
#include "Math.h"
#include "StrandGrab.h"

#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace SmpPhysics
{
	/** @brief How far the drawn cloth may be from the point a hand holds; more than kGrabReach, because the strands that decide the hold hang apart from it. */
	inline constexpr float kClothGripReach = 20.0f;
	/** @brief How far a held particle may stray from its place in the hand, in game units. */
	inline constexpr float kClothGripSlack = 0.5f;

	/** @brief A hand that holds a claim this frame. */
	struct ClothHand
	{
		std::uint32_t id{};
		Transform hand{};
		Vec3 point{};  ///< Where it holds the claim's nearest strand, in the world.
	};

	/** @brief The particles of a cloth in one hand; none when the cloth was out of its reach. */
	struct ClothGrip
	{
		struct Particle
		{
			std::uint32_t index{};
			Vec3 anchor{};  ///< Its place in the hand's own frame.
			Vec3 target{};  ///< Where the last frame had it, in the world.
		};
		std::uint32_t hand{};
		std::vector<Particle> particles;
	};

	/**
	 * @brief Takes the particles nearest to the point a hand holds.
	 * @param a_hand The hand when the particles were read.
	 * @param a_particles The free particles, each a candidate of its own whose bone is the particle's index.
	 * @param a_others What other hands hold of the same cloth; a particle follows one hand only.
	 */
	[[nodiscard]] ClothGrip GripCloth(const ClothHand& a_hand, std::vector<GrabCandidate> a_particles, std::span<const ClothGrip> a_others = {});

	/** @brief The one of a_points nearest to a_point, or nothing when there are none. */
	[[nodiscard]] std::optional<Vec3> NearestPoint(std::span<const Vec3> a_points, const Vec3& a_point);

	/** @brief Each frame: moves the held particles with the hand. */
	void CarryCloth(ClothGrip& a_grip, const Transform& a_hand, std::vector<ClothSwing>& a_swings);
}
