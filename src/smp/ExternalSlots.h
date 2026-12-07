// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "smp/Collision.h"
#include "smp/Math.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <span>

namespace SmpPhysics
{
	inline constexpr float kOpposedCosine = -0.9999f;       ///< Below this the two directions have no usable common normal.
	inline constexpr float kShortestCapsuleAxis = 1.0e-4f;  ///< A shorter capsule is a ball with no direction.
	inline constexpr float kSameRadiusFraction = 0.25f;     ///< How much a capsule's radius may change and still be the same capsule.

	/** @brief One capsule of another body that a claim collides with this frame, in world space. */
	struct ExternalProxy
	{
		std::uint32_t owner{};  ///< The form the capsule belongs to; an actor has several.
		Vec3 segmentA{};
		Vec3 segmentB{};
		float radius{};
	};

	/**
	 * @brief What one reserved collider slot held last frame, so the capsule that returns to it keeps a driver that moved with it.
	 * @details Each slot has a driver of its own whose world transform is the capsule's frame. The solver derives a collider's
	 *          velocity and its pose within a step from how its driver moved, so a capsule that stays in its slot drags what
	 *          it touches, and one new to the slot must not be swept there from where the last capsule was.
	 */
	struct ExternalSlot
	{
		bool used{};
		ExternalProxy proxy{};
		Quat rotation{};  ///< Takes +Z to the capsule's axis; carried from frame to frame so it never flips.
	};

	/** @brief The shortest rotation that takes one unit vector to another; a half turn goes about any axis square to them. */
	[[nodiscard]] inline Quat ShortestArc(const Vec3& a_from, const Vec3& a_to) noexcept
	{
		if (!IsFiniteVector(a_from) || !IsFiniteVector(a_to))
			return Quat{ 1.0f, 0.0f, 0.0f, 0.0f };
		const float cosine = Dot(a_from, a_to);
		if (cosine < kOpposedCosine)
			return FromAxisAngle(AnyPerpendicular(a_from), std::numbers::pi_v<float>);
		const Vec3 axis = Cross(a_from, a_to);
		return Quat{ 1.0f + cosine, axis.x, axis.y, axis.z }.Normalized();
	}

	[[nodiscard]] inline Vec3 ProxyMiddle(const ExternalProxy& a_proxy) noexcept
	{
		return (a_proxy.segmentA + a_proxy.segmentB) * 0.5f;
	}

	/** @brief A capsule's axis as a unit vector, or a_fallback for one too short to have a direction. */
	[[nodiscard]] inline Vec3 ProxyAxis(const ExternalProxy& a_proxy, const Vec3& a_fallback) noexcept
	{
		const Vec3 axis = a_proxy.segmentB - a_proxy.segmentA;
		const float length = Length(axis);
		return length > kShortestCapsuleAxis ? axis * (1.0f / length) : a_fallback;
	}

	/**
	 * @brief Puts this frame's capsules into the slots, each into the slot that held it last frame when there is one.
	 * @details A capsule continues a slot when the slot's last capsule had the same owner and a like radius and its middle is
	 *          within a_maxMove; the nearest such slot wins. Every other capsule takes a free slot and is reported fresh.
	 * @param a_slots In: last frame's slots. Out: this frame's.
	 * @param a_proxies At most kExternalColliderSlots capsules; any past that are dropped.
	 * @param a_maxMove Farthest a capsule's middle may have moved in a frame and still be the same capsule.
	 * @return A bit per slot whose driver has no earlier pose to move from.
	 */
	inline std::uint32_t AssignExternalSlots(std::array<ExternalSlot, kExternalColliderSlots>& a_slots, std::span<const ExternalProxy> a_proxies, float a_maxMove) noexcept
	{
		constexpr Vec3 kUp{ 0.0f, 0.0f, 1.0f };
		const std::size_t count = std::min(a_proxies.size(), a_slots.size());
		const std::array<ExternalSlot, kExternalColliderSlots> previous = a_slots;
		std::array<int, kExternalColliderSlots> slotOf{};
		std::array<bool, kExternalColliderSlots> taken{};
		slotOf.fill(-1);

		for (std::size_t proxy = 0; proxy < count; ++proxy) {
			float nearest = a_maxMove;
			for (std::size_t slot = 0; slot < previous.size(); ++slot) {
				const ExternalSlot& last = previous[slot];
				if (taken[slot] || !last.used || last.proxy.owner != a_proxies[proxy].owner)
					continue;
				if (std::fabs(last.proxy.radius - a_proxies[proxy].radius) > kSameRadiusFraction * std::max(last.proxy.radius, a_proxies[proxy].radius))
					continue;
				const float moved = Length(ProxyMiddle(a_proxies[proxy]) - ProxyMiddle(last.proxy));
				if (moved <= nearest) {
					nearest = moved;
					slotOf[proxy] = static_cast<int>(slot);
				}
			}
			if (slotOf[proxy] >= 0)
				taken[static_cast<std::size_t>(slotOf[proxy])] = true;
		}

		std::uint32_t fresh = 0;
		for (ExternalSlot& slot : a_slots)
			slot.used = false;
		for (std::size_t proxy = 0; proxy < count; ++proxy) {
			const bool continues = slotOf[proxy] >= 0;
			if (!continues) {
				for (std::size_t slot = 0; slot < taken.size(); ++slot) {
					if (!taken[slot]) {
						slotOf[proxy] = static_cast<int>(slot);
						taken[slot] = true;
						break;
					}
				}
			}
			const auto index = static_cast<std::size_t>(slotOf[proxy]);
			ExternalSlot& slot = a_slots[index];
			if (continues) {
				const Vec3 before = previous[index].rotation.Rotate(kUp);
				slot.rotation = (ShortestArc(before, ProxyAxis(a_proxies[proxy], before)) * previous[index].rotation).Normalized();
			} else {
				slot.rotation = ShortestArc(kUp, ProxyAxis(a_proxies[proxy], kUp));
				fresh |= 1u << index;
			}
			slot.used = true;
			slot.proxy = a_proxies[proxy];
		}
		return fresh;
	}

	/** @brief The world transform of a used slot's driver: the capsule's middle, turned so +Z is its axis. */
	[[nodiscard]] inline Transform ExternalSlotWorld(const ExternalSlot& a_slot) noexcept
	{
		return { a_slot.rotation, ProxyMiddle(a_slot.proxy) };
	}

	/** @brief A used slot's capsule in its driver's frame: along Z about the origin. */
	[[nodiscard]] inline Collider ExternalSlotCollider(const ExternalSlot& a_slot, int a_driverIndex) noexcept
	{
		const float half = Length(a_slot.proxy.segmentB - a_slot.proxy.segmentA) * 0.5f;
		Collider collider;
		collider.type = Collider::Type::Capsule;
		collider.driverIndex = a_driverIndex;
		collider.segmentA = { 0.0f, 0.0f, -half };
		collider.segmentB = { 0.0f, 0.0f, half };
		collider.radius = a_slot.proxy.radius;
		return collider;
	}
}
