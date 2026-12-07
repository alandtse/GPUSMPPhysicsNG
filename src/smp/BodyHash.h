// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "Utils/MathUtils.h"

#include <bit>
#include <cstdint>
#include <span>

namespace SmpPhysics
{
	/** @brief The floats a body's pose contributes to its hash: three rotation columns and the translation, three components each. */
	inline constexpr std::size_t kBodyPoseFloats = 12;

	/** @brief A hash of a body's identity and pose, so a gather can tell a body that moved from one that did not. */
	[[nodiscard]] inline std::uint64_t HashBody(std::uint64_t a_entity, std::uint64_t a_shape, std::span<const float, kBodyPoseFloats> a_pose) noexcept
	{
		constexpr std::uint64_t kPrime = Util::kFnv1a64Prime;
		std::uint64_t hash = a_entity;
		hash = hash * kPrime ^ a_shape;
		for (const float value : a_pose)
			hash = hash * kPrime ^ std::bit_cast<std::uint32_t>(value);
		return hash * kPrime;
	}
}
