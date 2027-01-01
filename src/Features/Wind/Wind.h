#pragma once

#include "Features/Wind/WindSource.h"

#include "pch.h"

#include <span>

/**
 * @brief The wind hair is pushed by: Open Shaders' published wind when it is installed, else the weather's wind
 *        read the way hdtSMP64's weather manager reads it, one world-wide vector from the sky.
 */
struct Wind
{
	/** @brief The full wind at a point, impacts and shouts included, since a simulated bone receives no native Havok push; the weather wind is uniform. */
	struct PublishedWindSample
	{
		float3 wind{};
	};

	/** @brief Fetches Open Shaders' wind once every plugin has loaded; without it the weather wind is used. */
	void ConnectCommunityShaders();

	/** @return false when there is no published wind or no sky, or the player is in an interior or a worldspace without weather. */
	[[nodiscard]] bool SamplePublishedWind(std::span<const float3> a_worldPositions, std::span<PublishedWindSample> a_samples) const noexcept;

	/** @brief The source ConnectCommunityShaders chose; kWeather until it has run. */
	WindSource::Kind source{ WindSource::Kind::kWeather };
};

namespace globals::features
{
	inline Wind wind;
}
