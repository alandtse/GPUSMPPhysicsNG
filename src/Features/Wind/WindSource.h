#pragma once

namespace WindSource
{
	/** @brief Where published wind comes from, in the order the feature tries them. */
	enum class Kind
	{
		kOsWind,  ///< Open Shaders' `os.wind` service (OSAP), the current API.
		kLegacy,  ///< Open Shaders 2.26.0-era CSAP slot 23, kept only while OSAP is absent.
		kWeather  ///< No published wind: one vector from the sky, as hdtSMP64 reads it.
	};

	/**
	 * @brief Picks the published-wind source from what the loaded plugins offer.
	 * @param a_osWind True when the `os.wind` service was handed back.
	 * @param a_legacy True when a CSAP object was handed back that still carries wind at slot 23.
	 * @details `os.wind` is authoritative: CSAP slot 22 became an upscaling preflight, so a CSAP object is only
	 *          trusted for wind while that service is missing.
	 */
	[[nodiscard]] constexpr Kind Select(bool a_osWind, bool a_legacy) noexcept
	{
		if (a_osWind)
			return Kind::kOsWind;
		if (a_legacy)
			return Kind::kLegacy;
		return Kind::kWeather;
	}
}
