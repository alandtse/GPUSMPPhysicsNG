#pragma once

#include <charconv>
#include <string_view>

namespace CsBuild
{
	/** @brief True for Community Shaders Expanded, whose FileVersion carries a "CSX" provenance tag; its interface revision 4 is not the wind API. */
	[[nodiscard]] inline bool IsExpanded(std::string_view a_fileVersion)
	{
		return a_fileVersion.find("CSX") != std::string_view::npos;
	}

	/** @brief True for Open Shaders 2.16.0 to 2.26.x, the releases whose CSAP revision 4 ends in the two wind methods. */
	[[nodiscard]] inline bool HasLegacyWind(std::string_view a_fileVersion)
	{
		constexpr std::string_view kMajor = "2.";
		constexpr int kFirstMinor = 16;
		constexpr int kLastMinor = 26;
		if (IsExpanded(a_fileVersion) || !a_fileVersion.starts_with(kMajor))
			return false;
		int minor = 0;
		const auto result = std::from_chars(a_fileVersion.data() + kMajor.size(), a_fileVersion.data() + a_fileVersion.size(), minor);
		return result.ec == std::errc{} && minor >= kFirstMinor && minor <= kLastMinor;
	}
}
