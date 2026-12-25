// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include <cstdint>
#include <format>
#include <optional>
#include <string>

namespace SmpPhysics
{
	/** @brief The numbers read from a loaded hdtSMP64.dll: its FILEVERSION and the PE header's build time. */
	struct HdtBuild
	{
		int major{};
		int minor{};
		int patch{};
		std::uint32_t timestamp{};  ///< Seconds since 1970 (UTC) the DLL was linked.
		bool known{};               ///< False when the version resource or header could not be read.
	};

	/** @brief First hdtSMP64 release that carries the IMeshClaim owner API. */
	inline constexpr int kHdtOwnerApiMajor = 4;
	inline constexpr int kHdtOwnerApiMinor = 2;
	inline constexpr int kHdtOwnerApiPatch = 0;

	/** @brief 2026-12-07 00:56 UTC, when the final owner API headers were settled; a build linked earlier has an older or interim API. */
	inline constexpr std::uint32_t kHdtOwnerApiBuildTime = 1796604960u;

	/**
	 * @brief Why a loaded hdtSMP64 cannot be given meshes, or nothing when its owner API matches this plugin.
	 * @details Old and new builds both report interface 2.2.0, so the interface version cannot tell them apart; a mismatched owner
	 *          vtable crashes in release. A CI dev build already carries the next release's number, so the link time rules out a
	 *          dev build from before the API settled.
	 */
	[[nodiscard]] inline std::optional<std::string> RejectHdtBuild(const HdtBuild& a_build)
	{
		if (!a_build.known)
			return std::string("its version could not be read, so its mesh owner API cannot be confirmed");
		const auto packed = [](int a_major, int a_minor, int a_patch) { return (static_cast<long long>(a_major) << 40) | (static_cast<long long>(a_minor) << 20) | a_patch; };
		if (packed(a_build.major, a_build.minor, a_build.patch) < packed(kHdtOwnerApiMajor, kHdtOwnerApiMinor, kHdtOwnerApiPatch)) {
			return std::format("version {}.{}.{} predates the mesh owner API of {}.{}.{}", a_build.major, a_build.minor, a_build.patch,
				kHdtOwnerApiMajor, kHdtOwnerApiMinor, kHdtOwnerApiPatch);
		}
		if (a_build.timestamp < kHdtOwnerApiBuildTime)
			return std::format("it was built at {} (unix), before the mesh owner API settled at {}", a_build.timestamp, kHdtOwnerApiBuildTime);
		return std::nullopt;
	}

	/** @brief 2026-12-25 05:53 UTC, just before the first build whose holds follow the hand and whose default pull suits one; interface 2.3.0 builds linked earlier hold weakly, or have another function in getGripService's slot or none. */
	inline constexpr std::uint32_t kHdtGripApiBuildTime = 1798178000u;

	/** @brief Whether getGripService may be used: on the first 2.3.0 builds the call lands in another function or past the vtable. */
	[[nodiscard]] inline bool HdtBuildHasGripService(const HdtBuild& a_build) noexcept
	{
		return a_build.known && a_build.timestamp >= kHdtGripApiBuildTime;
	}
}
