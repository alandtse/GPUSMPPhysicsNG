// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>
#include <span>

namespace SmpPhysics
{
	/** @brief A DLL's file version as its version resource states it. */
	struct FileVersion
	{
		int major{};
		int minor{};
		int patch{};
	};

	inline constexpr std::uint32_t kFixedFileInfoSignature = 0xFEEF04BD;  ///< VS_FFI_SIGNATURE.
	inline constexpr std::size_t kFixedFileInfoBytes = 52;                ///< sizeof(VS_FIXEDFILEINFO).
	inline constexpr std::size_t kFixedFileInfoVersionWords = 4;          ///< Signature, structure version, file version MS and LS lead the structure.

	/**
	 * @brief The file version in a VS_VERSION_INFO resource, found by the fixed file info's signature on a 4-byte boundary.
	 * @return Nothing when the resource holds no fixed file info.
	 */
	[[nodiscard]] inline std::optional<FileVersion> FindFileVersion(std::span<const std::uint8_t> a_resource) noexcept
	{
		for (std::size_t offset = 0; offset + kFixedFileInfoBytes <= a_resource.size(); offset += sizeof(std::uint32_t)) {
			std::uint32_t words[kFixedFileInfoVersionWords];
			std::memcpy(words, a_resource.data() + offset, sizeof(words));
			if (words[0] != kFixedFileInfoSignature)
				continue;
			return FileVersion{ static_cast<int>(words[2] >> 16), static_cast<int>(words[2] & 0xFFFFu), static_cast<int>(words[3] >> 16) };
		}
		return std::nullopt;
	}
}
