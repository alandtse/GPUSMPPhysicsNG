// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once
#include <cstdint>
#include <format>
#include <string>
#include <vector>

namespace Util
{
	/** @brief What a compiled compute shader reads, as reflected from its bytecode. */
	struct ShaderContract
	{
		std::uint32_t constantBytes{};           ///< The size of the shader's b0 constant buffer.
		std::uint32_t viewCount{};               ///< One past the highest t register the shader reads.
		std::vector<std::uint32_t> viewStrides;  ///< The element size of the structured buffer in each of those registers, 0 where there is none.
	};

	/**
	 * @brief Why a compiled shader cannot be driven by the host that compiled it, or empty when it can.
	 * @param a_contract What the shader declares.
	 * @param a_constantBytes What the host writes into b0 each dispatch.
	 * @param a_boundViews How many t registers the host binds each dispatch.
	 */
	[[nodiscard]] inline std::string ShaderContractMismatch(const ShaderContract& a_contract, std::uint32_t a_constantBytes, std::uint32_t a_boundViews)
	{
		if (a_contract.constantBytes != a_constantBytes)
			return std::format("the shader declares {} constant bytes where this plugin writes {}; the shader and the plugin are from different builds",
				a_contract.constantBytes, a_constantBytes);
		if (a_contract.viewCount > a_boundViews)
			return std::format("the shader reads {} views where this plugin binds {}; the shader and the plugin are from different builds",
				a_contract.viewCount, a_boundViews);
		return {};
	}
}
