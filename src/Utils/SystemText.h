#pragma once

#ifndef NOMINMAX
#	define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#	define WIN32_LEAN_AND_MEAN
#endif
#include <Windows.h>

#include <string>
#include <string_view>

namespace Util
{
	/** @brief Text of unknown encoding as UTF-8: kept when it is valid UTF-8 already, else read in a_codePage, the system's by default. */
	[[nodiscard]] inline std::string ToUtf8(std::string_view a_text, UINT a_codePage = CP_ACP)
	{
		const int size = static_cast<int>(a_text.size());
		if (size == 0 || MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, a_text.data(), size, nullptr, 0) > 0)
			return std::string(a_text);
		std::wstring wide(static_cast<std::size_t>(MultiByteToWideChar(a_codePage, 0, a_text.data(), size, nullptr, 0)), L'\0');
		const int wideSize = static_cast<int>(wide.size());
		MultiByteToWideChar(a_codePage, 0, a_text.data(), size, wide.data(), wideSize);
		std::string text(static_cast<std::size_t>(WideCharToMultiByte(CP_UTF8, 0, wide.data(), wideSize, nullptr, 0, nullptr, nullptr)), '\0');
		WideCharToMultiByte(CP_UTF8, 0, wide.data(), wideSize, text.data(), static_cast<int>(text.size()), nullptr, nullptr);
		return text;
	}
}
