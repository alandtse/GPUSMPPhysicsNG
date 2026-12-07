// Unit tests for reading a DLL's file version out of its version resource.

#include "smp/VersionResource.h"

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cstdint>
#include <cstring>
#include <vector>

using SmpPhysics::FindFileVersion;
using SmpPhysics::kFixedFileInfoBytes;
using SmpPhysics::kFixedFileInfoSignature;

namespace
{
	void PutWord(std::vector<std::uint8_t>& a_bytes, std::size_t a_offset, std::uint32_t a_value)
	{
		std::memcpy(a_bytes.data() + a_offset, &a_value, sizeof(a_value));
	}
}

TEST_CASE("The file version is read from the fixed file info wherever it sits on a word boundary", "[versionresource]")
{
	std::vector<std::uint8_t> resource(120, 0);
	PutWord(resource, 36, kFixedFileInfoSignature);
	PutWord(resource, 36 + 8, (4u << 16) | 2u);
	PutWord(resource, 36 + 12, (7u << 16) | 99u);

	const auto version = FindFileVersion(resource);
	REQUIRE(version);
	CHECK(version->major == 4);
	CHECK(version->minor == 2);
	CHECK(version->patch == 7);
}

TEST_CASE("A resource without the signature, or too short to hold the structure, has no version", "[versionresource]")
{
	CHECK_FALSE(FindFileVersion({}));
	CHECK_FALSE(FindFileVersion(std::vector<std::uint8_t>(200, 0)));

	std::vector<std::uint8_t> cut(kFixedFileInfoBytes + 8, 0);
	PutWord(cut, 12, kFixedFileInfoSignature);
	CHECK_FALSE(FindFileVersion(cut));
}

TEST_CASE("A signature off a word boundary is not taken for the fixed file info", "[versionresource]")
{
	std::vector<std::uint8_t> resource(120, 0);
	const std::uint32_t signature = kFixedFileInfoSignature;
	std::memcpy(resource.data() + 38, &signature, sizeof(signature));
	CHECK_FALSE(FindFileVersion(resource));
}
