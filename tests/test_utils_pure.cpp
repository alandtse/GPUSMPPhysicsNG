// Unit tests for the dependency-free helpers in src/Utils and the solver's step clock and parameter sanitising.

#include "Utils/FrameLatch.h"
#include "Utils/MathUtils.h"
#include "Utils/SkinVertexBlock.h"
#include "Utils/StringUtils.h"
#include "Utils/SystemText.h"
#include "smp/SolverCommon.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cmath>
#include <filesystem>
#include <limits>

using Catch::Approx;

TEST_CASE("FrameLatch advances once per frame", "[utils]")
{
	Util::FrameLatch latch;
	CHECK(latch.TryAdvance(7));
	CHECK_FALSE(latch.TryAdvance(7));
	CHECK(latch.TryAdvance(8));
	latch.Reset();
	CHECK(latch.TryAdvance(8));
}

TEST_CASE("Text that is not UTF-8 is read in the code page, and UTF-8 is kept", "[utils]")
{
	constexpr UINT kWesternEuropean = 1252;
	CHECK(Util::ToUtf8("", kWesternEuropean).empty());
	CHECK(Util::ToUtf8("plain", kWesternEuropean) == "plain");
	CHECK(Util::ToUtf8("Jos\xC3\xA9", kWesternEuropean) == "Jos\xC3\xA9");
	CHECK(Util::ToUtf8("Jos\xE9", kWesternEuropean) == "Jos\xC3\xA9");
}

TEST_CASE("String helpers ignore ASCII case", "[utils]")
{
	CHECK(Util::ToLowerAscii("MiXed/Path.NIF") == "mixed/path.nif");
	CHECK(Util::IEquals("Cloak", "cLOAK"));
	CHECK_FALSE(Util::IEquals("Cloak", "Cloaks"));
	CHECK(Util::IEquals("", ""));
}

TEST_CASE("ClampFinite replaces non-finite values", "[utils]")
{
	CHECK(Util::ClampFinite(5.0f, 0.0f, 3.0f, -1.0f) == 3.0f);
	CHECK(Util::ClampFinite(-5.0f, 0.0f, 3.0f, -1.0f) == 0.0f);
	CHECK(Util::ClampFinite(2.0f, 0.0f, 3.0f, -1.0f) == 2.0f);
	CHECK(Util::ClampFinite(std::numeric_limits<float>::quiet_NaN(), 0.0f, 3.0f, -1.0f) == -1.0f);
	CHECK(Util::ClampFinite(std::numeric_limits<float>::infinity(), 0.0f, 3.0f, -1.0f) == -1.0f);
}

TEST_CASE("Fnv1a64 matches the reference vectors and chains", "[utils]")
{
	CHECK(Util::Fnv1a64("") == Util::kFnv1a64Basis);
	CHECK(Util::Fnv1a64("a") == 0xaf63dc4c8601ec8cull);
	CHECK(Util::Fnv1a64("foobar") == 0x85944171f73967e8ull);
	CHECK(Util::Fnv1a64("bar", Util::Fnv1a64("foo")) == Util::Fnv1a64("foobar"));
}

TEST_CASE("HalfToFloat decodes halves and rejects infinity and NaN", "[utils]")
{
	CHECK(Util::HalfToFloat(0x0000) == 0.0f);
	CHECK(Util::HalfToFloat(0x3C00) == 1.0f);
	CHECK(Util::HalfToFloat(0xBC00) == -1.0f);
	CHECK(Util::HalfToFloat(0x3800) == 0.5f);
	CHECK(Util::HalfToFloat(0x0001) == Approx(std::ldexp(1.0f, -24)));
	CHECK(Util::HalfToFloat(0x7C00) == 0.0f);
	CHECK(Util::HalfToFloat(0x7E00) == 0.0f);
}

TEST_CASE("DominantSkinBone picks the strongest valid influence", "[utils]")
{
	using Bones = std::array<int, 4>;
	using Weights = std::array<float, 4>;
	const float nan = std::numeric_limits<float>::quiet_NaN();

	CHECK(Util::DominantSkinBone(Bones{ 3, 1, 0, 0 }, Weights{ 0.6f, 0.4f, 0.0f, 0.0f }, 8) == 3u);
	CHECK_FALSE(Util::DominantSkinBone(Bones{ 3, 1, 0, 0 }, Weights{ 0.4f, 0.4f, 0.1f, 0.1f }, 8).has_value());
	CHECK(Util::DominantSkinBone(Bones{ 5, 2, 0, 0 }, Weights{ 0.5f, 0.5f, 0.0f, 0.0f }, 8) == 2u);
	CHECK(Util::DominantSkinBone(Bones{ -1, 9, 4, 0 }, Weights{ 0.9f, 0.9f, 0.5f, 0.0f }, 8) == 4u);
	CHECK_FALSE(Util::DominantSkinBone(Bones{ 1, 0, 0, 0 }, Weights{ nan, 0.0f, 0.0f, 0.0f }, 8).has_value());
}

TEST_CASE("ReadSkinVertexBlock reads weights then palette slots", "[utils]")
{
	const std::uint8_t block[Util::kSkinVertexBlockBytes] = { 0x00, 0x3C, 0x00, 0x38, 0x00, 0x00, 0x00, 0x00, 9, 8, 7, 6 };
	const Util::SkinVertexBlock vertex = Util::ReadSkinVertexBlock(block);
	CHECK(vertex.weight[0] == 1.0f);
	CHECK(vertex.weight[1] == 0.5f);
	CHECK(vertex.weight[2] == 0.0f);
	CHECK(vertex.paletteSlot == std::array<std::uint8_t, 4>{ 9, 8, 7, 6 });
}

TEST_CASE("TurnAngle measures the rotation between two poses whatever their sign", "[solver]")
{
	const SmpPhysics::Vec3 up{ 0.0f, 0.0f, 1.0f };
	const SmpPhysics::Quat from = SmpPhysics::FromAxisAngle(up, 0.25f);
	CHECK(SmpPhysics::TurnAngle(from, from) == Catch::Approx(0.0f).margin(1e-3f));
	CHECK(SmpPhysics::TurnAngle(from, from * -1.0f) == Catch::Approx(0.0f).margin(1e-3f));
	CHECK(SmpPhysics::TurnAngle(from, SmpPhysics::FromAxisAngle(up, 1.25f)) == Catch::Approx(1.0f).margin(1e-4f));
	CHECK(SmpPhysics::TurnAngle(from, SmpPhysics::FromAxisAngle(up, 0.25f + 3.14159265f)) == Catch::Approx(3.14159265f).margin(1e-3f));
}

TEST_CASE("SmpStepClock steps at the configured tick", "[solver]")
{
	SmpPhysics::SmpStepClock clock;
	clock.tick = 1.0f / 90.0f;
	SmpPhysics::SmpStepClock::Frame frame;
	for (int warm = 0; warm < 64; ++warm)
		frame = clock.Advance(0.0195f);
	REQUIRE(frame.count == 2);
	CHECK(frame.steps[0] == Catch::Approx(1.0f / 90.0f));
	CHECK(frame.steps[0] + frame.steps[1] == Catch::Approx(0.0195f));

	clock.maxTicks = 1;
	frame = clock.Advance(0.0195f);
	CHECK(frame.total == Catch::Approx(1.0f / 90.0f));
}

TEST_CASE("SmpStepClock keeps a remainder too short to step alone", "[solver]")
{
	SmpPhysics::SmpStepClock clock;
	SmpPhysics::SmpStepClock::Frame frame;
	for (int warm = 0; warm < 64; ++warm)
		frame = clock.Advance(0.0190f);
	REQUIRE(frame.count == 1);
	CHECK(frame.steps[0] == Catch::Approx(0.0190f));
	CHECK(frame.total == Catch::Approx(0.0190f));
}

TEST_CASE("SmpStepClock skips short frames and caps long ones", "[solver]")
{
	SmpPhysics::SmpStepClock clock;
	const float tick = 1.0f / 60.0f;

	CHECK(clock.Advance(0.0f).count == 0);
	CHECK(clock.Advance(std::numeric_limits<float>::quiet_NaN()).count == 0);
	CHECK(clock.Advance(tick * 0.4f).count == 0);

	const auto accumulated = clock.Advance(tick * 0.4f);
	CHECK(accumulated.count >= 1);
	CHECK(accumulated.total == Approx(tick * 0.8f));

	clock.Reset();
	const auto stall = clock.Advance(5.0f);
	CHECK(stall.total <= tick * 4.0f + 1e-6f);
	CHECK(stall.count <= 5);
	float sum = 0.0f;
	for (int index = 0; index < stall.count; ++index)
		sum += stall.steps[static_cast<std::size_t>(index)];
	CHECK(sum == Approx(stall.total).margin(1.0f / 300.0f));
}

TEST_CASE("SanitizeParams repairs every non-finite or out-of-range value", "[solver]")
{
	const float nan = std::numeric_limits<float>::quiet_NaN();
	SmpPhysics::SolverParams params;
	params.gravity = nan;
	params.gravityScale = std::numeric_limits<float>::infinity();
	params.bodyScale = -2.0f;
	params.windFactor = nan;
	params.wind = { 1.0f, 2.0f, 3.0f };

	const auto clean = SmpPhysics::SanitizeParams(params);
	CHECK(clean.gravity == 0.0f);
	CHECK(clean.gravityScale == 0.0f);
	CHECK(clean.bodyScale == 1.0f);
	CHECK(clean.windFactor == 0.0f);
	CHECK(clean.wind.x == 0.0f);

	CHECK(SmpPhysics::SanitizeParams(SmpPhysics::SolverParams{}).gravity == SmpPhysics::SolverParams{}.gravity);
}

TEST_CASE("A path with a name the system code page cannot hold still converts", "[utils][string]")
{
	const std::filesystem::path path = std::filesystem::path(L"Meshes") / L"\x43f\x43e\x43b\x43d\x44b\x439.xml";
	const std::string expected = "Meshes/\xD0\xBF\xD0\xBE\xD0\xBB\xD0\xBD\xD1\x8B\xD0\xB9.xml";
	CHECK(Util::PathUtf8(path) == expected);
}

TEST_CASE("A step's start fraction is the share of the frame before it", "[solver]")
{
	SmpPhysics::SmpStepClock clock;
	const float tick = 1.0f / 60.0f;

	const auto single = clock.Advance(tick);
	REQUIRE(single.count == 1);
	CHECK(single.StartFraction(0) == Approx(0.0f));

	clock.Reset();
	const auto several = clock.Advance(tick * 3.0f);
	REQUIRE(several.count >= 3);
	CHECK(several.StartFraction(0) == Approx(0.0f));
	CHECK(several.StartFraction(1) == Approx(several.steps[0] / several.total));
	CHECK(several.StartFraction(2) == Approx((several.steps[0] + several.steps[1]) / several.total));
	CHECK(several.StartFraction(several.count) <= 1.0f);

	CHECK(SmpPhysics::SmpStepClock::Frame{}.StartFraction(0) == Approx(1.0f));
}

TEST_CASE("A step's end fraction is the share of the frame up to its end", "[solver]")
{
	SmpPhysics::SmpStepClock clock;
	const float tick = 1.0f / 60.0f;

	const auto single = clock.Advance(tick);
	REQUIRE(single.count == 1);
	CHECK(single.EndFraction(0) == Approx(1.0f));

	clock.Reset();
	const auto several = clock.Advance(tick * 3.0f);
	REQUIRE(several.count >= 3);
	CHECK(several.EndFraction(0) == Approx(several.steps[0] / several.total));
	CHECK(several.EndFraction(1) == Approx(several.StartFraction(2)));
	CHECK(several.EndFraction(several.count - 1) == Approx(1.0f));
	CHECK(several.EndFraction(several.count) == Approx(1.0f));

	CHECK(SmpPhysics::SmpStepClock::Frame{}.EndFraction(0) == Approx(1.0f));
}
