// Unit tests for the engine-compatible bone matrix composition
// (src/smp/SkinPalette.h). Pure maths; no game/D3D dependency.

#include "smp/SkinPalette.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>

using namespace SmpPhysics;
using Catch::Approx;

namespace
{
	constexpr float kQuarterTurn = 1.5707963f;

	Quat AboutZ(float a_angle)
	{
		return { std::cos(a_angle * 0.5f), 0.0f, 0.0f, std::sin(a_angle * 0.5f) };
	}

	const float kIdentity[3][3] = { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };
}

TEST_CASE("Composing an identity skin transform returns the world pose", "[smpphysics][skinpalette]")
{
	const Transform world{ AboutZ(kQuarterTurn), { 10.0f, 20.0f, 30.0f } };
	const SkinRows rows = ComposeSkinRows(world, 1.0f, PackSkinToBone(kIdentity, 1.0f, 0.0f, 0.0f, 0.0f));

	// A quarter turn about Z sends x to y: column zero is (0, 1, 0).
	CHECK(rows[0] == Approx(0.0f).margin(1e-5f));
	CHECK(rows[4] == Approx(1.0f));
	CHECK(rows[1] == Approx(-1.0f));
	CHECK(rows[10] == Approx(1.0f));
	CHECK(rows[3] == Approx(10.0f));
	CHECK(rows[7] == Approx(20.0f));
	CHECK(rows[11] == Approx(30.0f));
}

TEST_CASE("The skin translation is rotated and scaled by the node before the world translation is added", "[smpphysics][skinpalette]")
{
	const Transform world{ AboutZ(kQuarterTurn), { 1.0f, 2.0f, 3.0f } };
	const SkinRows rows = ComposeSkinRows(world, 2.0f, PackSkinToBone(kIdentity, 1.0f, 5.0f, 0.0f, 0.0f));

	// (5, 0, 0) turned a quarter about Z is (0, 5, 0), doubled by the node scale to (0, 10, 0).
	CHECK(rows[3] == Approx(1.0f).margin(1e-4f));
	CHECK(rows[7] == Approx(12.0f));
	CHECK(rows[11] == Approx(3.0f));
	CHECK(rows[4] == Approx(2.0f));
}

TEST_CASE("Both scales multiply into the rotation", "[smpphysics][skinpalette]")
{
	const SkinRows rows = ComposeSkinRows({ Quat{ 1, 0, 0, 0 }, {} }, 1.5f, PackSkinToBone(kIdentity, 2.0f, 0.0f, 0.0f, 0.0f));
	CHECK(rows[0] == Approx(3.0f));
	CHECK(rows[5] == Approx(3.0f));
	CHECK(rows[10] == Approx(3.0f));
	CHECK(rows[1] == Approx(0.0f).margin(1e-6f));
}

TEST_CASE("Inverting a skin matrix undoes it on any point", "[smpphysics][skinpalette]")
{
	std::uint32_t state = 0x12345678u;
	const auto next = [&state] {
		state = state * 1664525u + 1013904223u;
		return static_cast<float>(state >> 8) / static_cast<float>(1u << 24) * 2.0f - 1.0f;
	};
	for (int sample = 0; sample < 32; ++sample) {
		const Transform world{ Quat{ 1.0f, next() * 0.5f, next() * 0.5f, next() * 0.5f }.Normalized(), { next() * 100.0f, next() * 100.0f, next() * 100.0f } };
		const float rotation[3][3] = { { next(), next(), next() }, { next(), next(), next() }, { next(), next(), next() } };
		const SkinRows rows = ComposeSkinRows(world, 0.5f + std::fabs(next()), PackSkinToBone(rotation, 0.75f + std::fabs(next()), next() * 10.0f, next() * 10.0f, next() * 10.0f));
		SkinRows inverse{};
		REQUIRE(InvertSkinRows(rows, inverse));
		for (int point = 0; point < 4; ++point) {
			const Vec3 p{ next() * 50.0f, next() * 50.0f, next() * 50.0f };
			const Vec3 local{ inverse[0] * p.x + inverse[1] * p.y + inverse[2] * p.z + inverse[3],
				inverse[4] * p.x + inverse[5] * p.y + inverse[6] * p.z + inverse[7],
				inverse[8] * p.x + inverse[9] * p.y + inverse[10] * p.z + inverse[11] };
			const Vec3 back{ rows[0] * local.x + rows[1] * local.y + rows[2] * local.z + rows[3],
				rows[4] * local.x + rows[5] * local.y + rows[6] * local.z + rows[7],
				rows[8] * local.x + rows[9] * local.y + rows[10] * local.z + rows[11] };
			CHECK(back.x == Approx(p.x).margin(1e-3f));
			CHECK(back.y == Approx(p.y).margin(1e-3f));
			CHECK(back.z == Approx(p.z).margin(1e-3f));
		}
	}
}

TEST_CASE("Inverting a singular skin matrix reports failure", "[smpphysics][skinpalette]")
{
	SkinRows inverse{ 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f };
	CHECK_FALSE(InvertSkinRows(SkinRows{}, inverse));
	const SkinRows collapsed{ 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 2.0f, 0.0f, 0.0f, 2.0f, 0.0f, 0.0f, 0.0f };
	CHECK_FALSE(InvertSkinRows(collapsed, inverse));
	const SkinRows duplicated{ 1.0f, 2.0f, 3.0f, 4.0f, 1.0f, 2.0f, 3.0f, 4.0f, 0.0f, 0.0f, 1.0f, 0.0f };
	CHECK_FALSE(InvertSkinRows(duplicated, inverse));
	SkinRows identity{};
	REQUIRE(InvertSkinRows(ComposeSkinRows(Transform{}, 1.0f, PackSkinToBone(kIdentity, 1.0f, 0.0f, 0.0f, 0.0f)), identity));
	CHECK(identity[0] == Approx(1.0f));
	CHECK(identity[5] == Approx(1.0f));
	CHECK(identity[10] == Approx(1.0f));
}
