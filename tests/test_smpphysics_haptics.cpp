// Unit tests for the controller vibrations of a hand on hair and cloth (src/smp/GripHaptics.cpp).

#include "smp/GripHaptics.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <utility>

using namespace SmpPhysics;
using Catch::Approx;

namespace
{
	constexpr float kCentimetre = 0.7f;  ///< In game units.

	/** @brief What a stroke gave: first touches, ticks, the seconds it hummed, and the longest silence between its first vibration and the end of the stroke. */
	struct Felt
	{
		int touches = 0;
		int ticks = 0;
		float humming = 0.0f;
		double silence = 0.0;
	};

	/** @brief Moves a hand as a_moves says, frame by frame, and plays what it feels the way the game does, at a pulse every 5 ms. */
	template <class Moves>
	Felt Stroke(HapticMaterial a_material, float a_seconds, float a_framesPerSecond, Moves a_moves)
	{
		const HapticFeel& feel = FeelOf(a_material);
		const float frame = 1.0f / a_framesPerSecond;
		BrushStroke stroke;
		HapticMix hand;
		Felt felt;
		std::optional<double> lastPulse;
		for (int index = 0; index < static_cast<int>(a_seconds * a_framesPerSecond); ++index) {
			const StrokeFeel now = stroke.Step(a_moves(index, frame), feel, frame);
			felt.touches += now.touch;
			felt.ticks += now.tick;
			felt.humming += now.moving ? frame : 0.0f;
			const double start = static_cast<double>(index) * frame;
			if (const HapticEvent event = BrushEvent(feel, {}, now, frame); event.seconds > 0.0f)
				hand.Add(event, start);
			for (double pulse = start; pulse < start + frame; pulse += 0.005) {
				if (hand.StrengthAt(pulse) > 0.0f) {
					if (lastPulse)
						felt.silence = std::max(felt.silence, pulse - *lastPulse);
					lastPulse = pulse;
				}
			}
		}
		if (lastPulse)
			felt.silence = std::max(felt.silence, static_cast<double>(a_seconds) - *lastPulse);
		return felt;
	}

	/** @brief A stroke in a straight line at a steady speed over a surface that does not move. */
	Felt StrokeOver(HapticMaterial a_material, float a_centimetresPerSecond, float a_seconds, float a_framesPerSecond)
	{
		return Stroke(a_material, a_seconds, a_framesPerSecond, [&](int, float a_frame) { return StrokeMove{ { a_centimetresPerSecond * kCentimetre * a_frame, 0.0f, 0.0f } }; });
	}
}

TEST_CASE("A vibration changes evenly from its start to its end and is silent outside it", "[SmpPhysics]")
{
	const HapticEvent fade{ 0.4f, 0.0f, 0.1f };
	REQUIRE(HapticStrengthAt(fade, 0.0f) == Approx(0.4f));
	REQUIRE(HapticStrengthAt(fade, 0.05f) == Approx(0.2f));
	REQUIRE(HapticStrengthAt(fade, 0.1f) == Approx(0.0f));
	REQUIRE(HapticStrengthAt(fade, 5.0f) == Approx(0.0f));
	REQUIRE(HapticStrengthAt(fade, -0.01f) == Approx(0.0f));
	REQUIRE(HapticStrengthAt({ 3.0f, 3.0f, 1.0f }, 0.5f) == Approx(1.0f));
	REQUIRE(HapticStrengthAt({ 0.4f, 0.4f, 0.0f }, 0.0f) == Approx(0.0f));
	REQUIRE(HapticStrengthAt(fade, std::numeric_limits<float>::quiet_NaN()) == Approx(0.0f));
}

TEST_CASE("HIGGS's settings give the vibration strengths, and its defaults stand in for one it lacks", "[SmpPhysics]")
{
	const std::map<std::string, double> settings{
		{ "GrabBaseHapticStrength", 0.5 },
		{ "GrabHapticFadeTime", 0.1 },
		{ "SelectionLockedBaseHapticStrength", 0.0 },
		{ "SelectionLockedProportionalHapticStrength", 7.0 },
		{ "PullHapticFadeTime", 0.2 },
		{ "CollisionHapticDuration", 60.0 },
		{ "CollisionBaseHapticStrength", std::numeric_limits<double>::quiet_NaN() },
	};
	const HiggsHaptics read = ReadHiggsHaptics([&settings](const char* a_name) {
		const auto found = settings.find(a_name);
		return found == settings.end() ? std::nullopt : std::optional(found->second);
	});
	REQUIRE(read.grab == Approx(0.5f));
	REQUIRE(read.grabSeconds == Approx(0.1f));
	REQUIRE(read.pull == Approx(0.0f));
	REQUIRE(read.pullRange == Approx(1.0f));
	REQUIRE(read.pullSeconds == Approx(0.2f));
	REQUIRE(read.touch == Approx(HiggsHaptics{}.touch));
	REQUIRE(read.touchSeconds == Approx(0.5f));

	const HiggsHaptics defaults = ReadHiggsHaptics([](const char*) { return std::optional<double>{}; });
	REQUIRE(defaults.grab == Approx(0.2f));
	REQUIRE(defaults.grabSeconds == Approx(0.06f));
	REQUIRE(defaults.pull == Approx(0.05f));
	REQUIRE(defaults.pullRange == Approx(0.3f));
	REQUIRE(defaults.pullSeconds == Approx(0.15f));
	REQUIRE(defaults.touch == Approx(0.1f));
	REQUIRE(defaults.touchSeconds == Approx(0.05f));
}

TEST_CASE("Of two overlapping vibrations the stronger is felt, and neither is cut short", "[SmpPhysics]")
{
	HapticMix hand;
	REQUIRE(hand.StrengthAt(1.0) == Approx(0.0f));
	hand.Add({ 0.2f, 0.2f, 0.06f }, 10.0);
	hand.Add({ 0.05f, 0.05f, 0.1f }, 10.02);
	REQUIRE(hand.StrengthAt(10.03) == Approx(0.2f));
	REQUIRE(hand.StrengthAt(10.08) == Approx(0.05f));
	REQUIRE(hand.StrengthAt(10.13) == Approx(0.0f));
}

TEST_CASE("Ticks that overlap and weaken leave no gap", "[SmpPhysics]")
{
	HapticMix hand;
	double now = 5000.0;
	float strength = 0.07f;
	for (int tick = 0; tick < 40; ++tick) {
		hand.Add({ strength, strength, 0.03f }, now);
		for (int step = 0; step < 4; ++step)
			REQUIRE(hand.StrengthAt(now + 0.005 * step) >= strength - 1.0e-6f);
		now += 0.02;
		strength *= 0.98f;
	}
}

TEST_CASE("A held strand ticks once a centimetre as it is pulled, and not while it rests or eases", "[SmpPhysics]")
{
	PullTicks pull;
	int ticks = 0;
	for (float distance = 0.0f; distance <= 13.0f; distance += 0.05f)
		ticks += pull.Step(distance);
	REQUIRE(ticks >= 17);
	REQUIRE(ticks <= 19);

	ticks = 0;
	for (int frame = 0; frame < 200; ++frame)
		ticks += pull.Step(12.9f + (frame % 2 ? 0.2f : -0.2f));
	for (float distance = 12.0f; distance > 5.0f; distance -= 0.05f)
		ticks += pull.Step(distance);
	REQUIRE(ticks == 0);
	REQUIRE(pull.Step(6.0f));
	REQUIRE_FALSE(pull.Step(std::numeric_limits<float>::quiet_NaN()));
	REQUIRE(pull.Step(7.0f));
}

TEST_CASE("A pull is measured by what makes the strand slip: its own length, or the distance from the hand", "[SmpPhysics]")
{
	REQUIRE(MeasurePull(2.4f, 0.0f, 0.0f).distance == Approx(0.0f));
	REQUIRE(MeasurePull(3.0f, 3.0f, 0.0f).share == Approx(0.5f));
	REQUIRE(MeasurePull(6.0f, 6.0f, 0.0f).share == Approx(1.0f));
	REQUIRE(MeasurePull(8.5f, 0.0f, 0.0f).share == Approx(0.5f));
	REQUIRE(MeasurePull(14.0f, 0.0f, 0.0f).share == Approx(1.0f));
	REQUIRE(MeasurePull(400.0f, 0.0f, 0.0f).share == Approx(1.0f));
	// A slack strand waved about trails the hand by 2 to 3 units, which is no pull.
	REQUIRE(MeasurePull(3.2f, -8.0f, 70.0f).distance == Approx(0.0f));
}

TEST_CASE("A pull is felt from HIGGS's base strength up to its full range, cloth and banners more", "[SmpPhysics]")
{
	const HiggsHaptics higgs;
	const HapticFeel& hair = FeelOf(HapticMaterial::Hair);
	REQUIRE(PullEvent(hair, higgs, 0.0f).start == Approx(0.05f));
	REQUIRE(PullEvent(hair, higgs, 0.5f).start == Approx(0.2f));
	REQUIRE(PullEvent(hair, higgs, 1.0f).start == Approx(0.35f));
	REQUIRE(PullEvent(FeelOf(HapticMaterial::Cloth), higgs, 0.5f).start > PullEvent(hair, higgs, 0.5f).start);
	REQUIRE(PullEvent(FeelOf(HapticMaterial::Banner), higgs, 0.5f).start > PullEvent(FeelOf(HapticMaterial::Cloth), higgs, 0.5f).start);
}

TEST_CASE("Taking hold matches HIGGS's grab, and a strand that slips is felt over its last tick", "[SmpPhysics]")
{
	const HiggsHaptics higgs;
	const HapticFeel& hair = FeelOf(HapticMaterial::Hair);
	REQUIRE(GrabEvent(hair, higgs).start == Approx(higgs.grab));
	REQUIRE(GrabEvent(hair, higgs).end == Approx(higgs.grab));
	REQUIRE(GrabEvent(hair, higgs).seconds == Approx(higgs.grabSeconds));
	REQUIRE(ReleaseEvent(hair, higgs).start == Approx(higgs.grab));
	REQUIRE(ReleaseEvent(hair, higgs).end == Approx(0.0f));
	for (const HapticMaterial material : { HapticMaterial::Hair, HapticMaterial::Cloth, HapticMaterial::Banner }) {
		const HapticFeel& feel = FeelOf(material);
		HapticMix hand;
		hand.Add(PullEvent(feel, higgs, 1.0f), 1.0);
		hand.Add(SlipEvent(feel, higgs, 1.0f), 1.005);
		REQUIRE(hand.StrengthAt(1.03) > 0.0f);
		REQUIRE(hand.StrengthAt(1.1) > 0.0f);
		REQUIRE(hand.StrengthAt(1.16) == Approx(0.0f));
	}
	REQUIRE(SlipEvent(hair, higgs, 0.0f).start == Approx(higgs.grab));
}

TEST_CASE("A stroke over a cape hums without a gap from its first centimetre to its end", "[SmpPhysics]")
{
	for (const float framesPerSecond : { 45.0f, 72.0f, 90.0f, 120.0f }) {
		for (const float speed : { 5.0f, 10.0f, 20.0f, 50.0f, 120.0f }) {
			INFO("speed " << speed << " cm/s at " << framesPerSecond << " fps");
			const Felt cape = StrokeOver(HapticMaterial::Cloth, speed, 2.0f, framesPerSecond);
			REQUIRE(cape.touches == 1);
			REQUIRE(cape.humming >= 1.4f);
			// The pause after the first touch is the only silence.
			REQUIRE(cape.silence <= 0.13);
		}
	}
}

TEST_CASE("A hum ends soon after the hand does", "[SmpPhysics]")
{
	const Felt cape = Stroke(HapticMaterial::Cloth, 2.0f, 90.0f, [](int a_index, float a_frame) {
		return StrokeMove{ { a_index < 90 ? 20.0f * kCentimetre * a_frame : 0.0f, 0.0f, 0.0f } };
	});
	REQUIRE(cape.silence >= 0.9);
}

TEST_CASE("Ticks over hair and banners stay apart, whatever the speed, and slow strokes are felt too", "[SmpPhysics]")
{
	for (const float framesPerSecond : { 45.0f, 72.0f, 90.0f, 120.0f }) {
		for (const float speed : { 4.0f, 10.0f, 30.0f, 120.0f }) {
			INFO("speed " << speed << " cm/s at " << framesPerSecond << " fps");
			const Felt hair = StrokeOver(HapticMaterial::Hair, speed, 3.0f, framesPerSecond);
			REQUIRE(hair.touches == 0);
			REQUIRE(hair.ticks >= std::min(0.8f * speed * 3.0f * 2.0f, 3.0f / 0.09f));
			REQUIRE(hair.ticks <= std::min(speed * 3.0f * 2.0f, 3.0f / 0.06f) + 1.0f);
			const Felt banner = StrokeOver(HapticMaterial::Banner, speed, 3.0f, framesPerSecond);
			REQUIRE(banner.touches == 1);
			REQUIRE(banner.ticks >= std::min(speed * 3.0f * 0.6f, 3.0f / 0.13f));
			REQUIRE(banner.ticks <= 3.0f / 0.1f);
		}
	}
	// 10 cm in 4 s, slow at both ends, as people stroke someone's hair.
	const Felt gentle = Stroke(HapticMaterial::Hair, 4.0f, 90.0f, [](int a_index, float a_frame) {
		const float t = static_cast<float>(a_index) * a_frame / 4.0f;
		return StrokeMove{ { 10.0f * kCentimetre / 4.0f * 30.0f * t * t * (1.0f - t) * (1.0f - t) * a_frame, 0.0f, 0.0f } };
	});
	REQUIRE(gentle.ticks >= 8);
}

TEST_CASE("The frame rate does not change how many ticks a stroke gives", "[SmpPhysics]")
{
	for (const float framesPerSecond : { 45.0f, 72.0f, 90.0f, 120.0f }) {
		for (const float speed : { 5.0f, 6.0f, 7.0f }) {
			INFO("speed " << speed << " cm/s at " << framesPerSecond << " fps");
			REQUIRE(StrokeOver(HapticMaterial::Hair, speed, 5.0f, framesPerSecond).ticks == Approx(speed * 5.0f * 2.0f).margin(3.0));
		}
		REQUIRE(StrokeOver(HapticMaterial::Cloth, 40.0f, 5.0f, framesPerSecond).ticks == Approx(200.0).margin(10.0));
	}
}

TEST_CASE("A hand at rest is silent: trembling, drifting, in the wind, riding along, or carrying the cloth", "[SmpPhysics]")
{
	const auto silent = [](auto&& a_moves) {
		for (const float framesPerSecond : { 45.0f, 90.0f }) {
			for (const HapticMaterial material : { HapticMaterial::Hair, HapticMaterial::Cloth, HapticMaterial::Banner }) {
				const Felt felt = Stroke(material, 20.0f, framesPerSecond, a_moves);
				if (felt.touches + felt.ticks != 0 || felt.humming > 0.0f)
					return false;
			}
		}
		return true;
	};
	// Tracking noise of 1 mm: the position jumps about a fixed point, so each move undoes the last.
	const auto noise = [](int a_index) { return Vec3{ 0.07f * std::sin(static_cast<float>(a_index) * 2.1f), 0.07f * std::cos(static_cast<float>(a_index) * 1.7f), 0.07f * std::sin(static_cast<float>(a_index) * 2.9f) }; };
	const auto flutter = [](int a_index, float a_frame) {
		const auto at = [a_frame](int a_step) { return Vec3{ 0.0f, 3.0f * std::sin(9.4f * static_cast<float>(a_step) * a_frame), 0.0f }; };
		return at(a_index + 1) - at(a_index);
	};
	REQUIRE(silent([&](int a_index, float) { return StrokeMove{ noise(a_index + 1) - noise(a_index) }; }));
	REQUIRE(silent([](int, float a_frame) { return StrokeMove{ { 2.0f * kCentimetre * a_frame, 0.0f, 0.0f } }; }));
	REQUIRE(silent([&](int a_index, float a_frame) { return StrokeMove{ {}, flutter(a_index, a_frame) }; }));
	REQUIRE(silent([&](int a_index, float a_frame) {
		const Vec3 ride{ 200.0f * a_frame, 0.0f, 0.0f };
		return StrokeMove{ ride, ride + flutter(a_index, a_frame), ride };
	}));
	// Cloth that lies on a hand swinging at up to 50 cm/s, read one or two frames late.
	for (const int late : { 0, 1, 2 }) {
		REQUIRE(silent([late](int a_index, float a_frame) {
			const auto move = [a_frame](int a_step) { return Vec3{ 35.0f * std::sin(6.28f * static_cast<float>(a_step) * a_frame) * a_frame, 0.0f, 0.0f }; };
			return StrokeMove{ move(a_index), a_index >= late ? move(a_index - late) : Vec3{} };
		}));
	}
}

TEST_CASE("The first tick after the hand comes to cloth is a touch, and a moment off it does not make another", "[SmpPhysics]")
{
	const HapticFeel& banner = FeelOf(HapticMaterial::Banner);
	BrushStroke stroke;
	const auto next = [&] {
		for (int frame = 0; frame < 60; ++frame) {
			if (const StrokeFeel felt = stroke.Step({ { 0.4f, 0.0f, 0.0f } }, banner, 0.011f); felt.touch || felt.tick)
				return std::pair{ felt.touch, felt.tick };
		}
		return std::pair{ false, false };
	};
	constexpr std::pair touch{ true, false };
	constexpr std::pair tick{ false, true };
	const auto lift = [&](int a_frames) {
		for (int frame = 0; frame < a_frames; ++frame)
			stroke.Lift(0.011f);
	};
	REQUIRE(next() == touch);
	REQUIRE(next() == tick);
	lift(5);
	REQUIRE(next() == tick);
	lift(30);
	REQUIRE(next() == touch);
	stroke.Rest();
	REQUIRE(next() == tick);
	stroke.Rest();
	lift(30);
	REQUIRE(next() == touch);
	REQUIRE_FALSE(stroke.Step({ { 800.0f, 0.0f, 0.0f } }, banner, 0.011f).tick);
	REQUIRE_FALSE(stroke.Step({ { std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f } }, banner, 0.011f).tick);
	REQUIRE_FALSE(stroke.Step({ { 0.4f, 0.0f, 0.0f } }, banner, 0.0f).tick);
	REQUIRE(next() == tick);
}

TEST_CASE("A stroke is never felt more than HIGGS feels a touch, and faster is stronger", "[SmpPhysics]")
{
	const HiggsHaptics higgs;
	const auto strength = [&higgs](HapticMaterial a_material, float a_centimetresPerSecond) {
		return BrushEvent(FeelOf(a_material), higgs, { .tick = true, .moving = true, .speed = a_centimetresPerSecond * kCentimetre }, 0.011f).start;
	};
	for (const HapticMaterial material : { HapticMaterial::Hair, HapticMaterial::Cloth, HapticMaterial::Banner }) {
		REQUIRE(strength(material, 5.0f) >= 0.05f);
		REQUIRE(strength(material, 5.0f) < strength(material, 50.0f));
		REQUIRE(strength(material, 5000.0f) == Approx(strength(material, 50.0f)));
		REQUIRE(strength(material, 5000.0f) <= higgs.touch + 1.0e-6f);
	}
	REQUIRE(strength(HapticMaterial::Hair, 20.0f) < strength(HapticMaterial::Cloth, 20.0f));
	REQUIRE(strength(HapticMaterial::Cloth, 20.0f) < strength(HapticMaterial::Banner, 20.0f));
	const HapticEvent touch = BrushEvent(FeelOf(HapticMaterial::Cloth), higgs, { .touch = true, .speed = 20.0f }, 0.011f);
	REQUIRE(touch.start == Approx(higgs.touch));
	REQUIRE(touch.seconds == Approx(higgs.touchSeconds));
	REQUIRE(BrushEvent(FeelOf(HapticMaterial::Banner), higgs, { .moving = true, .speed = 20.0f }, 0.011f).seconds == Approx(0.0f));
}

TEST_CASE("With HIGGS's own settings hair is the faintest, cloth firmer and a banner the firmest", "[SmpPhysics]")
{
	const HiggsHaptics higgs;
	const auto grab = [&higgs](HapticMaterial a_material) { return GrabEvent(FeelOf(a_material), higgs).start; };
	REQUIRE(grab(HapticMaterial::Hair) == Approx(0.2f));
	REQUIRE(grab(HapticMaterial::Cloth) == Approx(0.25f));
	REQUIRE(grab(HapticMaterial::Banner) == Approx(0.3f));

	const auto brush = [&higgs](HapticMaterial a_material) { return BrushEvent(FeelOf(a_material), higgs, { .tick = true, .moving = true, .speed = 15.0f * kCentimetre }, 0.011f).start; };
	REQUIRE(brush(HapticMaterial::Hair) == Approx(0.05f).margin(0.01));
	REQUIRE(brush(HapticMaterial::Cloth) == Approx(0.07f).margin(0.01));
	REQUIRE(brush(HapticMaterial::Banner) == Approx(0.1f).margin(0.01));

	REQUIRE(FeelOf(HapticMaterial::Hair).touch == Approx(0.0f));
	REQUIRE(FeelOf(HapticMaterial::Hair).tickSpacing * 2.0f == Approx(FeelOf(HapticMaterial::Banner).tickSpacing));
}
