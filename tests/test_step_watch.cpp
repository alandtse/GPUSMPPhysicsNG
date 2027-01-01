// Unit tests for the watch that warns when the GPU steps keep being skipped without the solver failing.

#include "d3d/StepWatch.h"

#include <catch2/catch_test_macros.hpp>

#include <set>
#include <string_view>

using SmpPhysics::StepSkip;
using SmpPhysics::StepWatch;

namespace
{
	constexpr float kFrame = 1.0f / 64.0f;
	constexpr int kWindowFrames = static_cast<int>(StepWatch::kWindowSeconds * 64.0f);

	/** @brief Notes a_seconds of frames of which a_skippedOfFour in every four are skipped, and counts the reports. */
	int Reports(StepWatch& a_watch, float a_seconds, int a_skippedOfFour, StepSkip a_cause = StepSkip::RendererBusy)
	{
		int reports = 0;
		for (int frame = 0; frame < static_cast<int>(a_seconds * 64.0f); ++frame) {
			if (a_watch.Note(frame % 4 < a_skippedOfFour ? a_cause : StepSkip::None, kFrame))
				++reports;
		}
		return reports;
	}
}

TEST_CASE("Steps that run, and a few that are skipped, are not reported", "[smpphysics][stepwatch]")
{
	StepWatch watch;
	CHECK(Reports(watch, 20.0f, 0) == 0);
	CHECK(Reports(watch, 20.0f, 1) == 0);
	CHECK(Reports(watch, 20.0f, 2) == 0);
}

TEST_CASE("A window whose steps were all skipped is reported when it ends, with its count and cause", "[smpphysics][stepwatch]")
{
	StepWatch watch;
	for (int frame = 1; frame < kWindowFrames; ++frame)
		REQUIRE_FALSE(watch.Note(StepSkip::RendererBusy, kFrame));
	const auto stall = watch.Note(StepSkip::UploadRefused, kFrame);
	REQUIRE(stall);
	CHECK(stall->skipped == static_cast<std::uint32_t>(kWindowFrames));
	CHECK(stall->frames == static_cast<std::uint32_t>(kWindowFrames));
	CHECK(stall->cause == StepSkip::UploadRefused);
}

TEST_CASE("Most of a window's steps being skipped is reported too", "[smpphysics][stepwatch]")
{
	StepWatch watch;
	CHECK(Reports(watch, StepWatch::kWindowSeconds, 3) == 1);
}

TEST_CASE("A lasting stall is reported once a minute", "[smpphysics][stepwatch]")
{
	StepWatch watch;
	CHECK(Reports(watch, StepWatch::kQuietSeconds, 4) == 1);
	CHECK(Reports(watch, StepWatch::kQuietSeconds, 4) == 1);
}

TEST_CASE("A short stall between running steps does not carry into the next window", "[smpphysics][stepwatch]")
{
	StepWatch watch;
	for (int window = 0; window < 4; ++window) {
		CHECK(Reports(watch, 2.0f, 4) == 0);
		CHECK(Reports(watch, 3.0f, 0) == 0);
	}
}

TEST_CASE("A stall that has ended is not reported again once the quiet time is over", "[smpphysics][stepwatch]")
{
	StepWatch watch;
	CHECK(Reports(watch, StepWatch::kQuietSeconds, 4) == 1);
	CHECK(Reports(watch, StepWatch::kQuietSeconds, 0) == 0);
}

TEST_CASE("Frames that cover no time neither count nor end a window", "[smpphysics][stepwatch]")
{
	StepWatch watch;
	for (int frame = 0; frame < 10 * kWindowFrames; ++frame)
		REQUIRE_FALSE(watch.Note(StepSkip::RendererBusy, 0.0f));
	CHECK(Reports(watch, StepWatch::kWindowSeconds, 0) == 0);
}

TEST_CASE("Every cause a step can be skipped for has its own words", "[smpphysics][stepwatch]")
{
	const std::set<std::string_view> reasons{ SmpPhysics::StepSkipReason(StepSkip::None), SmpPhysics::StepSkipReason(StepSkip::RendererBusy),
		SmpPhysics::StepSkipReason(StepSkip::NothingPacked), SmpPhysics::StepSkipReason(StepSkip::UploadRefused) };
	CHECK(reasons.size() == 4);
}
