// Unit tests for the per-frame totals and percentiles the Havok step timer reports.

#include "Utils/StepTimeStats.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

using Catch::Approx;

TEST_CASE("An empty recorder summarises to zeros", "[steptime]")
{
	const StepTimeStats::Summary summary = StepTimeStats::Recorder{}.Summarize();
	REQUIRE(summary.calls == 0);
	REQUIRE(summary.frames == 0);
	REQUIRE(summary.millisecondsPerCall == 0.0);
	REQUIRE(summary.p99FrameMilliseconds == 0.0);
}

TEST_CASE("Calls in one frame add up to that frame's time", "[steptime]")
{
	StepTimeStats::Recorder recorder;
	recorder.Add(1.0);
	recorder.Add(3.0);
	recorder.NextFrame();
	recorder.Add(2.0);
	recorder.NextFrame();

	const StepTimeStats::Summary summary = recorder.Summarize();
	REQUIRE(summary.calls == 3);
	REQUIRE(summary.steppedFrames == 2);
	REQUIRE(summary.millisecondsPerCall == Approx(2.0));
	REQUIRE(summary.maxCallMilliseconds == Approx(3.0));
	REQUIRE(summary.millisecondsPerSteppedFrame == Approx(3.0));
	REQUIRE(summary.callsPerSteppedFrame == Approx(1.5));
	REQUIRE(summary.maxFrameMilliseconds == Approx(4.0));
}

TEST_CASE("A frame without a call counts as a frame but not as a stepped one", "[steptime]")
{
	StepTimeStats::Recorder recorder;
	recorder.NextFrame();
	recorder.Add(2.0);
	recorder.NextFrame();
	recorder.NextFrame();

	const StepTimeStats::Summary summary = recorder.Summarize();
	REQUIRE(summary.frames == 3);
	REQUIRE(summary.steppedFrames == 1);
	REQUIRE(summary.millisecondsPerSteppedFrame == Approx(2.0));
	REQUIRE(summary.p50FrameMilliseconds == Approx(2.0));
}

TEST_CASE("The frame still open is left out of the per-frame means", "[steptime]")
{
	StepTimeStats::Recorder recorder;
	recorder.Add(2.0);
	recorder.NextFrame();
	recorder.Add(10.0);

	const StepTimeStats::Summary summary = recorder.Summarize();
	REQUIRE(summary.calls == 2);
	REQUIRE(summary.millisecondsPerSteppedFrame == Approx(2.0));
	REQUIRE(summary.callsPerSteppedFrame == Approx(1.0));
}

TEST_CASE("Frame percentiles use the nearest rank", "[steptime]")
{
	StepTimeStats::Recorder recorder;
	for (int i = 100; i >= 1; --i) {
		recorder.Add(static_cast<double>(i));
		recorder.NextFrame();
	}

	const StepTimeStats::Summary summary = recorder.Summarize();
	REQUIRE(summary.p50FrameMilliseconds == Approx(50.0));
	REQUIRE(summary.p95FrameMilliseconds == Approx(95.0));
	REQUIRE(summary.p99FrameMilliseconds == Approx(99.0));
	REQUIRE(summary.maxFrameMilliseconds == Approx(100.0));
}

TEST_CASE("Reset clears everything", "[steptime]")
{
	StepTimeStats::Recorder recorder;
	recorder.Add(5.0);
	recorder.NextFrame();
	recorder.Reset();

	const StepTimeStats::Summary summary = recorder.Summarize();
	REQUIRE(summary.calls == 0);
	REQUIRE(summary.frames == 0);
	REQUIRE(summary.maxFrameMilliseconds == 0.0);
}
