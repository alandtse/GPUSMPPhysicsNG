#include <catch2/catch_test_macros.hpp>

#include "smp/HdtBuildGate.h"

using SmpPhysics::HdtBuild;
using SmpPhysics::RejectHdtBuild;

namespace
{
	constexpr std::uint32_t kAfter = SmpPhysics::kHdtOwnerApiBuildTime + 3600u;
	constexpr std::uint32_t kBefore = SmpPhysics::kHdtOwnerApiBuildTime - 3600u;
}

TEST_CASE("The hdtSMP64 gate rejects a release older than the owner API", "[hdtgate]")
{
	CHECK(RejectHdtBuild({ 4, 1, 1, kAfter, true }).has_value());
	CHECK(RejectHdtBuild({ 3, 0, 0, kAfter, true }).has_value());
}

TEST_CASE("The hdtSMP64 gate rejects a dev build linked before the API settled", "[hdtgate]")
{
	const auto reason = RejectHdtBuild({ 4, 2, 0, kBefore, true });
	REQUIRE(reason.has_value());
	CHECK(reason->find("before the mesh owner API settled") != std::string::npos);
}

TEST_CASE("The hdtSMP64 gate accepts the owner API release and later", "[hdtgate]")
{
	CHECK_FALSE(RejectHdtBuild({ 4, 2, 0, kAfter, true }).has_value());
	CHECK_FALSE(RejectHdtBuild({ 4, 3, 0, kAfter, true }).has_value());
	CHECK_FALSE(RejectHdtBuild({ 5, 0, 0, kAfter, true }).has_value());
}

TEST_CASE("The grip service is used only from the build that carries it", "[hdtgate]")
{
	using SmpPhysics::HdtBuildHasGripService;
	CHECK_FALSE(HdtBuildHasGripService({ 4, 2, 0, SmpPhysics::kHdtGripApiBuildTime - 1u, true }));
	CHECK_FALSE(HdtBuildHasGripService({ 0, 0, 0, 0, false }));
	CHECK(HdtBuildHasGripService({ 4, 2, 0, SmpPhysics::kHdtGripApiBuildTime, true }));
}

TEST_CASE("The grip gate tells the builds of interface 2.3.0 apart", "[hdtgate]")
{
	constexpr std::uint32_t kLastOldLayout = 1797936400u;
	constexpr std::uint32_t kLastWeakHold = 1798093979u;
	constexpr std::uint32_t kLastStateByValue = 1798264230u;
	constexpr std::uint32_t kFirstStateByReference = 1798269436u;
	CHECK_FALSE(SmpPhysics::HdtBuildHasGripService({ 4, 3, 0, kLastOldLayout, true }));
	CHECK_FALSE(SmpPhysics::HdtBuildHasGripService({ 4, 3, 0, kLastWeakHold, true }));
	CHECK_FALSE(SmpPhysics::HdtBuildHasGripService({ 4, 3, 0, kLastStateByValue, true }));
	CHECK(SmpPhysics::HdtBuildHasGripService({ 4, 3, 0, kFirstStateByReference, true }));
}

TEST_CASE("The hdtSMP64 gate rejects a build whose version it could not read", "[hdtgate]")
{
	CHECK(RejectHdtBuild({ 0, 0, 0, 0, false }).has_value());
}
