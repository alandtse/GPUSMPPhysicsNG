// Unit tests for the world body cache, the background result and the pool built from several bodies.

#include "smp/BackgroundResult.h"
#include "smp/WorldBodyCache.h"

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <future>
#include <memory>
#include <stdexcept>
#include <thread>

using namespace SmpPhysics;

namespace
{
	WorldSoup FloorTriangle(float a_x)
	{
		return std::make_shared<const std::vector<Vec3>>(std::vector<Vec3>{ { a_x, 0.0f, 0.0f }, { a_x + 10.0f, 0.0f, 0.0f }, { a_x, 10.0f, 0.0f } });
	}

	int WaitFor(BackgroundResult<int>& a_result)
	{
		for (;;) {
			if (const auto value = a_result.Take())
				return *value;
			std::this_thread::yield();
		}
	}
}

TEST_CASE("The body cache adds a key once and keeps what was filled in", "[smpphysics][world_gather]")
{
	WorldBodyCache cache;
	cache.BeginWalk();
	{
		const auto first = cache.Visit(7);
		CHECK(first.added);
		first.body.triangles = FloorTriangle(0.0f);
	}
	cache.EndWalk();
	cache.BeginWalk();
	const auto again = cache.Visit(7);
	CHECK_FALSE(again.added);
	CHECK(again.body.triangles);
}

TEST_CASE("A walk drops the bodies it did not visit", "[smpphysics][world_gather]")
{
	WorldBodyCache cache;
	cache.BeginWalk();
	(void)cache.Visit(1);
	(void)cache.Visit(2);
	cache.EndWalk();
	cache.BeginWalk();
	(void)cache.Visit(2);
	cache.EndWalk();
	CHECK(cache.Size() == 1);
	cache.BeginWalk();
	CHECK(cache.Visit(1).added);
	CHECK_FALSE(cache.Visit(2).added);
	cache.Clear();
	CHECK(cache.Size() == 0);
}

TEST_CASE("A background result is taken once, after its work has run", "[smpphysics][world_gather]")
{
	BackgroundResult<int> result;
	CHECK_FALSE(result.Busy());
	CHECK_FALSE(result.Take());
	std::promise<void> release;
	result.Start([gate = release.get_future().share()] {
		gate.wait();
		return 5;
	});
	CHECK(result.Busy());
	CHECK_FALSE(result.Take());
	release.set_value();
	CHECK(WaitFor(result) == 5);
	CHECK_FALSE(result.Busy());
	CHECK_FALSE(result.Take());
}

TEST_CASE("Failed background work throws once and leaves nothing pending", "[smpphysics][world_gather]")
{
	BackgroundResult<int> result;
	result.Start([]() -> int { throw std::runtime_error("failed"); });
	CHECK_THROWS_AS(WaitFor(result), std::runtime_error);
	CHECK_FALSE(result.Busy());
	CHECK_FALSE(result.Take());
}

TEST_CASE("A discarded background result is never delivered", "[smpphysics][world_gather]")
{
	BackgroundResult<int> result;
	std::promise<void> release;
	result.Start([gate = release.get_future().share()] {
		gate.wait();
		return 1;
	});
	result.Discard();
	CHECK_FALSE(result.Busy());
	release.set_value();
	result.Start([] { return 2; });
	CHECK(WaitFor(result) == 2);
}

TEST_CASE("A near pool joins the bodies' triangles and leaves the far ones", "[smpphysics][world_gather]")
{
	const std::array<WorldSoup, 4> bodies{ FloorTriangle(0.0f), nullptr, FloorTriangle(20.0f), FloorTriangle(1000.0f) };
	const std::array<Vec3, 1> centre{ Vec3{} };
	const WorldPool pool = BuildNearPool(bodies, centre, 100.0f);
	CHECK(pool.triangles.size() == 2);
	CHECK_FALSE(pool.nodes.empty());
	CHECK_FALSE(pool.truncated);
}

TEST_CASE("A near pool ignores a body's trailing partial triangle", "[smpphysics][world_gather]")
{
	auto points = *FloorTriangle(0.0f);
	points.push_back({ 1.0f, 1.0f, 1.0f });
	const std::array<WorldSoup, 2> bodies{ std::make_shared<const std::vector<Vec3>>(points), FloorTriangle(20.0f) };
	const std::array<Vec3, 1> centre{ Vec3{} };
	const WorldPool pool = BuildNearPool(bodies, centre, 100.0f);
	REQUIRE(pool.triangles.size() == 2);
	for (const auto& triangle : pool.triangles)
		CHECK(triangle.a.z == 0.0f);
}
