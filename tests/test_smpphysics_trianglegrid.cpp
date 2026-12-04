// Unit tests for the skinned-surface contact queries (src/smp/TriangleGrid.cpp).
// Pure maths; no game/D3D dependency.

#include "smp/TriangleGrid.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstdint>
#include <vector>

using namespace SmpPhysics;
using Catch::Approx;

namespace
{
	struct Mesh
	{
		std::vector<Vec3> vertices;
		std::vector<std::uint32_t> indices;
	};

	/** @brief A square in the z = 0 plane, a_half to each side, facing +Z. */
	Mesh MakeFloor(float a_half)
	{
		Mesh mesh;
		mesh.vertices = { { -a_half, -a_half, 0.0f }, { a_half, -a_half, 0.0f }, { a_half, a_half, 0.0f }, { -a_half, a_half, 0.0f } };
		mesh.indices = { 0, 1, 2, 0, 2, 3 };
		return mesh;
	}

	TriangleGrid BuildGrid(const Mesh& a_mesh)
	{
		TriangleGrid grid;
		grid.Build(a_mesh.vertices, a_mesh.indices, 2.0f);
		return grid;
	}
}

TEST_CASE("A sphere in front of a face touches it by its reach minus the gap", "[smpphysics][trianglegrid]")
{
	const TriangleGrid grid = BuildGrid(MakeFloor(5.0f));
	REQUIRE(grid.TriangleCount() == 2);

	const Contact contact = grid.Query({ 1.0f, 1.0f, 0.5f }, 1.0f, 0.4f);
	CHECK(contact.depth == Approx(0.5f));
	CHECK(contact.normal.z == Approx(1.0f));
}

TEST_CASE("A one-sided face holds a sphere up to its allowance behind it and ignores one past the deep push reach", "[smpphysics][trianglegrid]")
{
	const TriangleGrid grid = BuildGrid(MakeFloor(5.0f));

	CHECK(grid.Query({ 0.0f, 0.0f, -0.3f }, 1.0f, 0.4f).depth == Approx(1.3f));
	CHECK(grid.Query({ 0.0f, 0.0f, -(0.4f + kDeepPushReach + 0.1f) }, 1.0f, 0.4f).depth == 0.0f);
}

TEST_CASE("A one-sided face reaches kDeepPushReach behind itself at its full allowance", "[smpphysics][trianglegrid]")
{
	const TriangleGrid grid = BuildGrid(MakeFloor(5.0f));
	constexpr float kPenetration = 0.4f;

	// A sphere a unit behind the face is past the allowance alone, so only the deep push reach finds it.
	const Contact deep = grid.Query({ 0.0f, 0.0f, -1.0f }, 1.0f, kPenetration);
	CHECK(deep.depth == Approx(2.0f));
	CHECK(deep.normal.z == Approx(1.0f));

	// The reach ends at the allowance plus kDeepPushReach, and the depth itself is not capped.
	CHECK(grid.Query({ 0.0f, 0.0f, -(kPenetration + kDeepPushReach) }, 1.0f, kPenetration).depth > 0.0f);
	CHECK(grid.Query({ 0.0f, 0.0f, -(kPenetration + kDeepPushReach + 0.1f) }, 1.0f, kPenetration).depth == 0.0f);

	// A two-sided and a flipped face keep today's rule at the same offsets.
	CHECK(grid.Query({ 0.0f, 0.0f, -1.0f }, 1.0f, 0.0f).depth == 0.0f);
	CHECK(grid.Query({ 0.0f, 0.0f, -2.5f }, 1.0f, 0.0f).depth == 0.0f);
	CHECK(grid.Query({ 0.0f, 0.0f, -1.0f }, 1.0f, -kPenetration).depth == 0.0f);
	CHECK(grid.Query({ 0.0f, 0.0f, -2.5f }, 1.0f, -kPenetration).depth == 0.0f);
}

TEST_CASE("A zero deep reach leaves a one-sided face holding only its allowance", "[smpphysics][trianglegrid]")
{
	const TriangleGrid grid = BuildGrid(MakeFloor(5.0f));

	CHECK(grid.Query({ 0.0f, 0.0f, -1.0f }, 1.0f, 0.4f).depth > 0.0f);
	CHECK(grid.Query({ 0.0f, 0.0f, -1.0f }, 1.0f, 0.4f, 0.0f).depth == 0.0f);
	CHECK(grid.Query({ 0.0f, 0.0f, -0.3f }, 1.0f, 0.4f, 0.0f).depth == Approx(1.3f));
}

TEST_CASE("A zero allowance makes a face two-sided", "[smpphysics][trianglegrid]")
{
	const TriangleGrid grid = BuildGrid(MakeFloor(5.0f));

	const Contact above = grid.Query({ 0.0f, 0.0f, 0.25f }, 1.0f, 0.0f);
	CHECK(above.depth == Approx(0.75f));
	CHECK(above.normal.z == Approx(1.0f));

	const Contact below = grid.Query({ 0.0f, 0.0f, -0.25f }, 1.0f, 0.0f);
	CHECK(below.depth == Approx(0.75f));
	CHECK(below.normal.z == Approx(-1.0f));
}

TEST_CASE("A negative allowance flips the faces", "[smpphysics][trianglegrid]")
{
	const TriangleGrid grid = BuildGrid(MakeFloor(5.0f));

	const Contact contact = grid.Query({ 0.0f, 0.0f, -0.5f }, 1.0f, -0.4f);
	CHECK(contact.depth == Approx(0.5f));
	CHECK(contact.normal.z == Approx(-1.0f));
	CHECK(grid.Query({ 0.0f, 0.0f, 0.5f }, 1.0f, -0.4f).depth == 0.0f);
}

TEST_CASE("A sphere whose centre projects off the triangle touches nothing", "[smpphysics][trianglegrid]")
{
	const TriangleGrid grid = BuildGrid(MakeFloor(5.0f));

	CHECK(grid.Query({ 5.5f, 0.0f, 0.2f }, 1.0f, 0.4f).depth == 0.0f);
	CHECK(grid.Query({ 0.0f, 0.0f, 9.0f }, 1.0f, 0.4f).depth == 0.0f);
	CHECK(grid.Query({ 100.0f, -50.0f, 0.3f }, 1.0f, 0.4f).depth == 0.0f);
}

TEST_CASE("The deepest of several faces wins", "[smpphysics][trianglegrid]")
{
	Mesh stack = MakeFloor(5.0f);
	for (const Vec3& corner : { Vec3{ -5.0f, -5.0f, 0.4f }, Vec3{ 5.0f, -5.0f, 0.4f }, Vec3{ 5.0f, 5.0f, 0.4f } }) {
		stack.indices.push_back(static_cast<std::uint32_t>(stack.vertices.size()));
		stack.vertices.push_back(corner);
	}
	const TriangleGrid grid = BuildGrid(stack);

	CHECK(grid.Query({ 2.0f, -2.0f, 0.5f }, 1.0f, 0.4f).depth == Approx(0.9f));
}

TEST_CASE("A sphere outside a shell is not pushed through a face it is behind far away", "[smpphysics][trianglegrid]")
{
	Mesh stack = MakeFloor(5.0f);
	for (const Vec3& corner : { Vec3{ -5.0f, -5.0f, 6.0f }, Vec3{ 5.0f, -5.0f, 6.0f }, Vec3{ 5.0f, 5.0f, 6.0f } }) {
		stack.indices.push_back(static_cast<std::uint32_t>(stack.vertices.size()));
		stack.vertices.push_back(corner);
	}
	const TriangleGrid grid = BuildGrid(stack);

	CHECK(grid.Query({ 2.0f, -2.0f, 0.5f }, 1.0f, 0.4f).depth == Approx(0.5f));
}

TEST_CASE("A sphere behind several faces is pushed out through the nearest one", "[smpphysics][trianglegrid]")
{
	Mesh stack = MakeFloor(5.0f);
	for (const Vec3& corner : { Vec3{ -5.0f, -5.0f, 3.0f }, Vec3{ 5.0f, -5.0f, 3.0f }, Vec3{ 5.0f, 5.0f, 3.0f } }) {
		stack.indices.push_back(static_cast<std::uint32_t>(stack.vertices.size()));
		stack.vertices.push_back(corner);
	}
	const TriangleGrid grid = BuildGrid(stack);

	CHECK(grid.Query({ 2.0f, -2.0f, -1.0f }, 1.0f, 0.4f).depth == Approx(2.0f));
}

TEST_CASE("Degenerate and out-of-range triangles are skipped and a huge mesh gets bigger cells", "[smpphysics][trianglegrid]")
{
	Mesh mesh;
	mesh.vertices = { { 0, 0, 0 }, { 1, 0, 0 }, { 2, 0, 0 }, { 0, 1, 0 }, { 5000, 5000, 5000 } };
	mesh.indices = { 0, 1, 2, 0, 1, 99, 0, 1, 3, 0, 3, 4 };
	TriangleGrid grid;
	grid.Build(mesh.vertices, mesh.indices, 0.01f);
	CHECK(grid.TriangleCount() == 2);
	CHECK(grid.Query({ 0.3f, 0.3f, 0.2f }, 0.5f, 0.4f).depth > 0.0f);
}

TEST_CASE("An empty grid answers every query with no contact", "[smpphysics][trianglegrid]")
{
	TriangleGrid grid;
	grid.Build({}, {}, 2.0f);
	CHECK(grid.TriangleCount() == 0);
	CHECK(grid.Query({ 0, 0, 0 }, 1.0f, 0.4f).depth == 0.0f);
}

TEST_CASE("Faces at exactly equal depth resolve to the lower triangle index", "[smpphysics][trianglegrid]")
{
	// Both faces are 0.5 from the point, so their depths tie exactly and only the triangle index can decide.
	const Vec3 facingX0{ 0.0f, -2.0f, -2.0f };
	const Vec3 facingX1{ 0.0f, 2.0f, 2.0f };
	const Vec3 facingX2{ 0.0f, -2.0f, 2.0f };
	const Vec3 facingZ0{ -2.0f, -2.0f, 0.0f };
	const Vec3 facingZ1{ 2.0f, -2.0f, 0.0f };
	const Vec3 facingZ2{ 2.0f, 2.0f, 0.0f };
	const Vec3 point{ 0.5f, 0.0f, 0.5f };

	Mesh xFirst;
	xFirst.vertices = { facingX0, facingX1, facingX2, facingZ0, facingZ1, facingZ2 };
	xFirst.indices = { 0, 1, 2, 3, 4, 5 };
	const Contact xWins = BuildGrid(xFirst).Query(point, 1.0f, 0.4f);
	CHECK(xWins.depth == Approx(0.5f));
	CHECK(xWins.normal.x == Approx(1.0f));
	CHECK(xWins.normal.z == Approx(0.0f));

	Mesh zFirst;
	zFirst.vertices = { facingZ0, facingZ1, facingZ2, facingX0, facingX1, facingX2 };
	zFirst.indices = { 0, 1, 2, 3, 4, 5 };
	const Contact zWins = BuildGrid(zFirst).Query(point, 1.0f, 0.4f);
	CHECK(zWins.depth == Approx(0.5f));
	CHECK(zWins.normal.z == Approx(1.0f));
	CHECK(zWins.normal.x == Approx(0.0f));
}

TEST_CASE("A grid whose triangles stretch across the whole mesh answers as a single-cell one does", "[smpphysics][trianglegrid]")
{
	// A fine patch of small faces plus faces stretched 600 units to a far corner, as a surface posed before its bones are placed has.
	Mesh mesh;
	constexpr int kSide = 24;
	for (int y = 0; y <= kSide; ++y) {
		for (int x = 0; x <= kSide; ++x)
			mesh.vertices.push_back({ static_cast<float>(x), static_cast<float>(y), 0.0f });
	}
	for (int y = 0; y < kSide; ++y) {
		for (int x = 0; x < kSide; ++x) {
			const auto corner = static_cast<std::uint32_t>(y * (kSide + 1) + x);
			mesh.indices.insert(mesh.indices.end(), { corner, corner + 1, corner + kSide + 2, corner, corner + kSide + 2, corner + kSide + 1 });
		}
	}
	const auto far = static_cast<std::uint32_t>(mesh.vertices.size());
	mesh.vertices.push_back({ 600.0f, 500.0f, 300.0f });
	for (std::uint32_t edge = 0; edge + 1 < 60; ++edge)
		mesh.indices.insert(mesh.indices.end(), { edge % (kSide + 1), edge % (kSide + 1) + 1, far });

	TriangleGrid fine;
	fine.Build(mesh.vertices, mesh.indices, 2.0f);
	TriangleGrid single;
	single.Build(mesh.vertices, mesh.indices, 5000.0f);
	REQUIRE(fine.TriangleCount() == single.TriangleCount());
	for (const Vec3& point : { Vec3{ 3.3f, 4.1f, 0.4f }, Vec3{ 12.2f, 20.7f, -0.3f }, Vec3{ 23.5f, 0.5f, 0.6f }, Vec3{ 300.0f, 250.0f, 150.0f }, Vec3{ 50.0f, 40.0f, 20.0f } }) {
		const Contact a = fine.Query(point, 1.0f, 0.4f);
		const Contact b = single.Query(point, 1.0f, 0.4f);
		CHECK(a.depth == Approx(b.depth).margin(1e-5f));
		CHECK(fine.NearestFaceDistance(point, 8.0f) == Approx(single.NearestFaceDistance(point, 8.0f)).margin(1e-5f));
	}
}

TEST_CASE("A sphere in front of a thin limb is not taken by the face on its far side", "[smpphysics][trianglegrid]")
{
	// A slab six units thick: its top faces +Z at z = 0 and its bottom faces -Z at z = -6.
	Mesh slab = MakeFloor(5.0f);
	const auto base = static_cast<std::uint32_t>(slab.vertices.size());
	for (const Vec3& corner : MakeFloor(5.0f).vertices)
		slab.vertices.push_back({ corner.x, corner.y, -6.0f });
	slab.indices.insert(slab.indices.end(), { base, base + 2, base + 1, base, base + 3, base + 2 });
	const TriangleGrid grid = BuildGrid(slab);
	REQUIRE(grid.TriangleCount() == 4);

	// Hanging 1.5 units clear of the top, out of reach of it, the sphere is 7.5 units behind the bottom face.
	const Contact hanging = grid.Query({ 0.0f, 0.0f, 1.5f }, 1.0f, 0.4f);
	INFO("depth " << hanging.depth << " normal z " << hanging.normal.z);
	CHECK(hanging.depth == 0.0f);

	// Sunk a unit into the top it is pushed back out through the top, not on through the bottom.
	const Contact sunk = grid.Query({ 0.0f, 0.0f, -1.0f }, 1.0f, 0.4f);
	CHECK(sunk.normal.z == Approx(1.0f));
}

namespace
{
	/** @brief A vertical wall in the x = 0 plane, a_half to each side, tessellated at a_step so its vertices sit near its middle. */
	Mesh MakeWall(float a_half, float a_step)
	{
		Mesh mesh;
		const int steps = static_cast<int>(std::lround(2.0f * a_half / a_step));
		const auto coord = [&](int a_index) { return -a_half + static_cast<float>(a_index) * a_step; };
		for (int row = 0; row <= steps; ++row) {
			for (int column = 0; column <= steps; ++column)
				mesh.vertices.push_back({ 0.0f, coord(column), coord(row) });
		}
		const auto at = [&](int a_row, int a_column) { return static_cast<std::uint32_t>(a_row * (steps + 1) + a_column); };
		for (int row = 0; row < steps; ++row) {
			for (int column = 0; column < steps; ++column) {
				mesh.indices.insert(mesh.indices.end(), { at(row, column), at(row, column + 1), at(row + 1, column + 1) });
				mesh.indices.insert(mesh.indices.end(), { at(row, column), at(row + 1, column + 1), at(row + 1, column) });
			}
		}
		return mesh;
	}
}

TEST_CASE("A vertex collider pushes a sphere back out from whichever side of the body it is on", "[smpphysics][trianglegrid]")
{
	const TriangleGrid grid = BuildGrid(MakeWall(5.0f, 0.5f));

	// In front of the wall the face rule already holds it.
	const Contact front = grid.QueryVertices({ 1.0f, 0.0f, 0.0f }, 2.0f);
	CHECK(front.depth == Approx(1.0f));
	CHECK(front.normal.x == Approx(1.0f));

	// Behind the wall, inside the body, only the vertices hold it: the normal points out of the body, not along the face normal.
	const Contact behind = grid.QueryVertices({ -1.0f, 0.0f, 0.0f }, 2.0f);
	CHECK(behind.depth == Approx(1.0f));
	CHECK(behind.normal.x == Approx(-1.0f));
	CHECK(grid.QueryVertices({ -1.0f, 0.0f, 0.0f }, 0.5f).depth == 0.0f);

	// Behind a one-sided face the face rule pushes the wrong way, which is why the vertices are paired with it.
	const Contact faceOnly = grid.Query({ -1.0f, 0.0f, 0.0f }, 2.0f, 0.1f);
	CHECK(faceOnly.depth > 0.0f);
	CHECK(faceOnly.normal.x == Approx(1.0f));
}

TEST_CASE("A vertex collider reaches no further than the sphere's own reach", "[smpphysics][trianglegrid]")
{
	const TriangleGrid grid = BuildGrid(MakeFloor(5.0f));

	// Above the middle of the floor the nearest vertex is 7.07 away, so a reach of 1 misses it even though every face is in front.
	CHECK(grid.QueryVertices({ 0.0f, 0.0f, 0.5f }, 1.0f).depth == 0.0f);
	// A corner of the floor lies sqrt(0.3^2 + 0.3^2 + 0.2^2) = sqrt(0.22) from a point just off it.
	const Contact nearCorner = grid.QueryVertices({ 5.3f, 5.3f, 0.2f }, 1.0f);
	CHECK(nearCorner.depth == Approx(1.0f - std::sqrt(0.22f)));
	CHECK(nearCorner.normal.x > 0.0f);
}
