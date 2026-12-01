// Unit tests for decoding the triangles of a havok compressed mesh chunk.

#include "Utils/CompressedMesh.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cstdint>
#include <vector>

using Catch::Approx;
using Util::CompressedMesh::Apply;
using Util::CompressedMesh::DecodeChunk;
using Util::CompressedMesh::Point;
using Util::CompressedMesh::QsTransform;

namespace
{
	// Four corners of a unit square in steps of the error: (0,0,0) (1,0,0) (0,1,0) (1,1,0).
	constexpr std::array<std::uint16_t, 12> kSquare{ 0, 0, 0, 1, 0, 0, 0, 1, 0, 1, 1, 0 };
}

TEST_CASE("A vertex is its steps times the error, from the offset", "[compressedmesh]")
{
	const std::array<std::uint16_t, 3> indices{ 0, 1, 2 };
	std::vector<Point> out;
	DecodeChunk(kSquare, indices, {}, { 10.0f, 20.0f, 30.0f }, 0.5f, out);
	REQUIRE(out.size() == 3);
	CHECK(out[0] == Point{ 10.0f, 20.0f, 30.0f });
	CHECK(out[1] == Point{ 10.5f, 20.0f, 30.0f });
	CHECK(out[2] == Point{ 10.0f, 20.5f, 30.0f });
}

TEST_CASE("A strip of four indices is two triangles, the second wound the other way", "[compressedmesh]")
{
	const std::array<std::uint16_t, 4> indices{ 0, 1, 2, 3 };
	const std::array<std::uint16_t, 1> strips{ 4 };
	std::vector<Point> out;
	DecodeChunk(kSquare, indices, strips, { 0.0f, 0.0f, 0.0f }, 1.0f, out);
	REQUIRE(out.size() == 6);
	CHECK(out[3] == Point{ 0.0f, 1.0f, 0.0f });
	CHECK(out[4] == Point{ 1.0f, 0.0f, 0.0f });
	CHECK(out[5] == Point{ 1.0f, 1.0f, 0.0f });
}

TEST_CASE("Indices after the strips are a plain list", "[compressedmesh]")
{
	const std::array<std::uint16_t, 6> indices{ 0, 1, 2, 1, 3, 2 };
	const std::array<std::uint16_t, 1> strips{ 3 };
	std::vector<Point> out;
	DecodeChunk(kSquare, indices, strips, { 0.0f, 0.0f, 0.0f }, 1.0f, out);
	CHECK(out.size() == 6);
}

TEST_CASE("Stitch triangles and indices past the vertices are left out", "[compressedmesh]")
{
	const std::array<std::uint16_t, 9> indices{ 0, 1, 1, 0, 1, 9, 0, 1, 2 };
	std::vector<Point> out;
	DecodeChunk(kSquare, indices, {}, { 0.0f, 0.0f, 0.0f }, 1.0f, out);
	CHECK(out.size() == 3);
}

TEST_CASE("A strip longer than the indices decodes nothing more", "[compressedmesh]")
{
	const std::array<std::uint16_t, 3> indices{ 0, 1, 2 };
	const std::array<std::uint16_t, 1> strips{ 5 };
	std::vector<Point> out;
	DecodeChunk(kSquare, indices, strips, { 0.0f, 0.0f, 0.0f }, 1.0f, out);
	CHECK(out.empty());
}

TEST_CASE("A transform scales, then rotates, then translates", "[compressedmesh]")
{
	// A quarter turn about z takes +x to +y.
	const float half = 0.70710678f;
	const QsTransform transform{ { 1.0f, 2.0f, 3.0f }, { 0.0f, 0.0f, half, half }, { 2.0f, 1.0f, 1.0f } };
	const Point moved = Apply(transform, { 1.0f, 0.0f, 0.0f });
	CHECK(moved[0] == Approx(1.0f).margin(1e-5));
	CHECK(moved[1] == Approx(4.0f).margin(1e-5));
	CHECK(moved[2] == Approx(3.0f).margin(1e-5));
}

TEST_CASE("The identity transform leaves a point alone", "[compressedmesh]")
{
	CHECK(Apply({}, { 4.0f, -5.0f, 6.0f }) == Point{ 4.0f, -5.0f, 6.0f });
}
