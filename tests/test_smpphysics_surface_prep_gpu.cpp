// Runs SurfaceBones, SurfacePose and SurfaceTriangles (SurfacePrepCS.hlsl) on a WARP device and checks the driver
// each posed triangle records for the contact pass.

#include "surface_prep_gpu_harness.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <vector>

using namespace SmpPhysics;
using namespace SmpPhysics::SurfacePrepGpuTest;
using Catch::Approx;

namespace
{
	constexpr std::uint32_t kFirstDriverSlot{ 5 };
	constexpr std::uint32_t kSecondDriverSlot{ 7 };
	constexpr std::size_t kDriverSlots{ 8 };

	/** @brief Bone 0 follows driver 5, bone 1 driver 7 and bone 2 no driver. */
	std::vector<GpuRig::SurfacePrepBone> MakeBones()
	{
		std::vector<GpuRig::SurfacePrepBone> bones(3);
		for (GpuRig::SurfacePrepBone& bone : bones)
			bone.rotation = { 1.0f, 0.0f, 0.0f, 0.0f };
		bones[0].driver.x = kFirstDriverSlot;
		bones[1].driver.x = kSecondDriverSlot;
		bones[2].driver.x = GpuRig::kInvalidDriverSlot;
		return bones;
	}

	/** @brief Eight driver slots, driver 5 at x = 10 and driver 7 at y = 20. */
	std::vector<GpuRig::DriverWorld> MakeDrivers()
	{
		std::vector<GpuRig::DriverWorld> drivers(kDriverSlots);
		for (GpuRig::DriverWorld& driver : drivers)
			driver.rotation = { 1.0f, 0.0f, 0.0f, 0.0f };
		drivers[kFirstDriverSlot].translation = { 10.0f, 0.0f, 0.0f, 0.0f };
		drivers[kSecondDriverSlot].translation = { 0.0f, 20.0f, 0.0f, 0.0f };
		return drivers;
	}

	GpuRig::SurfacePrepVertex MakeVertex(float a_x, float a_y, std::uint32_t a_bone, float a_weight, std::uint32_t a_other = GpuRig::kInvalidDriverSlot, float a_otherWeight = 0.0f)
	{
		GpuRig::SurfacePrepVertex vertex;
		vertex.position = { a_x, a_y, 0.0f, 1.0f };
		vertex.bones = { a_bone, a_other, GpuRig::kInvalidDriverSlot, GpuRig::kInvalidDriverSlot };
		vertex.weights = { a_weight, a_otherWeight, 0.0f, 0.0f };
		return vertex;
	}

	std::uint32_t DriverOf(const GpuRig::SurfaceTriangle& a_triangle)
	{
		return std::bit_cast<std::uint32_t>(a_triangle.b.w);
	}
}

TEST_CASE("A posed triangle records the driver that carries most of its weight, plus one", "[smpphysics][surface_prep_gpu]")
{
	const std::vector<GpuRig::SurfacePrepVertex> vertices{
		MakeVertex(0.0f, 0.0f, 0, 1.0f), MakeVertex(1.0f, 0.0f, 0, 1.0f), MakeVertex(0.0f, 1.0f, 0, 0.6f, 1, 0.4f),
		MakeVertex(0.0f, 0.0f, 1, 1.0f), MakeVertex(1.0f, 0.0f, 1, 1.0f), MakeVertex(0.0f, 1.0f, 1, 1.0f),
		MakeVertex(0.0f, 0.0f, 0, 1.0f), MakeVertex(1.0f, 0.0f, 1, 1.0f), MakeVertex(0.0f, 1.0f, 2, 1.0f),
		MakeVertex(0.0f, 0.0f, 2, 1.0f), MakeVertex(1.0f, 0.0f, 2, 1.0f), MakeVertex(0.0f, 1.0f, 2, 1.0f)
	};
	std::vector<GpuRig::SurfacePrepTriangle> triangles(4);
	for (std::uint32_t index = 0; index < triangles.size(); ++index)
		triangles[index].corners = { index * 3u, index * 3u + 1u, index * 3u + 2u, index };

	const std::vector<GpuRig::SurfaceTriangle> records = Run(vertices, triangles, MakeBones(), MakeDrivers());
	REQUIRE(records.size() == 4);
	CHECK(DriverOf(records[0]) == kFirstDriverSlot + 1u);
	CHECK(DriverOf(records[1]) == kSecondDriverSlot + 1u);
	CHECK(DriverOf(records[2]) == kFirstDriverSlot + 1u);
	CHECK(DriverOf(records[3]) == 0u);

	CHECK(records[0].a.x == Approx(10.0f).margin(1e-5f));
	CHECK(records[1].a.y == Approx(20.0f).margin(1e-5f));
	CHECK(records[3].a.x == Approx(0.0f).margin(1e-5f));
	CHECK(std::bit_cast<std::uint32_t>(records[2].a.w) == 2u);
}

TEST_CASE("A posed vertex is scaled about its bone by the bone's skin scale", "[smpphysics][surface_prep_gpu]")
{
	std::vector<GpuRig::SurfacePrepBone> bones = MakeBones();
	bones[0].translation = { -4.0f, 0.0f, 0.0f, 1.5f };
	const std::vector<GpuRig::SurfacePrepVertex> vertices{ MakeVertex(4.0f, 0.0f, 0, 1.0f), MakeVertex(6.0f, 0.0f, 0, 1.0f), MakeVertex(4.0f, 2.0f, 0, 1.0f) };
	std::vector<GpuRig::SurfacePrepTriangle> triangles(1);
	triangles[0].corners = { 0u, 1u, 2u, 0u };

	const std::vector<GpuRig::SurfaceTriangle> records = Run(vertices, triangles, bones, MakeDrivers());
	REQUIRE(records.size() == 1);
	// Driver 5 sits at x = 10; the bind translation is already in world units, so only the vertex is scaled.
	CHECK(records[0].a.x == Approx(10.0f - 4.0f + 1.5f * 4.0f).margin(1e-4f));
	CHECK(records[0].b.x == Approx(10.0f - 4.0f + 1.5f * 6.0f).margin(1e-4f));
	CHECK(records[0].c.y == Approx(1.5f * 2.0f).margin(1e-4f));
}
