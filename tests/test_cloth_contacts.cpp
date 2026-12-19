// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#include "smp/ClothContacts.h"

#include <catch2/catch_test_macros.hpp>

using namespace SmpPhysics;

namespace
{
	GpuRig::ColliderPacked MakeCollider(std::uint32_t a_kind, std::uint32_t a_driver)
	{
		GpuRig::ColliderPacked collider;
		collider.kind = { a_kind, a_driver, 0u, 0u };
		return collider;
	}

	std::vector<GpuRig::ColliderPacked> MakeStatics(std::size_t a_count)
	{
		std::vector<GpuRig::ColliderPacked> statics;
		for (std::size_t index = 0; index < a_count; ++index)
			statics.push_back(MakeCollider(1u, static_cast<std::uint32_t>(index)));
		return statics;
	}
}

TEST_CASE("Cloth colliders replace the reserved external slots with this frame's proxies", "[smpphysics][clothcontacts]")
{
	const std::vector<GpuRig::ColliderPacked> statics = MakeStatics(kExternalColliderSlots + 3);
	std::vector<GpuRig::ColliderPacked> external;
	for (std::size_t slot = 0; slot < kExternalColliderSlots; ++slot)
		external.push_back(MakeCollider(7u, 100u + static_cast<std::uint32_t>(slot)));

	std::vector<GpuRig::ColliderPacked> out;
	BuildClothColliders(statics, &external, out);

	REQUIRE(out.size() == statics.size());
	for (std::size_t index = 0; index < 3; ++index)
		CHECK(out[index].kind.y == statics[index].kind.y);
	for (std::size_t slot = 0; slot < kExternalColliderSlots; ++slot) {
		CHECK(out[3 + slot].kind.x == 7u);
		CHECK(out[3 + slot].kind.y == 100u + slot);
	}
}

TEST_CASE("Cloth colliders keep the static list when the external proxies do not fit", "[smpphysics][clothcontacts]")
{
	const std::vector<GpuRig::ColliderPacked> statics = MakeStatics(kExternalColliderSlots + 2);
	const std::vector<GpuRig::ColliderPacked> wrongSize(kExternalColliderSlots - 1, MakeCollider(7u, 0u));
	std::vector<GpuRig::ColliderPacked> out;

	BuildClothColliders(statics, &wrongSize, out);
	REQUIRE(out.size() == statics.size());
	CHECK(out.back().kind.x == 1u);

	BuildClothColliders(statics, nullptr, out);
	CHECK(out.size() == statics.size());
	CHECK(out.back().kind.x == 1u);

	const std::vector<GpuRig::ColliderPacked> fewStatics = MakeStatics(kExternalColliderSlots - 1);
	const std::vector<GpuRig::ColliderPacked> external(kExternalColliderSlots, MakeCollider(7u, 0u));
	BuildClothColliders(fewStatics, &external, out);
	CHECK(out.size() == fewStatics.size());
	CHECK(out.back().kind.x == 1u);
}

TEST_CASE("Cloth colliders for an empty claim are empty and a rebuild drops the earlier list", "[smpphysics][clothcontacts]")
{
	std::vector<GpuRig::ColliderPacked> out = MakeStatics(5);
	BuildClothColliders({}, nullptr, out);
	CHECK(out.empty());
}

TEST_CASE("Cloth particles start exempt from the colliders they begin inside", "[smpphysics][clothcontacts]")
{
	Collider capsule;
	capsule.type = Collider::Type::Capsule;
	capsule.driverIndex = 0;
	capsule.segmentA = { 0.0f, -2.0f, 0.0f };
	capsule.segmentB = { 0.0f, 2.0f, 0.0f };
	capsule.radius = 1.0f;
	Collider plane;
	plane.type = Collider::Type::Plane;
	plane.driverIndex = 0;
	plane.center = { 0.0f, 0.0f, -5.0f };
	plane.normal = { 0.0f, 0.0f, 1.0f };

	ClothSolverMesh mesh;
	mesh.particles.resize(3);
	mesh.particles[0].position = { 0.0f, 0.0f, 0.0f };
	mesh.particles[1].position = { 3.0f, 0.0f, 0.0f };
	mesh.particles[2].position = { 0.0f, 0.0f, -4.0f };
	mesh.particles[2].exemptMask = 0xFFu;

	ApplyClothRestExemptions(mesh, { capsule, plane }, { Transform{} }, 0.01f);

	CHECK(mesh.particles[0].exemptMask == 0x1u);
	CHECK(mesh.particles[1].exemptMask == 0x0u);
	CHECK(mesh.particles[2].exemptMask == 0x0u);
}

TEST_CASE("Cloth drivers pack each world transform the way the compute shaders read it", "[smpphysics][clothcontacts]")
{
	Transform first;
	first.rotation = { 0.5f, 0.1f, 0.2f, 0.3f };
	first.translation = { 4.0f, 5.0f, 6.0f };
	Transform second;
	second.translation = { -1.0f, -2.0f, -3.0f };

	std::vector<GpuRig::DriverWorld> out(9);
	BuildClothDrivers({ first, second }, out);

	REQUIRE(out.size() == 2);
	CHECK(out[0].rotation.x == first.rotation.w);
	CHECK(out[0].rotation.y == first.rotation.x);
	CHECK(out[0].rotation.z == first.rotation.y);
	CHECK(out[0].rotation.w == first.rotation.z);
	CHECK(out[0].translation.x == 4.0f);
	CHECK(out[0].translation.z == 6.0f);
	CHECK(out[0].translation.w == 0.0f);
	CHECK(out[1].translation.y == -2.0f);

	BuildClothDrivers({}, out);
	CHECK(out.empty());
}
