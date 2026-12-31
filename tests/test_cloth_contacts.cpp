// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#include "smp/ClothContacts.h"

#include <catch2/catch_test_macros.hpp>

using namespace SmpPhysics;

namespace
{
	/** @brief An upright plate at x = a_x facing away from the wearer, whose spine is at x = 0. */
	SkinnedSurface MakePlate(float a_x)
	{
		SkinnedSurface surface;
		for (const Vec3& corner : { Vec3{ a_x, -10.0f, 0.0f }, Vec3{ a_x, 10.0f, 0.0f }, Vec3{ a_x, 10.0f, 20.0f }, Vec3{ a_x, -10.0f, 20.0f } }) {
			SkinnedVertex& vertex = surface.vertices.emplace_back();
			vertex.position = corner;
			vertex.bone[0] = 0;
			vertex.weight[0] = 1.0f;
		}
		surface.indices = { 0, 1, 2, 0, 2, 3 };
		surface.skinToBone = { Transform{} };
		surface.boneDriver = { 0 };
		surface.contactPenetration = kArmorSurfacePenetration;
		surface.deepPush = false;
		return surface;
	}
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

TEST_CASE("Points under worn armor are counted once, whatever plates cover them", "[smpphysics][clothcontacts]")
{
	const std::vector<Vec3> points{ { 6.0f, 0.0f, 10.0f }, { 14.0f, 0.0f, 10.0f }, { 20.0f, 0.0f, 10.0f }, { 6.0f, 0.0f, 30.0f } };
	CHECK(CountUnderArmor(points, { MakePlate(10.0f), MakePlate(18.0f) }, { Transform{} }, Vec3{}) == 2);

	SkinnedSurface body = MakePlate(10.0f);
	body.deepPush = true;
	CHECK(CountUnderArmor(points, { body }, { Transform{} }, Vec3{}) == 0);
	body.deepPush = false;
	body.skin = true;
	CHECK(CountUnderArmor(points, { body }, { Transform{} }, Vec3{}) == 0);
}
