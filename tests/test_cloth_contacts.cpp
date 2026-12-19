// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#include "smp/ClothContacts.h"

#include <catch2/catch_test_macros.hpp>

using namespace SmpPhysics;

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
