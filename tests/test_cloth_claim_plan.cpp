// Unit tests for planning vertex-cloth meshes of a claim and its frame settings (src/smp/ClothClaimPlan.h).

#include "smp/ClothClaimPlan.h"
#include "smp/SolverCommon.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <array>
#include <limits>
#include <string>
#include <vector>

using namespace SmpPhysics;
using Catch::Approx;

namespace
{
	RigBone MakeBone(const char* a_name, bool a_kinematic)
	{
		RigBone bone;
		bone.name = a_name;
		bone.kinematic = a_kinematic;
		return bone;
	}

	RigClothMesh MakeXmlMesh()
	{
		RigClothMesh mesh;
		mesh.shape = "Cape";
		mesh.bend = 0.7f;
		mesh.stretchLimit = 1.05f;
		mesh.thickness = 0.8f;
		mesh.wind = 2.5f;
		mesh.pinBones = { "Neck", "Shoulder" };
		return mesh;
	}
}

TEST_CASE("Mode Off plans no cloth even when entries and overrides match", "[smpphysics][clothplan]")
{
	SmpRig rig;
	rig.bones.push_back(MakeBone("Neck", true));
	rig.clothMeshes.push_back(MakeXmlMesh());
	const std::vector<ClothPlan> plans = PlanClothMeshes(ClothMode::Off, rig, { "Cape" }, { { "Neck" } }, { "Cape", "Robe" });
	CHECK(plans.empty());
}

TEST_CASE("An XML cloth entry plans its geometry with its own pins and settings", "[smpphysics][clothplan]")
{
	SmpRig rig;
	rig.bones.push_back(MakeBone("Neck", true));
	rig.bones.push_back(MakeBone("Cape1", false));
	const RigClothMesh mesh = MakeXmlMesh();
	rig.clothMeshes.push_back(mesh);

	const std::vector<std::string> geometryNames{ "Hat", "Cape" };
	const std::vector<std::vector<std::string>> skinBones{ { "Head" }, { "Neck", "Cape1" } };
	const std::vector<ClothPlan> plans = PlanClothMeshes(ClothMode::OptIn, rig, geometryNames, skinBones, {});
	REQUIRE(plans.size() == 1);
	CHECK(plans[0].geometry == 1);
	CHECK(plans[0].mesh.shape == "Cape");
	CHECK(plans[0].mesh.bend == Approx(0.7f));
	CHECK(plans[0].mesh.stretchLimit == Approx(1.05f));
	CHECK(plans[0].mesh.thickness == Approx(0.8f));
	CHECK(plans[0].mesh.wind == Approx(2.5f));
	CHECK(plans[0].mesh.pinBones == std::vector<std::string>{ "Neck", "Shoulder" });
}

TEST_CASE("A pin on a simulated bone is ignored, and the fixed bones hold the cloth when no other is left", "[smpphysics][clothplan]")
{
	SmpRig rig;
	rig.bones.push_back(MakeBone("Neck", true));
	rig.bones.push_back(MakeBone("Cape1", false));
	RigClothMesh mesh = MakeXmlMesh();
	mesh.pinBones = { "cape1", "Shoulder" };
	rig.clothMeshes.push_back(mesh);
	mesh.shape = "Hood";
	mesh.pinBones = { "Cape1" };
	rig.clothMeshes.push_back(mesh);

	const std::vector<ClothPlan> plans = PlanClothMeshes(ClothMode::OptIn, rig, { "Cape", "Hood" }, { { "Neck", "Cape1" }, { "Neck", "Cape1" } }, {});
	REQUIRE(plans.size() == 2);
	CHECK(plans[0].mesh.pinBones == std::vector<std::string>{ "Shoulder" });
	CHECK(plans[1].mesh.pinBones == std::vector<std::string>{ "Neck" });
}

TEST_CASE("An override plans its geometry with default settings and derived pins", "[smpphysics][clothplan]")
{
	SmpRig rig;
	rig.bones.push_back(MakeBone("Neck", true));
	rig.bones.push_back(MakeBone("Cape1", false));
	rig.bones.push_back(MakeBone("Cape2", false));
	const std::vector<std::string> geometryNames{ "Cape" };
	const std::vector<std::vector<std::string>> skinBones{
		{ "Neck", "Cape1", "Skirt", "neck", "Cape2", "Skirt" }
	};
	const std::vector<ClothPlan> plans = PlanClothMeshes(ClothMode::OptIn, rig, geometryNames, skinBones, { "Cape" });
	REQUIRE(plans.size() == 1);
	CHECK(plans[0].geometry == 0);
	const RigClothMesh defaults;
	CHECK(plans[0].mesh.bend == Approx(defaults.bend));
	CHECK(plans[0].mesh.stretchLimit == Approx(defaults.stretchLimit));
	CHECK(plans[0].mesh.thickness == Approx(defaults.thickness));
	CHECK(plans[0].mesh.wind == Approx(defaults.wind));
	CHECK(plans[0].mesh.pinBones == std::vector<std::string>{ "Neck", "Skirt" });
}

TEST_CASE("Cloth name matching ignores ASCII case and surrounding spaces", "[smpphysics][clothplan]")
{
	SmpRig rig;
	rig.bones.push_back(MakeBone("Neck", true));
	RigClothMesh mesh;
	mesh.shape = "  CaPe \t";
	mesh.bend = 0.4f;
	mesh.pinBones = { "Neck" };
	rig.clothMeshes.push_back(mesh);

	const std::vector<ClothPlan> xmlPlans = PlanClothMeshes(ClothMode::OptIn, rig, { "  cape  " }, { { "Neck" } }, {});
	REQUIRE(xmlPlans.size() == 1);
	CHECK(xmlPlans[0].geometry == 0);
	CHECK(xmlPlans[0].mesh.bend == Approx(0.4f));

	const std::vector<ClothPlan> overridePlans = PlanClothMeshes(ClothMode::OptIn, rig, { "ROBE" }, { { "Neck" } }, { "  robe " });
	REQUIRE(overridePlans.size() == 1);
	CHECK(overridePlans[0].geometry == 0);
	CHECK(overridePlans[0].mesh.pinBones == std::vector<std::string>{ "Neck" });
}

TEST_CASE("A geometry named by both an XML entry and an override plans once from the XML entry", "[smpphysics][clothplan]")
{
	SmpRig rig;
	rig.bones.push_back(MakeBone("Neck", true));
	RigClothMesh mesh = MakeXmlMesh();
	rig.clothMeshes.push_back(mesh);
	mesh.shape = "CAPE";
	rig.clothMeshes.push_back(mesh);

	const std::vector<ClothPlan> plans = PlanClothMeshes(ClothMode::OptIn, rig, { "Cape" }, { { "Neck", "Cape1" } }, { "cape", "CAPE" });
	REQUIRE(plans.size() == 1);
	CHECK(plans[0].geometry == 0);
	CHECK(plans[0].mesh.shape == "Cape");
	CHECK(plans[0].mesh.bend == Approx(0.7f));
	CHECK(plans[0].mesh.pinBones == std::vector<std::string>{ "Neck", "Shoulder" });
}

TEST_CASE("Unknown geometry names plan nothing", "[smpphysics][clothplan]")
{
	SmpRig rig;
	rig.bones.push_back(MakeBone("Neck", true));
	rig.clothMeshes.push_back(MakeXmlMesh());
	const std::vector<ClothPlan> plans = PlanClothMeshes(ClothMode::OptIn, rig, { "Skirt", "Robe" }, { { "Neck" }, { "Neck" } }, { "Dress" });
	CHECK(plans.empty());
}

TEST_CASE("MakeClothFrameSettings applies the claim's gravity, damping, wind and body values", "[smpphysics][clothplan]")
{
	const SolverParams defaults;
	const ClothSettings still = MakeClothFrameSettings(defaults, {});
	CHECK(still.gravity.x == 0.0f);
	CHECK(still.gravity.y == 0.0f);
	CHECK(still.gravity.z == Approx(-defaults.gravity));
	CHECK(still.damping == Approx(kClothDamping));
	CHECK(still.substeps == kClothSubsteps);
	CHECK(still.iterations == kClothIterations);
	CHECK(still.wind.x == 0.0f);
	CHECK(still.wind.y == 0.0f);
	CHECK(still.wind.z == 0.0f);
	CHECK(still.windTime == 0.0f);
	CHECK(still.windFactor == Approx(1.0f));
	CHECK(still.area == 0.0f);
	CHECK(still.mass == 0.0f);

	ClothBodyParams body;
	body.linearDamping = 0.1f;
	body.gravityFactor = 0.4f;
	body.windFactor = 0.5f;
	body.mass = 0.25f;
	body.area = 12.0f;
	SolverParams params;
	params.wind = { 120.0f, -30.0f, 40.0f };
	params.windTime = 2.5f;
	params.windFactor = 0.6f;
	params.gravityScale = 0.5f;
	params.dampingScale = 2.0f;
	const ClothSettings scaled = MakeClothFrameSettings(params, body);
	CHECK(scaled.gravity.x == 0.0f);
	CHECK(scaled.gravity.y == 0.0f);
	CHECK(scaled.gravity.z == Approx(-defaults.gravity * 0.5f * 0.4f));
	CHECK(scaled.damping == Approx(0.2f));
	CHECK(scaled.wind.x == Approx(120.0f));
	CHECK(scaled.wind.y == Approx(-30.0f));
	CHECK(scaled.wind.z == Approx(40.0f));
	CHECK(scaled.windTime == Approx(2.5f));
	CHECK(scaled.windFactor == Approx(0.3f));
	CHECK(scaled.area == Approx(12.0f));
	CHECK(scaled.mass == Approx(0.25f));

	body.linearDamping = 5.0f;
	CHECK(MakeClothFrameSettings(defaults, body).damping == Approx(kClothMaxLinearDamping));
	body.linearDamping = -1.0f;
	CHECK(MakeClothFrameSettings(defaults, body).damping == 0.0f);
}

TEST_CASE("MakeClothFrameSettings clears wind for a non-finite wind, time or exposure", "[smpphysics][clothplan]")
{
	const float nan = std::numeric_limits<float>::quiet_NaN();
	const float inf = std::numeric_limits<float>::infinity();
	for (const Vec3& wind : { Vec3{ nan, 0.0f, 0.0f }, Vec3{ 0.0f, inf, 0.0f }, Vec3{ 0.0f, 0.0f, -inf } }) {
		SolverParams params;
		params.wind = wind;
		const ClothSettings settings = MakeClothFrameSettings(params, {});
		CHECK(settings.wind.x == 0.0f);
		CHECK(settings.wind.y == 0.0f);
		CHECK(settings.wind.z == 0.0f);
		CHECK(settings.windTime == 0.0f);
		CHECK(settings.windFactor == 0.0f);
	}
	for (const float bad : { nan, inf }) {
		SolverParams badTime;
		badTime.wind = { 100.0f, 0.0f, 0.0f };
		badTime.windTime = bad;
		const ClothSettings timeSettings = MakeClothFrameSettings(badTime, {});
		CHECK(timeSettings.wind.x == 0.0f);
		CHECK(timeSettings.windTime == 0.0f);

		SolverParams badFactor;
		badFactor.wind = { 100.0f, 0.0f, 0.0f };
		badFactor.windFactor = bad;
		const ClothSettings factorSettings = MakeClothFrameSettings(badFactor, {});
		CHECK(factorSettings.wind.x == 0.0f);
		CHECK(factorSettings.windFactor == 0.0f);
	}
}

TEST_CASE("MakeClothBodyParams averages the simulated bones the cloth skin uses", "[smpphysics][clothplan]")
{
	SmpRig rig;
	RigBone neck = MakeBone("Neck", true);
	neck.mass = 10.0f;
	neck.linearDamping = 0.9f;
	rig.bones.push_back(neck);
	RigBone cape1 = MakeBone("Cape1", false);
	cape1.mass = 2.0f;
	cape1.linearDamping = 0.1f;
	cape1.gravityFactor = 0.5f;
	cape1.windFactor = 0.4f;
	rig.bones.push_back(cape1);
	RigBone cape2 = MakeBone("Cape2", false);
	cape2.mass = 6.0f;
	cape2.linearDamping = 0.3f;
	cape2.gravityFactor = 1.5f;
	cape2.windFactor = 1.2f;
	rig.bones.push_back(cape2);
	RigBone other = MakeBone("Hair", false);
	other.mass = 100.0f;
	other.linearDamping = 0.9f;
	other.gravityFactor = 0.1f;
	other.windFactor = 3.0f;
	rig.bones.push_back(other);

	const ClothBodyParams matched = MakeClothBodyParams(rig, { "Neck", "Cape1", " cape1 ", "Cape2" }, 100.0f, 10);
	CHECK(matched.linearDamping == Approx(0.2f));
	CHECK(matched.gravityFactor == Approx(1.0f));
	CHECK(matched.windFactor == Approx(0.8f));
	CHECK(matched.mass == Approx(0.8f));
	CHECK(matched.area == Approx(10.0f));

	const ClothBodyParams fallback = MakeClothBodyParams(rig, { "Unknown" }, 100.0f, 10);
	CHECK(fallback.linearDamping == Approx((0.1f + 0.3f + 0.9f) / 3.0f));
	CHECK(fallback.gravityFactor == Approx((0.5f + 1.5f + 0.1f) / 3.0f));
	CHECK(fallback.windFactor == Approx((0.4f + 1.2f + 3.0f) / 3.0f));
	CHECK(fallback.mass == Approx(10.8f));
	CHECK(fallback.area == Approx(10.0f));
}

TEST_CASE("MakeClothBodyParams falls back to the default damping and mass without a usable simulated bone", "[smpphysics][clothplan]")
{
	SmpRig rig;
	rig.bones.push_back(MakeBone("Neck", true));
	const ClothBodyParams kinematicOnly = MakeClothBodyParams(rig, { "Neck" }, 32.0f, 4);
	CHECK(kinematicOnly.linearDamping == Approx(kClothDamping));
	CHECK(kinematicOnly.gravityFactor == Approx(1.0f));
	CHECK(kinematicOnly.windFactor == Approx(1.0f));
	CHECK(kinematicOnly.mass == Approx(kClothDefaultMass / 4.0f));
	CHECK(kinematicOnly.area == Approx(8.0f));

	RigBone weightless = MakeBone("Cape1", false);
	weightless.mass = 0.0f;
	weightless.linearDamping = 0.7f;
	weightless.windFactor = 0.2f;
	rig.bones.push_back(weightless);
	const ClothBodyParams noMass = MakeClothBodyParams(rig, { "Cape1" }, 32.0f, 4);
	CHECK(noMass.linearDamping == Approx(kClothDamping));
	CHECK(noMass.gravityFactor == Approx(1.0f));
	CHECK(noMass.windFactor == Approx(1.0f));
	CHECK(noMass.mass == Approx(kClothDefaultMass / 4.0f));
	CHECK(noMass.area == Approx(8.0f));

	const ClothBodyParams noParticles = MakeClothBodyParams(rig, { "Cape1" }, 32.0f, 0);
	CHECK(noParticles.mass == 0.0f);
	CHECK(noParticles.area == 0.0f);
}

TEST_CASE("A saved cloth mode setting names off, opt-in or all cloaks", "[smpphysics][clothplan]")
{
	CHECK(ClothModeFromSetting(0) == ClothMode::Off);
	CHECK(ClothModeFromSetting(1) == ClothMode::OptIn);
	CHECK(ClothModeFromSetting(2) == ClothMode::AllCloaks);
	CHECK(ClothModeFromSetting(7) == ClothMode::OptIn);
	CHECK(ClothModeFromSetting(-1) == ClothMode::OptIn);
}

TEST_CASE("All-cloaks mode plans a cloak claim's mesh skinned to a simulated and a fixed bone", "[smpphysics][clothplan]")
{
	SmpRig rig;
	rig.bones.push_back(MakeBone("Neck", true));
	rig.bones.push_back(MakeBone("Cape1", false));
	const std::vector<std::string> geometryNames{ "Hat", "Cape", "Loose" };
	const std::vector<std::vector<std::string>> skinBones{ { "Head" }, { "Neck", "Cape1" }, { "Cape1" } };

	const std::vector<ClothPlan> plans = PlanClothMeshes(ClothMode::AllCloaks, rig, geometryNames, skinBones, {}, true);
	REQUIRE(plans.size() == 1);
	CHECK(plans[0].geometry == 1);
	CHECK(plans[0].mesh.shape == "Cape");
	CHECK(plans[0].mesh.pinBones == std::vector<std::string>{ "Neck" });
}

TEST_CASE("All-cloaks mode leaves a claim that is not a cloak, and the other modes, to the opt-in rules", "[smpphysics][clothplan]")
{
	SmpRig rig;
	rig.bones.push_back(MakeBone("Neck", true));
	rig.bones.push_back(MakeBone("Cape1", false));
	const std::vector<std::string> geometryNames{ "Cape" };
	const std::vector<std::vector<std::string>> skinBones{ { "Neck", "Cape1" } };

	CHECK(PlanClothMeshes(ClothMode::AllCloaks, rig, geometryNames, skinBones, {}, false).empty());
	CHECK(PlanClothMeshes(ClothMode::OptIn, rig, geometryNames, skinBones, {}, true).empty());
	CHECK(PlanClothMeshes(ClothMode::Off, rig, geometryNames, skinBones, {}, true).empty());
}

TEST_CASE("A cloak runs vertex cloth when its file asks or every cloak does", "[smpphysics][clothplan]")
{
	SmpRig plain;
	plain.bones.push_back(MakeBone("Cape1", false));
	SmpRig asking = plain;
	asking.clothMeshes.push_back({ .shape = "Cape" });

	CHECK_FALSE(CloakRunsVertexCloth(ClothMode::OptIn, plain));
	CHECK(CloakRunsVertexCloth(ClothMode::OptIn, asking));
	CHECK(CloakRunsVertexCloth(ClothMode::AllCloaks, plain));
	CHECK_FALSE(CloakRunsVertexCloth(ClothMode::Off, asking));
}

TEST_CASE("All-cloaks mode keeps an XML entry's own settings", "[smpphysics][clothplan]")
{
	SmpRig rig;
	rig.bones.push_back(MakeBone("Neck", true));
	rig.bones.push_back(MakeBone("Cape1", false));
	rig.clothMeshes.push_back(MakeXmlMesh());
	const std::vector<ClothPlan> plans = PlanClothMeshes(ClothMode::AllCloaks, rig, { "Cape" }, { { "Neck", "Cape1" } }, {}, true);
	REQUIRE(plans.size() == 1);
	CHECK(plans[0].mesh.bend == Approx(0.7f));
	CHECK(plans[0].mesh.pinBones == std::vector<std::string>{ "Neck", "Shoulder" });
}

TEST_CASE("MakeClothBodyParams sums the joint limits down a strand into the swing", "[smpphysics][clothplan]")
{
	SmpRig rig;
	rig.bones.push_back(MakeBone("Neck", true));
	for (const char* name : { "Cape1", "Cape2", "Cape3" }) {
		RigBone bone = MakeBone(name, false);
		bone.mass = 1.0f;
		rig.bones.push_back(bone);
	}
	const auto joint = [](int a_child, int a_parent, float a_limit) {
		RigJoint value;
		value.child = a_child;
		value.parent = a_parent;
		value.angularLower = { -a_limit, -a_limit, -a_limit };
		value.angularUpper = { a_limit, a_limit, a_limit };
		return value;
	};
	rig.joints = { joint(1, 0, 0.0f), joint(2, 1, 0.2f), joint(3, 2, 0.1f) };
	CHECK(MakeClothBodyParams(rig, { "Cape1", "Cape2", "Cape3" }, 10.0f, 4).swing == Approx(0.3f));

	rig.joints[2].angularLower = { 1.0f, 1.0f, 1.0f };
	rig.joints[2].angularUpper = { 0.0f, 0.0f, 0.0f };
	CHECK(MakeClothBodyParams(rig, { "Cape1", "Cape2", "Cape3" }, 10.0f, 4).swing == Approx(0.2f + 3.14159265f));

	rig.joints.clear();
	CHECK(MakeClothBodyParams(rig, { "Cape1", "Cape2", "Cape3" }, 10.0f, 4).swing == Approx(kClothDefaultSwing));

	rig.joints = { joint(1, 0, 0.0f) };
	CHECK(MakeClothBodyParams(rig, { "Cape1" }, 10.0f, 4).swing == Approx(kClothMinSwing));
}

TEST_CASE("A long frame is solved in more substeps, so none is longer than at 60 frames a second", "[smpphysics][clothclaimplan]")
{
	CHECK(ClothSubsteps(1.0f / 144.0f) == kClothSubsteps);
	CHECK(ClothSubsteps(1.0f / 60.0f) == 4);
	CHECK(ClothSubsteps(1.0f / 30.0f) == 8);
	CHECK(ClothSubsteps(1.0f / 20.0f) == 12);
	CHECK(ClothSubsteps(1.0f) == kClothMaxSubsteps);
}
