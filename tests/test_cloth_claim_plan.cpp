// Unit tests for planning vertex-cloth meshes of a claim and its frame settings (src/smp/ClothClaimPlan.h).

#include "smp/ClothClaimPlan.h"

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
		mesh.density = ClothDensity::Half;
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
	CHECK(plans[0].mesh.density == ClothDensity::Half);
	CHECK(plans[0].mesh.bend == Approx(0.7f));
	CHECK(plans[0].mesh.stretchLimit == Approx(1.05f));
	CHECK(plans[0].mesh.thickness == Approx(0.8f));
	CHECK(plans[0].mesh.wind == Approx(2.5f));
	CHECK(plans[0].mesh.pinBones == std::vector<std::string>{ "Neck", "Shoulder" });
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
	CHECK(plans[0].mesh.density == defaults.density);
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

TEST_CASE("MakeClothFrameSettings scales wind and caps its acceleration", "[smpphysics][clothplan]")
{
	const RigClothMesh defaults;
	const ClothSettings still = MakeClothFrameSettings({}, defaults);
	CHECK(still.gravity.x == 0.0f);
	CHECK(still.gravity.y == 0.0f);
	CHECK(still.gravity.z == Approx(-kClothGravity));
	CHECK(still.damping == Approx(kClothDamping));
	CHECK(still.substeps == kClothSubsteps);
	CHECK(still.iterations == kClothIterations);
	CHECK(still.wind.x == 0.0f);
	CHECK(still.wind.y == 0.0f);
	CHECK(still.wind.z == 0.0f);

	const ClothSettings light = MakeClothFrameSettings({ 100.0f, 0.0f, 0.0f }, defaults);
	CHECK(light.wind.x == Approx(100.0f * kClothWindGain));
	CHECK(light.wind.y == Approx(0.0f));
	CHECK(light.wind.z == Approx(0.0f));

	RigClothMesh strong = defaults;
	strong.wind = 2.0f;
	const ClothSettings scaled = MakeClothFrameSettings({ 100.0f, 0.0f, 0.0f }, strong);
	CHECK(scaled.wind.x == Approx(200.0f));

	const ClothSettings capped = MakeClothFrameSettings({ 300.0f, 400.0f, 0.0f }, defaults);
	CHECK(Length(capped.wind) == Approx(kClothWindMaxAcceleration));
	CHECK(capped.wind.x == Approx(240.0f));
	CHECK(capped.wind.y == Approx(320.0f));
	CHECK(capped.wind.z == Approx(0.0f));

	RigClothMesh huge = defaults;
	huge.wind = 1000.0f;
	const ClothSettings cappedScaled = MakeClothFrameSettings({ 1.0f, 0.0f, 0.0f }, huge);
	CHECK(Length(cappedScaled.wind) == Approx(kClothWindMaxAcceleration));
	CHECK(cappedScaled.wind.x == Approx(kClothWindMaxAcceleration));
}

TEST_CASE("MakeClothFrameSettings gives zero wind for a non-finite wind", "[smpphysics][clothplan]")
{
	const RigClothMesh defaults;
	const float nan = std::numeric_limits<float>::quiet_NaN();
	const float inf = std::numeric_limits<float>::infinity();
	for (const Vec3& wind : { Vec3{ nan, 0.0f, 0.0f }, Vec3{ 0.0f, inf, 0.0f }, Vec3{ 0.0f, 0.0f, -inf } }) {
		const ClothSettings settings = MakeClothFrameSettings(wind, defaults);
		CHECK(settings.wind.x == 0.0f);
		CHECK(settings.wind.y == 0.0f);
		CHECK(settings.wind.z == 0.0f);
	}

	RigClothMesh badWind = defaults;
	badWind.wind = nan;
	const ClothSettings settings = MakeClothFrameSettings({ 100.0f, 0.0f, 0.0f }, badWind);
	CHECK(settings.wind.x == 0.0f);
	CHECK(settings.wind.y == 0.0f);
	CHECK(settings.wind.z == 0.0f);

	RigClothMesh hugeWind = defaults;
	hugeWind.wind = std::numeric_limits<float>::max();
	const ClothSettings overflow = MakeClothFrameSettings({ std::numeric_limits<float>::max(), 0.0f, 0.0f }, hugeWind);
	CHECK(overflow.wind.x == 0.0f);
	CHECK(overflow.wind.y == 0.0f);
	CHECK(overflow.wind.z == 0.0f);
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
