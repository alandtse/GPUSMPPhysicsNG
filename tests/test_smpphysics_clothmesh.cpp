// Unit tests for the opt-in <cloth-mesh> element in the hdtSMP64 XML reader
// (src/smp/SmpRig.cpp). Pure string parsing; no game/D3D dependency.

#include "smp/SmpRig.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <string>
#include <string_view>
#include <utility>

using namespace SmpPhysics;
using Catch::Approx;

namespace
{
	constexpr std::string_view kHairRigXml = R"XML(<?xml version="1.0" encoding="utf-8"?>
<!-- trimmed hdtSMP64 hair rig: one kinematic head and a two-bone pendulum chain -->
<system xmlns="http://www.example.com/hdt" xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance" xsi:schemaLocation="hdt.xsd">
	<bone name="NPC Head [Head]">
		<mass>0</mass>
	</bone>
	<bone-default name="hair-default">
		<mass>0.01</mass>
		<inertia x="1" y="1" z="1"/>
		<angularDamping>0.85</angularDamping>
		<gravity-factor>0.75</gravity-factor>
	</bone-default>
	<bone name="Hair01" template="hair-default"/>
	<bone name="Hair02" template="hair-default"/>
	<generic-constraint-default name="hair-joint">
		<frameInB>
			<basis x="0" y="0" z="0" w="1"/>
			<origin x="0" y="0" z="4"/>
		</frameInB>
		<linearLowerLimit x="0" y="0" z="0"/>
		<linearUpperLimit x="0" y="0" z="0"/>
		<angularLowerLimit x="-0.6" y="-0.5" z="-0.4"/>
		<angularUpperLimit x="0.6" y="0.5" z="0.4"/>
		<angularStiffness x="3" y="4" z="5"/>
		<angularDamping x="0.1" y="0.2" z="0.3"/>
		<angularEquilibrium x="0.05" y="0" z="-0.05"/>
	</generic-constraint-default>
	<constraint-group>
		<generic-constraint bodyA="Hair01" bodyB="NPC Head [Head]" template="hair-joint"/>
		<generic-constraint bodyA="Hair02" bodyB="Hair01" template="hair-joint"/>
	</constraint-group>
</system>
)XML";

	std::string WrapSystem(std::string_view a_body)
	{
		std::string xml = "<?xml version=\"1.0\"?>\n<system xmlns=\"http://www.example.com/hdt\">\n";
		xml.append(a_body);
		xml.append("\n</system>\n");
		return xml;
	}

	std::string WithClothMesh(std::string_view a_xml, std::string_view a_cloth)
	{
		const std::size_t closing = a_xml.rfind("</system>");
		std::string result(a_xml.substr(0, closing));
		result.append(a_cloth);
		result.append(a_xml.substr(closing));
		return result;
	}

	bool SameRotations(const Quat& a_left, const Quat& a_right)
	{
		return a_left.w == Approx(a_right.w) && a_left.x == Approx(a_right.x) &&
		       a_left.y == Approx(a_right.y) && a_left.z == Approx(a_right.z);
	}

	bool SameVectors(const Vec3& a_left, const Vec3& a_right)
	{
		return a_left.x == Approx(a_right.x) && a_left.y == Approx(a_right.y) && a_left.z == Approx(a_right.z);
	}
}

TEST_CASE("A cloth-mesh with every attribute and two pins parses on its own", "[smpphysics][clothmesh]")
{
	const ParseResult result = ParseSmpXml(WrapSystem(R"XML(
		<cloth-mesh shape=" Banner1_Banner " density="half" bend="0.6" stretch-limit="1.1" thickness="0.25" wind="2.5">
			<pin bone="BP_FSMP_0_0"/>
			<pin bone=" BP_FSMP_0_1 "/>
		</cloth-mesh>
	)XML"));

	REQUIRE(result.status == ParseStatus::Ok);
	REQUIRE(result.rig.clothMeshes.size() == 1);
	const RigClothMesh& mesh = result.rig.clothMeshes[0];
	CHECK(mesh.shape == "Banner1_Banner");
	CHECK(mesh.density == ClothDensity::Half);
	CHECK(mesh.bend == Approx(0.6f));
	CHECK(mesh.stretchLimit == Approx(1.1f));
	CHECK(mesh.thickness == Approx(0.25f));
	CHECK(mesh.wind == Approx(2.5f));
	REQUIRE(mesh.pinBones.size() == 2);
	CHECK(mesh.pinBones[0] == "BP_FSMP_0_0");
	CHECK(mesh.pinBones[1] == "BP_FSMP_0_1");
	CHECK(result.warnings.empty());
}

TEST_CASE("A cloth-mesh with only shape and one pin takes the documented defaults", "[smpphysics][clothmesh]")
{
	const ParseResult result = ParseSmpXml(WrapSystem(R"XML(
		<cloth-mesh shape="Banner">
			<pin bone="Pin"/>
		</cloth-mesh>
	)XML"));

	REQUIRE(result.status == ParseStatus::Ok);
	REQUIRE(result.rig.clothMeshes.size() == 1);
	const RigClothMesh& mesh = result.rig.clothMeshes[0];
	CHECK(mesh.shape == "Banner");
	CHECK(mesh.density == ClothDensity::Full);
	CHECK(mesh.bend == Approx(0.95f));
	CHECK(mesh.stretchLimit == Approx(1.02f));
	CHECK(mesh.thickness == Approx(0.5f));
	CHECK(mesh.wind == Approx(1.0f));
	REQUIRE(mesh.pinBones.size() == 1);
	CHECK(mesh.pinBones[0] == "Pin");
	CHECK(result.warnings.empty());
}

TEST_CASE("A malformed cloth-mesh value is rejected with its attribute named", "[smpphysics][clothmesh]")
{
	struct BadCase
	{
		const char* name;
		std::string_view body;
		const char* expected;
	};
	const BadCase cases[] = {
		{ "missing shape", R"XML(<cloth-mesh><pin bone="Pin"/></cloth-mesh>)XML", "shape" },
		{ "blank shape", R"XML(<cloth-mesh shape="   "><pin bone="Pin"/></cloth-mesh>)XML", "shape" },
		{ "non-numeric bend", R"XML(<cloth-mesh shape="Banner" bend="stiff"><pin bone="Pin"/></cloth-mesh>)XML", "bend" },
		{ "negative bend", R"XML(<cloth-mesh shape="Banner" bend="-0.1"><pin bone="Pin"/></cloth-mesh>)XML", "bend" },
		{ "bend above one", R"XML(<cloth-mesh shape="Banner" bend="1.5"><pin bone="Pin"/></cloth-mesh>)XML", "bend" },
		{ "NaN bend", R"XML(<cloth-mesh shape="Banner" bend="nan"><pin bone="Pin"/></cloth-mesh>)XML", "bend" },
		{ "stretch-limit below one", R"XML(<cloth-mesh shape="Banner" stretch-limit="0.9"><pin bone="Pin"/></cloth-mesh>)XML", "stretch-limit" },
		{ "stretch-limit above ten", R"XML(<cloth-mesh shape="Banner" stretch-limit="10.5"><pin bone="Pin"/></cloth-mesh>)XML", "stretch-limit" },
		{ "non-numeric stretch-limit", R"XML(<cloth-mesh shape="Banner" stretch-limit="loose"><pin bone="Pin"/></cloth-mesh>)XML", "stretch-limit" },
		{ "infinite stretch-limit", R"XML(<cloth-mesh shape="Banner" stretch-limit="inf"><pin bone="Pin"/></cloth-mesh>)XML", "stretch-limit" },
		{ "zero thickness", R"XML(<cloth-mesh shape="Banner" thickness="0"><pin bone="Pin"/></cloth-mesh>)XML", "thickness" },
		{ "negative thickness", R"XML(<cloth-mesh shape="Banner" thickness="-0.5"><pin bone="Pin"/></cloth-mesh>)XML", "thickness" },
		{ "thickness above one hundred", R"XML(<cloth-mesh shape="Banner" thickness="100.5"><pin bone="Pin"/></cloth-mesh>)XML", "thickness" },
		{ "non-numeric thickness", R"XML(<cloth-mesh shape="Banner" thickness="thick"><pin bone="Pin"/></cloth-mesh>)XML", "thickness" },
		{ "negative wind", R"XML(<cloth-mesh shape="Banner" wind="-1"><pin bone="Pin"/></cloth-mesh>)XML", "wind" },
		{ "wind above one thousand", R"XML(<cloth-mesh shape="Banner" wind="1001"><pin bone="Pin"/></cloth-mesh>)XML", "wind" },
		{ "non-numeric wind", R"XML(<cloth-mesh shape="Banner" wind="gusty"><pin bone="Pin"/></cloth-mesh>)XML", "wind" },
		{ "unknown density", R"XML(<cloth-mesh shape="Banner" density="coarse"><pin bone="Pin"/></cloth-mesh>)XML", "density" },
		{ "pin without bone", R"XML(<cloth-mesh shape="Banner"><pin/></cloth-mesh>)XML", "bone" },
		{ "pin with blank bone", R"XML(<cloth-mesh shape="Banner"><pin bone="  "/></cloth-mesh>)XML", "bone" },
		{ "no pin", R"XML(<cloth-mesh shape="Banner"/>)XML", "pin" },
	};
	for (const BadCase& badCase : cases) {
		INFO(badCase.name);
		const ParseResult result = ParseSmpXml(WrapSystem(badCase.body));
		REQUIRE(result.status == ParseStatus::Malformed);
		CHECK(result.reason.find(badCase.expected) != std::string::npos);
	}
}

TEST_CASE("A duplicated attribute in cloth-mesh or pin is malformed and named", "[smpphysics][clothmesh]")
{
	const std::pair<std::string_view, const char*> cases[] = {
		{ R"XML(<cloth-mesh shape="Banner" shape="Other"><pin bone="Pin"/></cloth-mesh>)XML", "shape" },
		{ R"XML(<cloth-mesh shape="Banner" bend="0.2" bend="0.3"><pin bone="Pin"/></cloth-mesh>)XML", "bend" },
		{ R"XML(<cloth-mesh shape="Banner"><pin bone="Pin" bone="Other"/></cloth-mesh>)XML", "bone" },
		{ R"XML(<cloth-mesh shape="Banner"><pin bone="Pin" colour="red" colour="blue"/></cloth-mesh>)XML", "colour" },
	};
	for (const auto& [body, name] : cases) {
		INFO(name);
		const ParseResult result = ParseSmpXml(WrapSystem(body));
		REQUIRE(result.status == ParseStatus::Malformed);
		CHECK(result.reason.find("duplicate") != std::string::npos);
		CHECK(result.reason.find(name) != std::string::npos);
	}
}

TEST_CASE("A pin's unknown attributes and children warn and repeated pins are stored once", "[smpphysics][clothmesh]")
{
	const ParseResult result = ParseSmpXml(WrapSystem(R"XML(
		<cloth-mesh shape="Banner">
			<pin bone="PinA" colour="red"><tassel/></pin>
			<pin bone="PinA"/>
		</cloth-mesh>
	)XML"));

	REQUIRE(result.status == ParseStatus::Ok);
	REQUIRE(result.rig.clothMeshes.size() == 1);
	REQUIRE(result.rig.clothMeshes[0].pinBones.size() == 1);
	CHECK(result.rig.clothMeshes[0].pinBones[0] == "PinA");
	REQUIRE(result.warnings.size() == 2);
	CHECK(result.warnings[0].find("colour") != std::string::npos);
	CHECK(result.warnings[1].find("tassel") != std::string::npos);
}

TEST_CASE("A cloth-mesh inside a constraint-group is ignored with a warning", "[smpphysics][clothmesh]")
{
	const ParseResult result = ParseSmpXml(WrapSystem(R"XML(
		<constraint-group>
			<cloth-mesh shape="Banner"><pin bone="Pin"/></cloth-mesh>
		</constraint-group>
	)XML"));

	REQUIRE(result.status == ParseStatus::Ok);
	CHECK(result.rig.clothMeshes.empty());
	REQUIRE(result.warnings.size() == 1);
	CHECK(result.warnings[0].find("cloth-mesh") != std::string::npos);
}

TEST_CASE("A second cloth-mesh for the same shape is malformed", "[smpphysics][clothmesh]")
{
	const ParseResult result = ParseSmpXml(WrapSystem(R"XML(
		<cloth-mesh shape="Banner"><pin bone="PinA"/></cloth-mesh>
		<cloth-mesh shape="Banner"><pin bone="PinB"/></cloth-mesh>
	)XML"));

	REQUIRE(result.status == ParseStatus::Malformed);
	CHECK(result.reason == "duplicate cloth-mesh for shape 'Banner'");
}

TEST_CASE("An unknown cloth-mesh attribute or child warns but still parses", "[smpphysics][clothmesh]")
{
	const ParseResult result = ParseSmpXml(WrapSystem(R"XML(
		<cloth-mesh shape="Banner" colour="red">
			<pin bone="Pin"/>
			<tassel bone="Tassel"/>
		</cloth-mesh>
	)XML"));

	REQUIRE(result.status == ParseStatus::Ok);
	REQUIRE(result.rig.clothMeshes.size() == 1);
	REQUIRE(result.rig.clothMeshes[0].pinBones.size() == 1);
	CHECK(result.rig.clothMeshes[0].pinBones[0] == "Pin");
	REQUIRE(result.warnings.size() == 2);
	CHECK(result.warnings[0].find("colour") != std::string::npos);
	CHECK(result.warnings[1].find("tassel") != std::string::npos);
}

TEST_CASE("A cloth-mesh in a hair rig leaves the bones and joints unchanged", "[smpphysics][clothmesh]")
{
	const std::string withCloth = WithClothMesh(kHairRigXml, R"XML(
	<cloth-mesh shape="Banner" density="full" bend="0.4" stretch-limit="1.05" thickness="0.4" wind="1.5">
		<pin bone="BP_FSMP_0_0"/>
		<pin bone="BP_FSMP_0_1"/>
	</cloth-mesh>
)XML");
	const ParseResult plain = ParseSmpXml(kHairRigXml);
	const ParseResult mixed = ParseSmpXml(withCloth);

	REQUIRE(plain.status == ParseStatus::Ok);
	REQUIRE(mixed.status == ParseStatus::Ok);
	REQUIRE(mixed.rig.clothMeshes.size() == 1);
	CHECK(mixed.rig.clothMeshes[0].shape == "Banner");
	CHECK(mixed.warnings.empty());

	REQUIRE(mixed.rig.bones.size() == plain.rig.bones.size());
	for (std::size_t index = 0; index < plain.rig.bones.size(); ++index) {
		const RigBone& before = plain.rig.bones[index];
		const RigBone& after = mixed.rig.bones[index];
		CHECK(after.name == before.name);
		CHECK(after.kinematic == before.kinematic);
		CHECK(after.mass == Approx(before.mass));
		CHECK(SameVectors(after.inertia, before.inertia));
		CHECK(after.angularDamping == Approx(before.angularDamping));
		CHECK(after.linearDamping == Approx(before.linearDamping));
		CHECK(after.gravityFactor == Approx(before.gravityFactor));
		CHECK(after.windFactor == Approx(before.windFactor));
		CHECK(after.friction == Approx(before.friction));
		CHECK(after.marginMultiplier == Approx(before.marginMultiplier));
		CHECK(SameVectors(after.comTransform.translation, before.comTransform.translation));
		CHECK(SameRotations(after.comTransform.rotation, before.comTransform.rotation));
	}
	REQUIRE(mixed.rig.joints.size() == plain.rig.joints.size());
	for (std::size_t index = 0; index < plain.rig.joints.size(); ++index) {
		const RigJoint& before = plain.rig.joints[index];
		const RigJoint& after = mixed.rig.joints[index];
		CHECK(after.child == before.child);
		CHECK(after.parent == before.parent);
		CHECK(after.frameKind == before.frameKind);
		CHECK(SameVectors(after.frame.translation, before.frame.translation));
		CHECK(SameRotations(after.frame.rotation, before.frame.rotation));
		CHECK(SameVectors(after.linearLower, before.linearLower));
		CHECK(SameVectors(after.linearUpper, before.linearUpper));
		CHECK(SameVectors(after.angularLower, before.angularLower));
		CHECK(SameVectors(after.angularUpper, before.angularUpper));
		CHECK(SameVectors(after.angularStiffness, before.angularStiffness));
		CHECK(SameVectors(after.angularDamping, before.angularDamping));
		CHECK(SameVectors(after.angularEquilibrium, before.angularEquilibrium));
	}
	CHECK(mixed.rig.additionalJoints.size() == plain.rig.additionalJoints.size());
}
