// Unit tests for skinning a cloth mesh to the world and picking its pins (src/smp/ClothSkin.h).

#include "smp/ClothSkin.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cstdint>
#include <limits>
#include <string>
#include <utility>
#include <vector>

using namespace SmpPhysics;
using Catch::Approx;

namespace
{
	constexpr float kHalfPi = 1.57079632679f;

	void RequireVec(const Vec3& a_actual, const Vec3& a_expected, float a_margin = 1e-5f)
	{
		CHECK(a_actual.x == Approx(a_expected.x).margin(a_margin));
		CHECK(a_actual.y == Approx(a_expected.y).margin(a_margin));
		CHECK(a_actual.z == Approx(a_expected.z).margin(a_margin));
	}

	SkinnedVertex OneInfluence(const Vec3& a_position, int a_bone, float a_weight = 1.0f)
	{
		SkinnedVertex vertex;
		vertex.position = a_position;
		vertex.bone[0] = a_bone;
		vertex.weight[0] = a_weight;
		return vertex;
	}

	ClothSkin MakeGridSkin(std::uint32_t a_columns, std::uint32_t a_rows, float a_spacing)
	{
		ClothSkin skin;
		skin.bones.push_back({ "Neck", BindTransform{} });
		skin.bones.push_back({ "Cape1", BindTransform{} });
		skin.bones.push_back({ "Cape2", BindTransform{} });
		for (std::uint32_t row = 0; row < a_rows; ++row) {
			for (std::uint32_t column = 0; column < a_columns; ++column) {
				const Vec3 position{ static_cast<float>(column) * a_spacing, -static_cast<float>(row) * a_spacing, 0.0f };
				const int bone = row == 0 ? 0 : (row == 1 ? 1 : 2);
				skin.vertices.push_back(OneInfluence(position, bone));
			}
		}
		for (std::uint32_t row = 0; row + 1 < a_rows; ++row) {
			for (std::uint32_t column = 0; column + 1 < a_columns; ++column) {
				const std::uint32_t topLeft = row * a_columns + column;
				const std::uint32_t topRight = topLeft + 1;
				const std::uint32_t bottomLeft = topLeft + a_columns;
				const std::uint32_t bottomRight = bottomLeft + 1;
				skin.triangles.push_back({ topLeft, topRight, bottomLeft });
				skin.triangles.push_back({ topRight, bottomRight, bottomLeft });
			}
		}
		return skin;
	}
}

TEST_CASE("A bone hdtSMP renamed per armor is known by its rig name", "[smpphysics][clothskin]")
{
	CHECK(OriginalBoneName("hdtSSEPhysics_AutoRename_Armor_00000006 CB 01 1") == "CB 01 1");
	CHECK(OriginalBoneName("hdtSSEPhysics_AutoRename_Armor_00000006") == "hdtSSEPhysics_AutoRename_Armor_00000006");
	CHECK(OriginalBoneName("NPC Spine2 [Spn2]") == "NPC Spine2 [Spn2]");
	CHECK(OriginalBoneName("").empty());
}

TEST_CASE("A bone name tells whether hdtSMP renamed it for a physics file", "[smpphysics][clothskin]")
{
	CHECK(IsRenamedBoneName("hdtSSEPhysics_AutoRename_Head_00000001 BDOr_H_PSW66_B_21_00"));
	CHECK(IsRenamedBoneName("hdtSSEPhysics_AutoRename_"));
	CHECK_FALSE(IsRenamedBoneName("NPC Head [Head]"));
	CHECK_FALSE(IsRenamedBoneName(""));
}

TEST_CASE("One influence skins through its bind and bone world transforms", "[smpphysics][clothskin]")
{
	ClothSkin skin;
	skin.bones.push_back({ "Root", BindTransform{} });
	skin.vertices.push_back(OneInfluence({ 2.0f, 3.0f, 4.0f }, 0));

	Transform boneWorld;
	boneWorld.rotation = FromAxisAngle({ 0.0f, 0.0f, 1.0f }, kHalfPi);
	boneWorld.translation = { 10.0f, 20.0f, 30.0f };
	const std::vector<Vec3> posed = SkinClothVertices(skin, { boneWorld });
	REQUIRE(posed.size() == 1);
	RequireVec(posed[0], { 7.0f, 22.0f, 34.0f }, 1e-4f);

	BindTransform bind;
	bind.rotation[0][0] = 0.0f;
	bind.rotation[0][1] = -1.0f;
	bind.rotation[1][0] = 1.0f;
	bind.rotation[1][1] = 0.0f;
	bind.scale = 2.0f;
	bind.translation = { 1.0f, -2.0f, 3.0f };
	skin.bones[0].bind = bind;
	skin.vertices[0].position = { 2.0f, 3.0f, 4.0f };

	const Vec3 skinPoint{ 2.0f, 3.0f, 4.0f };
	const Vec3 rotated{ -skinPoint.y, skinPoint.x, skinPoint.z };
	const Vec3 expected{ 2.0f * rotated.x + 1.0f, 2.0f * rotated.y - 2.0f, 2.0f * rotated.z + 3.0f };
	const Transform identity;
	const std::vector<Vec3> bound = SkinClothVertices(skin, { identity });
	REQUIRE(bound.size() == 1);
	RequireVec(bound[0], expected);
}

TEST_CASE("A scaled bone scales the mesh it carries about its own origin", "[smpphysics][clothskin]")
{
	BindTransform bind;
	bind.scale = 2.0f;
	bind.translation = { 1.0f, -2.0f, 3.0f };
	ClothSkin skin;
	skin.bones.push_back({ "Root", ScaledBind(bind, 1.5f) });
	skin.vertices.push_back(OneInfluence({ 2.0f, 3.0f, 4.0f }, 0));

	Transform boneWorld;
	boneWorld.rotation = FromAxisAngle({ 0.0f, 0.0f, 1.0f }, kHalfPi);
	boneWorld.translation = { 10.0f, 20.0f, 30.0f };
	const std::vector<Vec3> posed = SkinClothVertices(skin, { boneWorld });
	REQUIRE(posed.size() == 1);
	RequireVec(posed[0], { 10.0f - 1.5f * 4.0f, 20.0f + 1.5f * 5.0f, 30.0f + 1.5f * 11.0f }, 1e-4f);
}

TEST_CASE("Multiple influences blend by normalized weight and invalid ones fall back", "[smpphysics][clothskin]")
{
	ClothSkin skin;
	skin.bones.push_back({ "First", BindTransform{} });
	ClothSkinBone second{ "Second", BindTransform{} };
	second.bind.translation = { 10.0f, 0.0f, 0.0f };
	skin.bones.push_back(second);

	SkinnedVertex blended;
	blended.bone[0] = 0;
	blended.weight[0] = 0.2f;
	blended.bone[1] = 1;
	blended.weight[1] = 0.2f;
	skin.vertices.push_back(blended);

	SkinnedVertex invalid;
	invalid.bone[0] = 0;
	invalid.weight[0] = 0.2f;
	invalid.bone[1] = -1;
	invalid.weight[1] = 10.0f;
	invalid.bone[2] = 5;
	invalid.weight[2] = 10.0f;
	invalid.bone[3] = 1;
	invalid.weight[3] = 0.2f;
	skin.vertices.push_back(invalid);

	SkinnedVertex none;
	none.position = { 1.0f, 2.0f, 3.0f };
	none.bone[0] = -1;
	none.weight[0] = 1.0f;
	none.bone[1] = 7;
	none.weight[1] = 1.0f;
	none.bone[2] = 0;
	none.weight[2] = 0.0f;
	skin.vertices.push_back(none);

	skin.vertices.push_back(OneInfluence({ 4.0f, 5.0f, 6.0f }, 1));

	const std::vector<Vec3> posed = SkinClothVertices(skin, { Transform{}, Transform{} });
	REQUIRE(posed.size() == 4);
	RequireVec(posed[0], { 5.0f, 0.0f, 0.0f });
	RequireVec(posed[1], { 5.0f, 0.0f, 0.0f });
	RequireVec(posed[2], { 1.0f, 2.0f, 3.0f });
	RequireVec(posed[3], { 14.0f, 5.0f, 6.0f });

	Transform nanWorld;
	nanWorld.translation = { std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f };
	const std::vector<Vec3> nonFinite = SkinClothVertices(skin, { Transform{}, nanWorld });
	REQUIRE(nonFinite.size() == 4);
	RequireVec(nonFinite[0], { 0.0f, 0.0f, 0.0f });
	RequireVec(nonFinite[1], { 0.0f, 0.0f, 0.0f });
	RequireVec(nonFinite[2], { 1.0f, 2.0f, 3.0f });
	RequireVec(nonFinite[3], { 4.0f, 5.0f, 6.0f });

	const std::vector<Vec3> shorter = SkinClothVertices(skin, { Transform{} });
	REQUIRE(shorter.size() == 4);
	RequireVec(shorter[0], { 0.0f, 0.0f, 0.0f });
	RequireVec(shorter[1], { 0.0f, 0.0f, 0.0f });
	RequireVec(shorter[2], { 1.0f, 2.0f, 3.0f });
	RequireVec(shorter[3], { 4.0f, 5.0f, 6.0f });
}

TEST_CASE("Pin weights share a vertex's normalized weight on matching pin bones", "[smpphysics][clothskin]")
{
	ClothSkin skin;
	skin.bones.push_back({ " Neck ", BindTransform{} });
	skin.bones.push_back({ "cape", BindTransform{} });
	skin.bones.push_back({ "Leg", BindTransform{} });

	SkinnedVertex half;
	half.bone[0] = 0;
	half.weight[0] = 0.5f;
	half.bone[1] = 1;
	half.weight[1] = 0.5f;
	skin.vertices.push_back(half);

	skin.vertices.push_back(OneInfluence({}, 1));

	SkinnedVertex invalid;
	invalid.bone[0] = -1;
	invalid.weight[0] = 1.0f;
	invalid.bone[1] = 3;
	invalid.weight[1] = 1.0f;
	skin.vertices.push_back(invalid);

	SkinnedVertex split;
	split.bone[0] = 0;
	split.weight[0] = 0.25f;
	split.bone[1] = 2;
	split.weight[1] = 0.75f;
	skin.vertices.push_back(split);

	const std::vector<float> neck = ClothPinWeights(skin, { "  nEcK  " });
	REQUIRE(neck.size() == 4);
	CHECK(neck[0] == Approx(0.5f));
	CHECK(neck[1] == Approx(0.0f));
	CHECK(neck[2] == Approx(0.0f));
	CHECK(neck[3] == Approx(0.25f));

	const std::vector<float> cape = ClothPinWeights(skin, { "CAPE" });
	REQUIRE(cape.size() == 4);
	CHECK(cape[0] == Approx(0.5f));
	CHECK(cape[1] == Approx(1.0f));
	CHECK(cape[2] == Approx(0.0f));
	CHECK(cape[3] == Approx(0.0f));

	const std::vector<float> leg = ClothPinWeights(skin, { " leg " });
	REQUIRE(leg.size() == 4);
	CHECK(leg[3] == Approx(0.75f));

	const std::vector<float> none = ClothPinWeights(skin, {});
	REQUIRE(none.size() == 4);
	for (const float weight : none)
		CHECK(weight == 0.0f);
}

TEST_CASE("A skinned grid makes a cloth source with its pin weights and posed positions", "[smpphysics][clothskin]")
{
	const ClothSkin skin = MakeGridSkin(4, 4, 0.5f);
	Transform neckWorld;
	neckWorld.translation = { 0.0f, 3.0f, 0.0f };
	Transform cape1World;
	cape1World.rotation = FromAxisAngle({ 0.0f, 0.0f, 1.0f }, kHalfPi);
	Transform cape2World;
	cape2World.translation = { -1.0f, 0.0f, 2.0f };
	const std::vector<Transform> boneWorld = { neckWorld, cape1World, cape2World };

	const ClothSourceMesh source = MakeClothSource(skin, boneWorld, { "neck" });
	REQUIRE(source.positions.size() == 16);
	REQUIRE(source.triangles.size() == 18);
	REQUIRE(source.triangles == skin.triangles);
	REQUIRE(source.pinWeight.size() == 16);
	REQUIRE(source.windFactor.empty());
	for (std::uint32_t row = 0; row < 4; ++row) {
		for (std::uint32_t column = 0; column < 4; ++column) {
			const std::size_t index = static_cast<std::size_t>(row) * 4 + column;
			const Vec3 position = skin.vertices[index].position;
			INFO("vertex " << index);
			CHECK(source.pinWeight[index] == (row == 0 ? 1.0f : 0.0f));
			Vec3 expected;
			if (row == 0)
				expected = { position.x, position.y + 3.0f, position.z };
			else if (row == 1)
				expected = { -position.y, position.x, position.z };
			else
				expected = { position.x - 1.0f, position.y, position.z + 2.0f };
			RequireVec(source.positions[index], expected, 1e-4f);
		}
	}
}

TEST_CASE("Pinned cloth targets follow their representative vertex as the neck moves", "[smpphysics][clothskin]")
{
	ClothSkin skin;
	skin.bones.push_back({ "Neck", BindTransform{} });
	skin.bones.push_back({ "Cape", BindTransform{} });
	for (std::uint32_t index = 0; index < 7; ++index)
		skin.vertices.push_back(OneInfluence({}, index < 4 ? 0 : 1));
	skin.vertices[0].position = { 0.0f, 0.0f, 0.0f };
	skin.vertices[1].position = { 1.0f, 0.0f, 0.0f };
	skin.vertices[2].position = { 1.0f, 0.0f, 0.0f };
	skin.vertices[3].position = { 2.0f, 0.0f, 0.0f };
	skin.vertices[4].position = { 0.0f, -1.0f, 0.0f };
	skin.vertices[5].position = { 1.0f, -1.0f, 0.0f };
	skin.vertices[6].position = { 2.0f, -1.0f, 0.0f };
	skin.triangles = { { 0, 1, 4 }, { 1, 5, 4 }, { 2, 3, 5 }, { 3, 6, 5 } };

	std::vector<Transform> boneWorld(2);
	boneWorld[0].translation = { 0.0f, 2.0f, 0.0f };
	const std::vector<std::string> pinBones = { "Neck" };
	const std::vector<float> pinWeights = ClothPinWeights(skin, pinBones);
	const ClothSourceMesh source = MakeClothSource(skin, boneWorld, pinBones);
	ClothBuildSettings settings;
	const ClothBuild build = BuildClothSolverMesh(source, settings);
	REQUIRE(build.ok);
	REQUIRE(build.vertexToParticle == std::vector<std::uint32_t>{ 0, 1, 1, 2, 3, 4, 5 });
	REQUIRE(build.mesh.particles.size() == 6);
	for (std::size_t particle = 0; particle < 6; ++particle)
		CHECK((build.mesh.particles[particle].inverseMass == 0.0f) == (particle < 3));

	const std::vector<ClothPinBinding> bindings = ClothPinBindings(build, pinWeights, settings.pinThreshold);
	REQUIRE(bindings.size() == 3);
	CHECK(bindings[1].particle == 1);
	CHECK(bindings[1].vertex == 1);

	const std::vector<std::pair<std::uint32_t, Vec3>> targets = ClothPinTargets(bindings, skin, boneWorld);
	REQUIRE(targets.size() == 3);
	for (std::size_t index = 0; index < targets.size(); ++index) {
		const std::uint32_t particle = targets[index].first;
		INFO("target " << index << " particle " << particle);
		CHECK(particle == index);
		REQUIRE(particle < build.mesh.particles.size());
		CHECK(build.mesh.particles[particle].inverseMass == 0.0f);
		std::size_t representative = build.vertexToParticle.size();
		for (std::size_t vertex = 0; vertex < build.vertexToParticle.size(); ++vertex) {
			if (build.vertexToParticle[vertex] == particle && pinWeights[vertex] >= settings.pinThreshold) {
				representative = vertex;
				break;
			}
		}
		REQUIRE(representative < skin.vertices.size());
		RequireVec(targets[index].second, boneWorld[0].TransformPoint(skin.vertices[representative].position));
	}
	RequireVec(targets[1].second, { 1.0f, 2.0f, 0.0f });

	boneWorld[0].translation = { 5.0f, 2.0f, -1.0f };
	boneWorld[0].rotation = FromAxisAngle({ 1.0f, 0.0f, 0.0f }, kHalfPi);
	const std::vector<std::pair<std::uint32_t, Vec3>> moved = ClothPinTargets(bindings, skin, boneWorld);
	REQUIRE(moved.size() == 3);
	for (std::size_t index = 0; index < moved.size(); ++index) {
		const std::uint32_t particle = moved[index].first;
		INFO("moved target " << index << " particle " << particle);
		CHECK(particle == index);
		REQUIRE(particle < build.mesh.particles.size());
		CHECK(build.mesh.particles[particle].inverseMass == 0.0f);
		std::size_t representative = build.vertexToParticle.size();
		for (std::size_t vertex = 0; vertex < build.vertexToParticle.size(); ++vertex) {
			if (build.vertexToParticle[vertex] == particle && pinWeights[vertex] >= settings.pinThreshold) {
				representative = vertex;
				break;
			}
		}
		REQUIRE(representative < skin.vertices.size());
		RequireVec(moved[index].second, boneWorld[0].TransformPoint(skin.vertices[representative].position), 1e-4f);
		CHECK(Length(moved[index].second - targets[index].second) > 0.5f);
	}
}

TEST_CASE("ClothSkinArea sums the mesh's triangle areas and skips bad triangles", "[smpphysics][clothskin]")
{
	ClothSkin skin = MakeGridSkin(3, 4, 2.0f);
	CHECK(ClothSkinArea(skin) == Approx(24.0f));
	skin.triangles.push_back({ 0, 0, 1 });
	skin.triangles.push_back({ 0, 1, 99 });
	CHECK(ClothSkinArea(skin) == Approx(24.0f));
}

TEST_CASE("Cloth triangle indices convert to triples and drop a partial triple", "[smpphysics][clothskin]")
{
	const std::vector<std::array<std::uint32_t, 3>> triangles = ClothTrianglesFromIndices({ 0, 40000, 65535, 1, 2, 3, 7, 8 });
	REQUIRE(triangles.size() == 2);
	REQUIRE(triangles[0] == std::array<std::uint32_t, 3>{ 0, 40000, 65535 });
	REQUIRE(triangles[1] == std::array<std::uint32_t, 3>{ 1, 2, 3 });
	CHECK(ClothTrianglesFromIndices({}).empty());
	CHECK(ClothTrianglesFromIndices({ 1, 2 }).empty());
}

TEST_CASE("Each cloth particle names the first vertex welded into it", "[smpphysics][clothskin]")
{
	ClothBuild build;
	build.mesh.particles.resize(3);
	build.vertexToParticle = { 1, 0, 1, 0, 7 };
	CHECK(ClothParticleVertices(build) == std::vector<std::uint32_t>{ 1, 0, kNoPinVertex });
}

TEST_CASE("ClothSideFlipped flags cloth hanging opposite its skinned mesh and ignores twists and short offsets", "[smpphysics][clothskin]")
{
	const Vec3 behind{ -12, 0, -30 };
	CHECK_FALSE(ClothSideFlipped(behind, behind));
	CHECK(ClothSideFlipped({ 12, 0, -30 }, behind));
	CHECK(ClothSideFlipped({ 10, 6, 0 }, behind));
	CHECK_FALSE(ClothSideFlipped({ 0, 12, 0 }, behind));
	CHECK_FALSE(ClothSideFlipped({ -6, 10, 0 }, behind));
	CHECK_FALSE(ClothSideFlipped({ 2, 0, 0 }, behind));
	CHECK_FALSE(ClothSideFlipped({ 12, 0, 0 }, { -2, 0, 0 }));
	CHECK_FALSE(ClothSideFlipped({ 0, 0, 50 }, behind));
}

TEST_CASE("ClothRideLift carries a grounded step and ignores a jump", "[smpphysics][clothskin]")
{
	CHECK(ClothRideLift(10.0f, 30.0f, true) == 20.0f);
	CHECK(ClothRideLift(30.0f, 10.0f, true) == -20.0f);
	CHECK(ClothRideLift(10.0f, 30.0f, false) == 0.0f);
	CHECK(ClothRideLift(std::numeric_limits<float>::quiet_NaN(), 30.0f, true) == 0.0f);
}

TEST_CASE("ClothSwingBindings binds each tethered free particle with its tether length times the swing", "[smpphysics][clothskin]")
{
	ClothBuild build;
	build.ok = true;
	build.mesh.particles.resize(3);
	build.mesh.particles[0].inverseMass = 0.0f;
	build.mesh.particles[1].inverseMass = 1.0f;
	build.mesh.particles[2].inverseMass = 1.0f;
	build.mesh.tethers = { { 1, 0, 10.0f }, { 2, 0, 20.0f }, { 2, 1, 8.0f } };
	build.vertexToParticle = { 0, 1, 1, 2 };

	const std::vector<ClothSwingBinding> bindings = ClothSwingBindings(build, 0.5f);
	REQUIRE(bindings.size() == 2);
	CHECK(bindings[0].particle == 1);
	CHECK(bindings[0].vertex == 1);
	CHECK(bindings[0].radius == Approx(5.0f));
	CHECK(bindings[1].particle == 2);
	CHECK(bindings[1].vertex == 3);
	CHECK(bindings[1].radius == Approx(4.0f));
	CHECK(ClothSwingBindings(build, 0.0f).empty());
}

TEST_CASE("Cloth facing follows the bones that carry the pins", "[smpphysics][clothskin]")
{
	constexpr float height = 100.0f;
	ClothSkin skin;
	BindTransform spine;
	spine.rotation[0][0] = 0.0f;
	spine.rotation[0][1] = 1.0f;
	spine.rotation[1][0] = -1.0f;
	spine.rotation[1][1] = 0.0f;
	spine.translation = { 0.0f, 0.0f, -height };
	skin.bones.push_back({ "Spine", spine });
	skin.bones.push_back({ "Cape", BindTransform{} });
	skin.vertices = { OneInfluence({ -5.0f, -10.0f, height }, 0), OneInfluence({ 5.0f, -10.0f, height }, 0), OneInfluence({ -5.0f, -14.0f, 50.0f }, 1), OneInfluence({ 5.0f, -14.0f, 50.0f }, 1) };
	ClothBuild build;
	build.vertexToParticle = { 0, 1, 2, 3 };
	build.mesh.particles.resize(4);
	build.mesh.particles[2].inverseMass = 1.0f;
	build.mesh.particles[3].inverseMass = 1.0f;
	const std::vector<ClothPinBinding> pins{ { 0, 0 }, { 1, 1 } };

	const ClothFacingBinding binding = BindClothFacing(build, skin, pins);
	REQUIRE(binding.bones.size() == 1);
	RequireVec(binding.spine, { 0.0f, 0.0f, height });
	RequireVec(binding.rest, { 0.0f, -1.0f, 0.0f });

	const Quat rest = FromAxisAngle({ 0.0f, 0.0f, 1.0f }, kHalfPi);
	const Vec3 place{ 300.0f, 200.0f, 150.0f };
	SECTION("in the rest pose the cloth hangs straight behind")
	{
		const ClothFacing facing = PoseClothFacing(binding, skin, { { rest, place }, {} });
		RequireVec(facing.spine, place, 1e-3f);
		RequireVec(facing.rest, { 0.0f, -1.0f, 0.0f }, 1e-4f);
	}
	SECTION("turning the wearer turns it")
	{
		const ClothFacing facing = PoseClothFacing(binding, skin, { { FromAxisAngle({ 0.0f, 0.0f, 1.0f }, kHalfPi) * rest, place }, {} });
		RequireVec(facing.rest, { 1.0f, 0.0f, 0.0f }, 1e-4f);
	}
	SECTION("leaning keeps it level")
	{
		const ClothFacing facing = PoseClothFacing(binding, skin, { { FromAxisAngle({ 1.0f, 0.0f, 0.0f }, 0.5f) * rest, place }, {} });
		RequireVec(facing.rest, { 0.0f, -1.0f, 0.0f }, 1e-4f);
	}
	SECTION("a wearer lying down has none")
	{
		const ClothFacing facing = PoseClothFacing(binding, skin, { { FromAxisAngle({ 1.0f, 0.0f, 0.0f }, kHalfPi) * rest, place }, {} });
		CHECK(Length(facing.rest) == 0.0f);
	}
	SECTION("cloth that wraps the wearer has none")
	{
		skin.vertices[2].position.y = 14.0f;
		const ClothFacingBinding wrapped = BindClothFacing(build, skin, pins);
		CHECK(wrapped.bones.empty());
		CHECK(Length(PoseClothFacing(wrapped, skin, { { rest, place }, {} }).rest) == 0.0f);
	}
}
