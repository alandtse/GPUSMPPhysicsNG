// Unit tests for the claim-time cape drape (src/smp/RestRetarget.cpp) and the grid query it uses.

#include "smp/RestRetarget.h"
#include "smp/SolverCommon.h"
#include "smp/TriangleGrid.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <string_view>
#include <vector>

using namespace SmpPhysics;
using Catch::Approx;

namespace
{
	/** @brief Head at the top, two 20 unit bones, joints limited to a fifth of a radian like a real hair rig. */
	constexpr std::string_view kChainXml = R"XML(
<system>
	<bone name="Head"><mass>0</mass></bone>
	<bone-default name="hair">
		<mass>0.1</mass>
		<inertia x="16" y="16" z="16"/>
	</bone-default>
	<bone name="Hair01" template="hair"/>
	<bone name="Hair02" template="hair"/>
	<generic-constraint-default name="hair-joint">
		<frameInB>
			<basis x="0" y="0" z="0" w="1"/>
			<origin x="0" y="0" z="0"/>
		</frameInB>
		<linearLowerLimit x="0" y="0" z="0"/>
		<linearUpperLimit x="0" y="0" z="0"/>
		<angularLowerLimit x="-0.02" y="-0.2" z="-0.2"/>
		<angularUpperLimit x="0.02" y="0.2" z="0.2"/>
		<angularStiffness x="44440" y="44440" z="44440"/>
	</generic-constraint-default>
	<constraint-group>
		<generic-constraint bodyA="Hair01" bodyB="Head" template="hair-joint"/>
		<generic-constraint bodyA="Hair02" bodyB="Hair01" template="hair-joint"/>
	</constraint-group>
</system>)XML";

	constexpr RetargetLoad kNoGravity{ 0.0f, 1.0f };
	const RetargetLoad kGravity{ SolverParams{}.gravity, 1.0f };
	constexpr float kBone = 20.0f;
	constexpr float kTilt = 0.3f;  ///< the tilted fixture leans each bone this far outward from vertical, in radians

	struct Fixture
	{
		SmpRig rig;
		std::vector<Transform> rest;
		std::vector<std::vector<BoneSphere>> spheres;
	};

	/**
	 * @brief A chain hanging from the head a unit off the body axis along +X, so a wall beside it has a side; a swing in X
	 *        is a turn about the joints' wide Y axis. With a_tilt each bone leans outward instead of hanging straight.
	 */
	Fixture MakeFixture(float a_tilt = 0.0f, bool a_capSprings = false, float a_bone = kBone)
	{
		Fixture fixture;
		const ParseResult result = ParseSmpXml(kChainXml);
		REQUIRE(result.status == ParseStatus::Ok);
		fixture.rig = result.rig;
		if (a_capSprings)
			ApplySpringLimits(fixture.rig, 1.0f / 60.0f);
		const Vec3 step{ a_bone * std::sin(a_tilt), 0.0f, -a_bone * std::cos(a_tilt) };
		const Vec3 head{ 1.0f, 0.0f, 100.0f };
		fixture.rest = { { Quat{}, head }, { Quat{}, head + step }, { Quat{}, head + step + step } };
		fixture.spheres.resize(3);
		fixture.spheres[1].push_back({ Vec3{}, 0.01f });
		fixture.spheres[2].push_back({ Vec3{}, 0.01f });
		return fixture;
	}

	SkinnedVertex Vertex(const Vec3& a_position)
	{
		SkinnedVertex vertex;
		vertex.position = a_position;
		vertex.bone[0] = 0;
		vertex.weight[0] = 1.0f;
		return vertex;
	}

	/** @brief A vertical wall at x = a_x facing +X, a worn plate standing beside the chain, with the body axis at x = 0. */
	SkinnedSurface MakeWall(float a_x)
	{
		SkinnedSurface surface;
		surface.name = "plate";
		for (const Vec3& corner : { Vec3{ a_x, -10.0f, 40.0f }, Vec3{ a_x, 10.0f, 40.0f }, Vec3{ a_x, 10.0f, 110.0f }, Vec3{ a_x, -10.0f, 110.0f } })
			surface.vertices.push_back(Vertex(corner));
		surface.indices = { 0, 1, 2, 0, 2, 3 };
		surface.skinToBone = { Transform{} };
		surface.boneDriver = { 0 };
		surface.contactPenetration = 0.4f;
		surface.deepPush = false;
		return surface;
	}

	const std::vector<Transform> kDrivers = { Transform{} };
	const Vec3 kAxis{ 0.0f, 0.0f, 100.0f };
}

TEST_CASE("A point is inside a shell when the ray out from the body axis exits it through an outward face", "[SmpPhysics]")
{
	std::vector<Vec3> positions;
	std::vector<std::uint32_t> indices;
	// Two outward walls (normal +X, away from the axis at x = 0) at x = 30 and x = 33, and a lining at x = 36 facing back toward the axis.
	const auto addSheet = [&](float a_x, bool a_outward) {
		const std::uint32_t base = static_cast<std::uint32_t>(positions.size());
		positions.insert(positions.end(), { { a_x, -5.0f, 0.0f }, { a_x, 5.0f, 0.0f }, { a_x, 5.0f, 10.0f }, { a_x, -5.0f, 10.0f } });
		if (a_outward)
			indices.insert(indices.end(), { base, base + 1, base + 2, base, base + 2, base + 3 });
		else
			indices.insert(indices.end(), { base, base + 2, base + 1, base, base + 3, base + 2 });
	};
	addSheet(30.0f, true);
	addSheet(33.0f, true);
	addSheet(36.0f, false);
	TriangleGrid grid;
	grid.Build(positions, indices, 3.0f);

	Vec3 normal{};
	REQUIRE(grid.RadialDepthInside({ 28.0f, 0.0f, 5.0f }, 10.0f, 0.4f, Vec3{}, &normal) == Approx(-2.0f));
	REQUIRE(normal.x == Approx(1.0f));
	REQUIRE(grid.RadialDepthInside({ 32.0f, 0.0f, 5.0f }, 10.0f, 0.4f, Vec3{}) == Approx(-1.0f));
	// Between the second wall and the lining the ray meets the lining first, the far plate across an air gap: not inside.
	REQUIRE_FALSE(std::isfinite(grid.RadialDepthInside({ 35.0f, 0.0f, 5.0f }, 10.0f, 0.4f, Vec3{})));
	// Just inside the first wall, within its allowance, the ray goes on and exits the second: that depth is reported.
	REQUIRE(grid.RadialDepthInside({ 29.8f, 0.0f, 5.0f }, 10.0f, 0.4f, Vec3{}) == Approx(-3.2f));
	// Within the allowance of the only exit, beside the sheets, and with the axis on the far side: none of these count.
	REQUIRE_FALSE(std::isfinite(grid.RadialDepthInside({ 32.8f, 0.0f, 5.0f }, 10.0f, 0.4f, Vec3{})));
	REQUIRE_FALSE(std::isfinite(grid.RadialDepthInside({ 28.0f, 20.0f, 5.0f }, 10.0f, 0.4f, Vec3{})));
	REQUIRE_FALSE(std::isfinite(grid.RadialDepthInside({ 28.0f, 0.0f, 5.0f }, 10.0f, 0.4f, Vec3{ 29.0f, 0.0f, 0.0f })));

	// A ledge over a point never lies on the horizontal ray: the same quad laid flat, with the point beneath it. With a
	// wall under its outer edge the point is measured against that wall, as hair fallen through a shoulder plate is.
	std::vector<Vec3> flat = { { -5.0f, -5.0f, 10.0f }, { 5.0f, -5.0f, 10.0f }, { 5.0f, 5.0f, 10.0f }, { -5.0f, 5.0f, 10.0f } };
	TriangleGrid ledge;
	ledge.Build(flat, { 0, 1, 2, 0, 2, 3 }, 3.0f);
	REQUIRE_FALSE(std::isfinite(ledge.RadialDepthInside({ 1.0f, 1.0f, 5.0f }, 10.0f, 0.4f, Vec3{})));
	flat.insert(flat.end(), { { 5.0f, -5.0f, 0.0f }, { 5.0f, 5.0f, 0.0f } });
	TriangleGrid shelf;
	shelf.Build(flat, { 0, 1, 2, 0, 2, 3, 4, 5, 2, 4, 2, 1 }, 3.0f);
	REQUIRE(shelf.RadialDepthInside({ 1.0f, 0.0f, 5.0f }, 10.0f, 0.4f, Vec3{}) == Approx(-4.0f));
}

TEST_CASE("Gravity sags a leaning chain toward the vertical as far as the capped springs and limits allow", "[SmpPhysics]")
{
	const Fixture fixture = MakeFixture(kTilt, true);
	const std::vector<Transform> still = PredictGravitySag(fixture.rig, fixture.rest, fixture.spheres, {}, kDrivers, kAxis, kNoGravity);
	for (std::size_t bone = 0; bone < 3; ++bone)
		REQUIRE(Length(still[bone].translation - fixture.rest[bone].translation) < 1e-3f);

	// Each joint settles where its capped spring balances the gravity torque of its own bone's lean: k * sag = m g L sin(lean - sag).
	const std::vector<Transform> sagged = PredictGravitySag(fixture.rig, fixture.rest, fixture.spheres, {}, kDrivers, kAxis, kGravity);
	const float stiffness = fixture.rig.joints[0].angularStiffness.y;
	REQUIRE(stiffness < 44440.0f);
	const auto settledLeanOf = [&](std::size_t a_bone) {
		const Vec3 settledLean = sagged[a_bone].translation - sagged[a_bone - 1].translation;
		REQUIRE(Length(settledLean) == Approx(kBone).margin(1e-3f));
		return std::atan2(settledLean.x, -settledLean.z);
	};
	const float weight = kGravity.gravity * fixture.rig.bones[1].mass * fixture.rig.bones[1].gravityFactor;
	const float firstLean = settledLeanOf(1);
	REQUIRE(firstLean < kTilt);
	REQUIRE(firstLean > 0.0f);
	REQUIRE(stiffness * (kTilt - firstLean) == Approx(weight * kBone * std::sin(firstLean)).epsilon(1e-2f));
	// The second bone leans by its parent's settled lean less its own sag, which balances its own weight the same way
	// against its own cap, lower because both bodies of that joint have inertia.
	const float secondStiffness = fixture.rig.joints[1].angularStiffness.y;
	REQUIRE(secondStiffness < stiffness);
	const float secondLean = settledLeanOf(2);
	REQUIRE(secondLean < firstLean);
	REQUIRE(secondStiffness * (firstLean - secondLean) == Approx(weight * kBone * std::sin(secondLean)).epsilon(1e-2f));
}

TEST_CASE("A bone sags only as far as the body under it lets it", "[SmpPhysics]")
{
	const Fixture fixture = MakeFixture(kTilt, true);
	const float free = PredictGravitySag(fixture.rig, fixture.rest, fixture.spheres, {}, kDrivers, kAxis, kGravity)[1].translation.x;
	// The body's skin stands between the authored lean and where the bone would sag to, so the bone comes to rest on it.
	SkinnedSurface body = MakeWall(6.0f);
	body.deepPush = true;
	REQUIRE(free < 6.0f);
	const std::vector<Transform> resting = PredictGravitySag(fixture.rig, fixture.rest, fixture.spheres, { body }, kDrivers, kAxis, kGravity);
	REQUIRE(resting[1].translation.x >= 6.0f - 0.05f);
	REQUIRE(resting[1].translation.x < fixture.rest[1].translation.x);
	// The skin of a worn body mesh supports the hair the same way, and a plate that does not reach deep behind its faces does not.
	SkinnedSurface skin = MakeWall(6.0f);
	skin.deepPush = false;
	skin.skin = true;
	REQUIRE(PredictGravitySag(fixture.rig, fixture.rest, fixture.spheres, { skin }, kDrivers, kAxis, kGravity)[1].translation.x >= 6.0f - 0.05f);
	SkinnedSurface plate = MakeWall(6.0f);
	plate.deepPush = false;
	REQUIRE(PredictGravitySag(fixture.rig, fixture.rest, fixture.spheres, { plate }, kDrivers, kAxis, kGravity)[1].translation.x == Approx(free));
}

TEST_CASE("A cape draped onto the body settles against it instead of where it was authored", "[SmpPhysics]")
{
	const Fixture fixture = MakeFixture(kTilt, true);
	const float body = 4.5f;
	SkinnedSurface skin = MakeWall(body);
	skin.deepPush = true;
	const float authored = PredictGravitySag(fixture.rig, fixture.rest, fixture.spheres, { skin }, kDrivers, kAxis, kGravity)[1].translation.x;
	REQUIRE(authored > body + 0.3f);

	const RestRetarget drape = DrapeRestOntoSupports(fixture.rig, fixture.rest, fixture.spheres, { skin }, kDrivers, kAxis, kGravity);
	REQUIRE(drape.retargetedJoints >= 1);
	const float settled = PredictGravitySag(fixture.rig, drape.restPose, fixture.spheres, { skin }, kDrivers, kAxis, kGravity)[1].translation.x;
	REQUIRE(settled < authored - 0.2f);
	REQUIRE(settled >= body - 0.05f);
}

TEST_CASE("A cape with no body behind it keeps its authored rest", "[SmpPhysics]")
{
	const Fixture fixture = MakeFixture(kTilt, true);
	const RestRetarget drape = DrapeRestOntoSupports(fixture.rig, fixture.rest, fixture.spheres, { MakeWall(4.5f) }, kDrivers, kAxis, kGravity);
	REQUIRE(drape.retargetedJoints == 0);
	for (std::size_t bone = 0; bone < 3; ++bone)
		REQUIRE(Length(drape.restPose[bone].translation - fixture.rest[bone].translation) < 1e-3f);
}
