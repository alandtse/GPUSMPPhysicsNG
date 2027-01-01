#pragma once

#include "CardSkin.h"
#include "SmpRig.h"

#include <cmath>
#include <vector>

namespace SmpPhysics
{
	/** @brief Width, in Skyrim units, assumed for a bone no mesh measures. */
	inline constexpr float kDefaultWindWidth = 3.0f;
	/** @brief Bounds on a measured area as a width, so a stray triangle or a sliver cannot make a bone immune to wind or a sail. */
	inline constexpr float kMinWindWidth = 1.0f;
	inline constexpr float kMaxWindWidth = 40.0f;
	/** @brief Shortest segment a bone's wind area is taken over, so two coincident bones still catch some wind. */
	inline constexpr float kMinWindLength = 1.0f;

	/** @brief What a bone shows the wind: the direction its hair runs, and the area it presents when the wind is square on. */
	struct BoneWindGeometry
	{
		Vec3 axis{ 0.0f, 0.0f, -1.0f };  ///< Unit vector along the bone's strand in the bone's own frame.
		float area{};                    ///< Area the bone presents square on, zero for a kinematic bone.
	};

	/**
	 * @brief Each dynamic bone's wind-facing segment, from the rest pose.
	 * @details The segment runs from the bone to its first child; a tip, which has none, takes the segment that
	 *          arrives from its parent. Its area is the measured mesh area where a_areas holds one, kept within
	 *          kMinWindWidth to kMaxWindWidth times the segment length, and the length times kDefaultWindWidth otherwise.
	 * @param a_areas One per rig bone, or empty: the mesh surface each bone drives, zero where none is measured.
	 * @return One entry per rig bone.
	 */
	[[nodiscard]] std::vector<BoneWindGeometry> ComputeBoneWindGeometry(const SmpRig& a_rig, const std::vector<Transform>& a_restWorld,
		const std::vector<float>& a_areas);

	/**
	 * @brief The surface area of the meshes each rig bone drives.
	 * @details Each triangle's area is split between its three vertices, and a vertex gives its share to the rig
	 *          bones it is weighted to, in proportion to the weights. A mesh without triangles contributes nothing.
	 * @param a_skins Meshes whose triangles are filled in, with their bone maps.
	 * @return One per rig bone; zero where no triangle reaches it.
	 */
	[[nodiscard]] std::vector<float> EstimateBoneWindAreas(const SmpRig& a_rig, const std::vector<CardSkin>& a_skins);

	/** @brief The force of wind drag, mirroring HairWind::WindForce in shaders/Common/HairWind.hlsli. */
	[[nodiscard]] inline Vec3 WindForce(const Vec3& a_wind, float a_windTime, float a_area, float a_mass, float a_boneFactor, const Vec3& a_axis,
		const Vec3& a_origin, const Vec3& a_velocity) noexcept
	{
		constexpr float kBulletPerSkyrimUnit = 0.01425f;
		constexpr float kMaxGustTime = 4096.0f;
		constexpr float kEpsilon = 1.1920929e-7f;
		constexpr float kWindDrag = 1.0e-6f;
		constexpr float kMaxWindAcceleration = 400.0f;
		constexpr float kGustSpeedPerAcceleration = 0.05f;
		constexpr float kMinGustSpeed = 180.0f;
		constexpr float kMaxGustSpeed = 1200.0f;
		constexpr float kCrosswindTimeScale = 0.004f;
		constexpr float kVerticalPhaseScale = 0.006f;
		constexpr float kLongGustRate = 0.55f;
		constexpr float kLongGustVertical = 0.35f;
		constexpr float kMidGustRate = 1.35f;
		constexpr float kMidGustFeedback = 0.5f;
		constexpr float kFlutterRate = 4.15f;
		constexpr float kFlutterVertical = 2.2f;
		constexpr float kPulseRate = 0.85f;
		constexpr float kPulseVertical = 0.6f;
		constexpr float kSidewaysMid = 0.13f;
		constexpr float kSidewaysFlutter = 0.06f;
		constexpr float kSidewaysBurst = 0.04f;
		constexpr float kLiftRate = 1.9f;
		constexpr float kLiftVertical = 1.4f;
		constexpr float kLiftGust = 0.018f;
		constexpr float kLiftFlutter = 0.01f;

		const float magnitude = Length(a_wind);
		if (!(magnitude > kEpsilon) || !(a_boneFactor > kEpsilon) || !(a_area > kEpsilon))
			return {};
		const Vec3 relativeWind = a_wind - a_velocity;
		const Vec3 across = relativeWind - a_axis * Dot(a_axis, relativeWind);
		const float speed = Length(across);
		if (!(speed > kEpsilon))
			return {};
		Vec3 force = across * (kWindDrag * a_area * a_boneFactor * speed);
		float forceLength = Length(force);
		const float maximumForce = a_mass * kMaxWindAcceleration;
		if (forceLength > maximumForce) {
			force = force * (maximumForce / forceLength);
			forceLength = maximumForce;
		}

		const float time = std::fmod(a_windTime, kMaxGustTime);
		const Vec3 direction = a_wind / magnitude;
		const Vec3 up{ 0.0f, 0.0f, 1.0f };
		Vec3 side = Cross(direction, up);
		side = Dot(side, side) < kEpsilon ? Vec3{ 1.0f, 0.0f, 0.0f } : side / Length(side);

		const float gustSpeed = std::clamp(magnitude * kGustSpeedPerAcceleration, kMinGustSpeed, kMaxGustSpeed);
		const Vec3 origin = a_origin * kBulletPerSkyrimUnit;
		const float advected = time - Dot(origin, direction) / gustSpeed - Dot(origin, side) * kCrosswindTimeScale;
		const float vertical = origin.z * kVerticalPhaseScale;

		const float longGust = std::sin(advected * kLongGustRate + vertical * kLongGustVertical);
		const float midGust = std::sin(advected * kMidGustRate + vertical + longGust * kMidGustFeedback);
		const float flutter = std::sin(advected * kFlutterRate + vertical * kFlutterVertical + midGust);
		const float pulse = 0.5f + 0.5f * std::sin(advected * kPulseRate + vertical * kPulseVertical);
		const float burst = pulse * pulse;

		const float sideways = (midGust * kSidewaysMid + flutter * kSidewaysFlutter + burst * kSidewaysBurst) * forceLength;
		const float lift = (std::sin(advected * kLiftRate + vertical * kLiftVertical) * kLiftGust + flutter * kLiftFlutter) * forceLength;
		return force + side * sideways + up * lift;
	}
}
