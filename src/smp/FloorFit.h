// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "smp/ExternalSlots.h"
#include "smp/Math.h"

#include <chrono>
#include <cmath>
#include <optional>
#include <span>

namespace SmpPhysics
{
	inline constexpr float kFloorStepTolerance = 30.0f;      ///< A ring hit this far above or below the centre hit is another surface, such as the foot of a ledge.
	inline constexpr float kFloorMinConditioning = 1.0e-3f;  ///< Smallest determinant, relative to the squared spread, a plane fit may divide by.
	inline constexpr float kFloorMaxSlope = 1.0f;            ///< Steepest floor, as rise over run.

	/**
	 * @brief The floor under a point, fitted to downward ray hits.
	 * @details A least-squares plane through the centre hit and the ring hits within kFloorStepTolerance of its height. Hits
	 *          that do not span two directions give a level floor at their mean height.
	 * @param a_centre Hit straight below the point.
	 * @param a_ring Hits around it.
	 * @return The driver transform of a plane collider through its origin with normal +Z: at the centre hit's x and y.
	 */
	[[nodiscard]] inline Transform FitFloor(const Vec3& a_centre, std::span<const Vec3> a_ring) noexcept
	{
		float count = 1.0f;
		Vec3 sum{};
		const auto usable = [&a_centre](const Vec3& a_hit) { return std::fabs(a_hit.z - a_centre.z) <= kFloorStepTolerance; };
		for (const Vec3& hit : a_ring) {
			if (usable(hit)) {
				sum = sum + (hit - a_centre);
				count += 1.0f;
			}
		}
		const Vec3 mean = sum * (1.0f / count);

		float xx = mean.x * mean.x, xy = mean.x * mean.y, yy = mean.y * mean.y, xz = mean.x * mean.z, yz = mean.y * mean.z;
		for (const Vec3& hit : a_ring) {
			if (!usable(hit))
				continue;
			const Vec3 offset = hit - a_centre - mean;
			xx += offset.x * offset.x;
			xy += offset.x * offset.y;
			yy += offset.y * offset.y;
			xz += offset.x * offset.z;
			yz += offset.y * offset.z;
		}

		float slopeX = 0.0f, slopeY = 0.0f;
		const float determinant = xx * yy - xy * xy;
		if (determinant > kFloorMinConditioning * (xx + yy) * (xx + yy)) {
			slopeX = (xz * yy - yz * xy) / determinant;
			slopeY = (yz * xx - xz * xy) / determinant;
			const float steepness = std::sqrt(slopeX * slopeX + slopeY * slopeY);
			if (steepness > kFloorMaxSlope) {
				slopeX *= kFloorMaxSlope / steepness;
				slopeY *= kFloorMaxSlope / steepness;
			}
		}
		const float height = a_centre.z + mean.z - slopeX * mean.x - slopeY * mean.y;
		const Vec3 up{ 0.0f, 0.0f, 1.0f };
		return { ShortestArc(up, Normalized(Vec3{ -slopeX, -slopeY, 1.0f })), Vec3{ a_centre.x, a_centre.y, height } };
	}

	inline constexpr std::chrono::milliseconds kFloorSamplePeriod{ 250 };
	inline constexpr float kFloorResampleDistance = 20.0f;  ///< Horizontal travel that calls for a new sample before the period is up.
	inline constexpr float kFloorParkDepth = 100000.0f;     ///< How far below the point a floor with nothing to stand on is put.

	/** @brief The floor under one claim: the last sample, and where its driver was put last. */
	struct FloorState
	{
		bool sampled{};
		std::optional<Transform> floor;  ///< The last sample; empty when it found nothing.
		Vec3 sampledAt{};
		std::chrono::steady_clock::time_point sampledTime{};
		bool placed{};
		bool onSample{};  ///< The driver was last put on the sample, not on the fallback or parked.
		Transform applied{};
	};

	[[nodiscard]] inline bool FloorSampleDue(const FloorState& a_state, const Vec3& a_point, std::chrono::steady_clock::time_point a_now) noexcept
	{
		if (!a_state.sampled || a_now - a_state.sampledTime >= kFloorSamplePeriod)
			return true;
		const float x = a_point.x - a_state.sampledAt.x, y = a_point.y - a_state.sampledAt.y;
		return x * x + y * y > kFloorResampleDistance * kFloorResampleDistance;
	}

	/** @brief Where a floor driver goes this frame, and whether it must not be moved there from last frame's place. */
	struct FloorPlacement
	{
		Transform world{};
		bool fresh{};
	};

	/**
	 * @brief Puts the floor driver on the sampled floor, else on a_fallback, else far below.
	 * @details The solver would read a moved driver as a moving floor, so every jump is reported fresh. Only a fallback that was
	 *          in place last frame moves with its velocity.
	 * @param a_fallback The transform the claim's own ground plane has without sampling, or empty for a claim without one.
	 */
	[[nodiscard]] inline FloorPlacement PlaceFloor(FloorState& a_state, const std::optional<Transform>& a_fallback) noexcept
	{
		const bool onSample = a_state.floor.has_value();
		FloorPlacement placement;
		if (onSample)
			placement.world = *a_state.floor;
		else if (a_fallback)
			placement.world = *a_fallback;
		else
			placement.world.translation = a_state.sampledAt - Vec3{ 0.0f, 0.0f, kFloorParkDepth };
		const bool followsFallback = !onSample && a_fallback.has_value();
		const Vec3 moved = placement.world.translation - a_state.applied.translation;
		const Quat &now = placement.world.rotation, &before = a_state.applied.rotation;
		const bool changed = Dot(moved, moved) > 0.0f || now.w != before.w || now.x != before.x || now.y != before.y || now.z != before.z;
		placement.fresh = !a_state.placed || onSample != a_state.onSample || (!followsFallback && changed);
		a_state.placed = true;
		a_state.onSample = onSample;
		a_state.applied = placement.world;
		return placement;
	}
}
