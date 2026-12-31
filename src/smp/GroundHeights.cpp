// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#include "smp/GroundHeights.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace SmpPhysics
{
	namespace
	{
		constexpr int kCoarseStep = 2;
		constexpr float kNothingBelow = 1000.0f;  ///< How far below its rays' start a height that met nothing is put.
		constexpr float kStartDrift = 25.0f;      ///< A height whose rays started this much higher or lower than they would now is measured again.
		constexpr float kAboveStart = 3.0f;       ///< A height this far above where its rays would start now is measured again.
		constexpr float kStepHeight = 6.0f;       ///< Ground that bends more than this from one measured height to the next has a step.
		constexpr float kLongDrop = 40.0f;        ///< From an armrest to the floor, but not to the seat.
		constexpr float kRestRadius = 6.0f;       ///< A claim that stays this close to one place is at rest.
		constexpr float kRestSeconds = 0.25f;
		constexpr int kRaysPerFrame = 16;           ///< Most rays a frame. Until a new height gets its ray, it is as high as the middle one.
		constexpr float kRefreshSeconds = 0.05f;    ///< Time per ray that checks a known height for a surface that moved.
		constexpr float kRiseSpeed = 150.0f;        ///< The fastest a height comes up under the cloth, in units per second.
		constexpr float kRestartRiseSpeed = 60.0f;  ///< The same after a restart, when the cloth may lie right across a seat and its armrests.
		constexpr float kSameHeight = 0.05f;

		/// Around a step a height is the highest of these, so nothing half a spacing thick fits between them. The first is the middle one.
		constexpr std::array<std::pair<float, float>, 5> kStepRays{ { { 0.0f, 0.0f }, { -4.0f, -4.0f }, { 4.0f, -4.0f }, { -4.0f, 4.0f }, { 4.0f, 4.0f } } };

		constexpr std::size_t IndexOf(int a_x, int a_y) noexcept { return static_cast<std::size_t>(a_y * kGroundSide + a_x); }
		constexpr bool IsCoarse(int a_x, int a_y) noexcept { return a_x % kCoarseStep == 0 && a_y % kCoarseStep == 0; }
	}

	float GroundDistance(const GroundHeights& a_ground, const Vec3& a_point, Vec3& a_outward) noexcept
	{
		constexpr float last = static_cast<float>(kGroundSide - 1);
		const float x = (a_point.x - a_ground.originX) / kGroundSpacing;
		const float y = (a_point.y - a_ground.originY) / kGroundSpacing;
		const float insideX = std::clamp(x, 0.0f, last), insideY = std::clamp(y, 0.0f, last);
		const int cellX = std::min(static_cast<int>(insideX), kGroundSide - 2), cellY = std::min(static_cast<int>(insideY), kGroundSide - 2);
		const float alongX = insideX - static_cast<float>(cellX), alongY = insideY - static_cast<float>(cellY);
		const float low = a_ground.heights[IndexOf(cellX, cellY)], lowX = a_ground.heights[IndexOf(cellX + 1, cellY)];
		const float high = a_ground.heights[IndexOf(cellX, cellY + 1)], highX = a_ground.heights[IndexOf(cellX + 1, cellY + 1)];
		const float near = std::lerp(low, lowX, alongX), far = std::lerp(high, highX, alongX);
		const float slopeX = x == insideX ? std::lerp(lowX - low, highX - high, alongY) / kGroundSpacing : 0.0f;
		const float slopeY = y == insideY ? (far - near) / kGroundSpacing : 0.0f;
		a_outward = Normalized(Vec3{ -slopeX, -slopeY, 1.0f });
		return (a_point.z - std::lerp(near, far, alongY)) * a_outward.z;
	}

	float GroundRayStart(float a_highest, bool a_atSeat) noexcept
	{
		constexpr float kLift = 20.0f;
		return a_atSeat ? a_highest : a_highest + kLift;
	}

	int GroundGrid::Update(const Vec3& a_centre, float a_lowest, float a_delta, const SurfaceBelow& a_surfaceBelow)
	{
		if (!IsFiniteVector(a_centre) || !std::isfinite(a_lowest) || !std::isfinite(a_delta))
			return 0;
		constexpr float middle = 0.5f * static_cast<float>(kGroundSide - 1);
		const float wantedX = a_centre.x / kGroundSpacing - middle, wantedY = a_centre.y / kGroundSpacing - middle;
		if (!placed || std::max(std::fabs(wantedX - static_cast<float>(cellX)), std::fabs(wantedY - static_cast<float>(cellY))) > kCoarseStep)
			MoveTo(kCoarseStep * static_cast<int>(std::lround(wantedX / kCoarseStep)), kCoarseStep * static_cast<int>(std::lround(wantedY / kCoarseStep)));

		restedFor += a_delta;
		if (Length(a_centre - restedAt) > kRestRadius) {
			restedAt = a_centre;
			restedFor = 0.0f;
		}
		refreshWait += a_delta;
		int cast = MeasureNew(a_centre.z, a_surfaceBelow);
		if (cast == 0 && restedFor >= kRestSeconds && !stepsMeasured)
			cast = MeasureSteps(a_centre.z, a_surfaceBelow);
		if (cast == 0)
			cast = Refresh(a_centre.z, a_surfaceBelow);
		if (changed || !started)
			Show(a_lowest, a_delta);
		return cast;
	}

	void GroundGrid::MoveTo(int a_cellX, int a_cellY)
	{
		const auto cellsBefore = cells;
		const auto heightsBefore = shown.heights;
		const int shiftX = a_cellX - cellX, shiftY = a_cellY - cellY;
		for (int y = 0; y < kGroundSide; ++y) {
			for (int x = 0; x < kGroundSide; ++x) {
				const int fromX = x + shiftX, fromY = y + shiftY;
				const bool kept = placed && fromX >= 0 && fromX < kGroundSide && fromY >= 0 && fromY < kGroundSide;
				cells[IndexOf(x, y)] = kept ? cellsBefore[IndexOf(fromX, fromY)] : Cell{};
				shown.heights[IndexOf(x, y)] = kept ? heightsBefore[IndexOf(fromX, fromY)] : 0.0f;
			}
		}
		cellX = a_cellX;
		cellY = a_cellY;
		shown.originX = static_cast<float>(a_cellX) * kGroundSpacing;
		shown.originY = static_cast<float>(a_cellY) * kGroundSpacing;
		placed = true;
		changed = true;
		stepsMeasured = false;
	}

	int GroundGrid::Measure(std::size_t a_index, int a_rays, float a_from, const SurfaceBelow& a_surfaceBelow)
	{
		const float x = shown.originX + static_cast<float>(a_index % kGroundSide) * kGroundSpacing;
		const float y = shown.originY + static_cast<float>(a_index / kGroundSide) * kGroundSpacing;
		std::optional<float> height;
		float centre = 0.0f;
		for (int ray = 0; ray < a_rays; ++ray) {
			const auto [aside, ahead] = kStepRays[static_cast<std::size_t>(ray)];
			const std::optional<float> below = a_surfaceBelow({ x + aside, y + ahead, a_from });
			if (below && (!height || *below > *height))
				height = below;
			if (ray == 0)
				centre = below.value_or(a_from - kNothingBelow);
		}
		Cell& cell = cells[a_index];
		const float measured = height.value_or(a_from - kNothingBelow);
		if (cell.rays == 0 || std::fabs(cell.height - measured) > kSameHeight) {
			changed = true;
			stepsMeasured = false;
		}
		cell = { measured, centre, a_from, a_rays, height.has_value(), cell.shown };
		return a_rays;
	}

	int GroundGrid::MeasureNew(float a_from, const SurfaceBelow& a_surfaceBelow)
	{
		constexpr std::size_t middle = IndexOf(kGroundSide / 2, kGroundSide / 2);
		int cast = cells[middle].rays == 0 ? Measure(middle, 1, a_from, a_surfaceBelow) : 0;
		for (std::size_t index = 0; index < cells.size(); ++index) {
			Cell& cell = cells[index];
			if (cell.rays == 0 && !IsCoarse(static_cast<int>(index) % kGroundSide, static_cast<int>(index) / kGroundSide))
				continue;
			if (cell.rays != 0 && std::fabs(cell.from - a_from) <= kStartDrift && cell.height <= a_from + kAboveStart)
				continue;
			if (cast < kRaysPerFrame)
				cast += Measure(index, std::max(cell.rays, 1), a_from, a_surfaceBelow);
			else if (cell.rays == 0)
				cell.height = cells[middle].height;
		}
		return cast;
	}

	bool GroundGrid::Uneven(int a_x, int a_y) const noexcept
	{
		const auto bends = [&](int a_stepX, int a_stepY) {
			const int beforeX = a_x - a_stepX, beforeY = a_y - a_stepY, afterX = a_x + a_stepX, afterY = a_y + a_stepY;
			if (beforeX < 0 || beforeY < 0 || afterX >= kGroundSide || afterY >= kGroundSide)
				return false;
			return std::fabs(cells[IndexOf(beforeX, beforeY)].height + cells[IndexOf(afterX, afterY)].height - 2.0f * cells[IndexOf(a_x, a_y)].height) > kStepHeight;
		};
		return bends(kCoarseStep, 0) || bends(0, kCoarseStep);
	}

	int GroundGrid::MeasureSteps(float a_from, const SurfaceBelow& a_surfaceBelow)
	{
		int cast = 0;
		constexpr int all = static_cast<int>(kStepRays.size());
		for (int coarseY = 0; coarseY < kGroundSide; coarseY += kCoarseStep) {
			for (int coarseX = 0; coarseX < kGroundSide; coarseX += kCoarseStep) {
				if (!Uneven(coarseX, coarseY))
					continue;
				for (int y = std::max(coarseY - kCoarseStep, 0); y <= std::min(coarseY + kCoarseStep, kGroundSide - 1); ++y) {
					for (int x = std::max(coarseX - kCoarseStep, 0); x <= std::min(coarseX + kCoarseStep, kGroundSide - 1); ++x) {
						if (cells[IndexOf(x, y)].rays == all)
							continue;
						if (cast + all > kRaysPerFrame)
							return cast;
						cast += Measure(IndexOf(x, y), all, a_from, a_surfaceBelow);
					}
				}
			}
		}
		stepsMeasured = cast == 0;
		return cast;
	}

	int GroundGrid::Refresh(float a_from, const SurfaceBelow& a_surfaceBelow)
	{
		if (refreshWait < kRefreshSeconds)
			return 0;
		do {
			refreshNext = (refreshNext + 1) % cells.size();
		} while (cells[refreshNext].rays == 0);
		const int cast = Measure(refreshNext, cells[refreshNext].rays, a_from, a_surfaceBelow);
		refreshWait = kRefreshSeconds * static_cast<float>(1 - cast);
		return cast;
	}

	float GroundGrid::HeightToShow(int a_x, int a_y) const noexcept
	{
		const Cell& cell = cells[IndexOf(a_x, a_y)];
		if (cell.rays == 0) {
			const int left = a_x - a_x % kCoarseStep, right = a_x + a_x % kCoarseStep;
			const int below = a_y - a_y % kCoarseStep, above = a_y + a_y % kCoarseStep;
			return 0.25f * (cells[IndexOf(left, below)].height + cells[IndexOf(right, below)].height + cells[IndexOf(left, above)].height + cells[IndexOf(right, above)].height);
		}
		float height = cell.height;
		if (cell.rays == 1)
			return height;
		// The ground slopes from an armrest's last height to the next one, so that one has to be as high, or the slope starts inside the armrest.
		// Over a long drop any ray that met the armrest counts, as the middle one can start inside a post and miss it.
		for (const auto& [x, y] : { std::pair{ a_x - 1, a_y }, { a_x + 1, a_y }, { a_x, a_y - 1 }, { a_x, a_y + 1 } }) {
			if (x < 0 || x >= kGroundSide || y < 0 || y >= kGroundSide || cells[IndexOf(x, y)].rays == 1)
				continue;
			const Cell& next = cells[IndexOf(x, y)];
			height = std::max(height, next.height - cell.height > kLongDrop ? next.height : next.centre);
		}
		return height;
	}

	void GroundGrid::Show(float a_lowest, float a_delta)
	{
		found = std::ranges::any_of(cells, &Cell::met);
		changed = false;
		shown.highest = std::numeric_limits<float>::lowest();
		for (int y = 0; y < kGroundSide; ++y) {
			for (int x = 0; x < kGroundSide; ++x) {
				const std::size_t index = IndexOf(x, y);
				Cell& cell = cells[index];
				const float height = std::min(HeightToShow(x, y), limit.value_or(std::numeric_limits<float>::max()));
				float& now = shown.heights[index];
				if (!started)
					cell.shown = true;
				// Below the cloth there is nothing to throw, so only the rest of the way up is slow.
				const float free = std::min(height, a_lowest);
				now = started ? std::max(now, free) : free;
				const float reach = now + (restarted ? kRestartRiseSpeed : kRiseSpeed) * a_delta;
				if (cell.shown && height > reach) {
					now = reach;
					changed = true;
				} else {
					now = height;
				}
				cell.shown = true;
				shown.highest = std::max(shown.highest, now);
			}
		}
		started = found;
		const bool stepsToCome = restedFor >= kRestSeconds && !stepsMeasured;
		restarted = restarted && (changed || !started || stepsToCome);
	}
}
