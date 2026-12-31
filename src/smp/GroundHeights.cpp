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
		constexpr float kStepHeight = 6.0f;       ///< Ground that bends more than this from one measured height to the next has a step.
		constexpr float kRestRadius = 6.0f;       ///< A claim that stays this close to one place is at rest.
		constexpr float kRestSeconds = 0.25f;
		constexpr int kRaysPerFrame = 16;         ///< Most rays a frame. Until a new height gets its ray, it is as high as the middle one.
		constexpr float kRefreshSeconds = 0.05f;  ///< Time per ray that checks a known height for a surface that moved.
		constexpr float kRiseSpeed = 150.0f;      ///< The fastest a height comes up under the cloth, in units per second.
		constexpr float kSameHeight = 0.05f;
		constexpr float kBackLift = 60.0f;  ///< How much higher the rays of someone seated start, to meet the top of a tall seat back.

		/// Around a step a height is the highest of these four, so nothing half a spacing thick fits between them.
		constexpr std::array<std::pair<float, float>, 4> kStepRays{ { { -2.0f, -2.0f }, { 2.0f, -2.0f }, { -2.0f, 2.0f }, { 2.0f, 2.0f } } };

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

	int GroundGrid::Update(const Vec3& a_centre, float a_lowest, float a_delta, std::span<const Vec3> a_seatedCape, const SurfaceBelow& a_surfaceBelow)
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
			crowded = false;
		}
		refreshWait += a_delta;
		crowded = crowded || WallOver(a_seatedCape, a_centre.z);
		const bool high = !a_seatedCape.empty() && !crowded;
		if (high != castHigh) {
			for (Cell& cell : cells)
				cell.from = std::numeric_limits<float>::lowest();
			castHigh = high;
			changed = true;
		}
		const float from = a_centre.z + (high ? kBackLift : 0.0f);
		int cast = MeasureNew(from, a_surfaceBelow);
		const bool measured = cast < kRaysPerFrame;
		if (cast == 0 && restedFor >= kRestSeconds && !stepsMeasured)
			cast = MeasureSteps(from, a_surfaceBelow);
		if (cast == 0)
			cast = Refresh(from, a_surfaceBelow);
		crowded = crowded || WallOver(a_seatedCape, a_centre.z);
		if (changed || !started)
			Show(a_lowest, a_centre.z, measured && !crowded, a_delta);
		return cast;
	}

	bool GroundGrid::WallOver(std::span<const Vec3> a_places, float a_wall) const noexcept
	{
		for (const Vec3& place : a_places) {
			const int x = static_cast<int>(std::floor((place.x - shown.originX) / kGroundSpacing));
			const int y = static_cast<int>(std::floor((place.y - shown.originY) / kGroundSpacing));
			if (x < 0 || y < 0 || x + 1 >= kGroundSide || y + 1 >= kGroundSide)
				continue;
			for (const std::size_t corner : { IndexOf(x, y), IndexOf(x + 1, y), IndexOf(x, y + 1), IndexOf(x + 1, y + 1) }) {
				if (cells[corner].met && cells[corner].height > a_wall)
					return true;
			}
		}
		return false;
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
		for (int ray = 0; ray < a_rays; ++ray) {
			const auto [aside, ahead] = a_rays == 1 ? std::pair{ 0.0f, 0.0f } : kStepRays[static_cast<std::size_t>(ray)];
			const std::optional<float> below = a_surfaceBelow({ x + aside, y + ahead, a_from });
			if (below && (!height || *below > *height))
				height = below;
		}
		Cell& cell = cells[a_index];
		const float measured = height.value_or(a_from - kNothingBelow);
		if (cell.rays == 0 || std::fabs(cell.height - measured) > kSameHeight) {
			changed = true;
			stepsMeasured = false;
		}
		cell = { measured, a_from, a_rays, height.has_value(), cell.shown };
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
			if (cell.rays != 0 && std::fabs(cell.from - a_from) <= kStartDrift)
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

	void GroundGrid::Show(float a_lowest, float a_wall, bool a_walls, float a_delta)
	{
		found = std::ranges::any_of(cells, &Cell::met);
		changed = false;
		shown.highest = std::numeric_limits<float>::lowest();
		for (int y = 0; y < kGroundSide; ++y) {
			for (int x = 0; x < kGroundSide; ++x) {
				const std::size_t index = IndexOf(x, y);
				Cell& cell = cells[index];
				float height = cell.height;
				if (cell.rays == 0) {
					const int left = x - x % kCoarseStep, right = x + x % kCoarseStep;
					const int below = y - y % kCoarseStep, above = y + y % kCoarseStep;
					height = 0.25f * (cells[IndexOf(left, below)].height + cells[IndexOf(right, below)].height + cells[IndexOf(left, above)].height + cells[IndexOf(right, above)].height);
				}
				if (height > a_wall && !a_walls) {
					height = a_lowest;
					changed = true;
				}
				float& now = shown.heights[index];
				if (!started)
					cell.shown = true;
				// Below the cloth there is nothing to throw, so only the rest of the way up is slow. A wall that rose would carry the cape over the wearer.
				const float free = height > a_wall ? height : std::min(height, a_lowest);
				now = started ? std::max(now, free) : free;
				const float reach = now + kRiseSpeed * a_delta;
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
	}
}
