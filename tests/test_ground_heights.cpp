// The height map under a cape: how it is filled as the wearer moves and rests, and how a cape hangs over chairs, benches and beds
// on it. The graphics card's cloth solve is compared with the CPU's over a chair.

#include "Globals.h"
#include "Utils/D3D.h"
#include "contact_gpu_harness.h"
#include "d3d/ClothGpuSolver.h"
#include "shader_cache_dir.h"
#include "smp/ClothContacts.h"
#include "smp/ClothXpbd.h"
#include "smp/GroundHeights.h"
#include "smp/SeatBack.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <format>
#include <functional>
#include <future>
#include <iostream>
#include <numbers>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

using Catch::Approx;
using namespace SmpPhysics;

namespace
{
	constexpr float kFrameTime = 1.0f / 60.0f;
	constexpr float kThickness = 1.5f;
	/** @brief How many particles a cape has, and how far apart. */
	struct Weave
	{
		std::uint32_t columns{ 14 };
		std::uint32_t rows{ 28 };
		float spacing{ 3.5f };
	};
	constexpr Weave kCoarse{ 7, 13, 8.0f };  ///< As far apart as the particles of the capes in the game.
	constexpr float kRestless = 20.0f;
	constexpr int kMayStir = 4;         ///< Particles of the pile on the floor that may still slide over each other, out of the cape's 392.
	constexpr float kFloor = -3900.0f;  ///< As far from zero as the ground is in the game, so that a height nobody measured shows.
	const Vec3 kUp{ 0.0f, 0.0f, 1.0f };

	/** @brief An upright box in a piece of furniture's own frame. */
	struct Box
	{
		Vec3 low{};
		Vec3 high{};
	};

	/** @brief Boxes on a level floor, turned and moved as one. */
	struct Room
	{
		std::vector<Box> boxes;
		float turn{};
		Vec3 at{};

		[[nodiscard]] Vec3 ToRoom(const Vec3& a_local) const { return FromAxisAngle(kUp, turn).Rotate(a_local) + at; }
		[[nodiscard]] Vec3 ToLocal(const Vec3& a_world) const { return FromAxisAngle(kUp, -turn).Rotate(a_world - at); }

		[[nodiscard]] std::optional<float> Below(const Vec3& a_from) const
		{
			const Vec3 local = ToLocal(a_from);
			float height = 0.0f;
			for (const Box& box : boxes) {
				if (local.x >= box.low.x && local.x <= box.high.x && local.y >= box.low.y && local.y <= box.high.y && local.z >= box.high.z)
					height = std::max(height, box.high.z);
			}
			return height + at.z;
		}

		[[nodiscard]] std::optional<float> Along(const Vec3& a_from, const Vec3& a_direction) const
		{
			constexpr float step = 0.5f;
			for (float along = 0.0f; along <= SeatBack::kReach; along += step) {
				const Vec3 local = ToLocal(a_from + a_direction * along);
				for (const Box& box : boxes) {
					if (local.x >= box.low.x && local.x <= box.high.x && local.y >= box.low.y && local.y <= box.high.y && local.z >= box.low.z && local.z <= box.high.z)
						return along;
				}
			}
			return std::nullopt;
		}
	};

	/** @brief Where the wearer is, in the furniture's frame: the middle of the shoulder line, and which way the cape lies from it before it falls. */
	struct Pose
	{
		Vec3 shoulders{};
		Vec3 down{ 0.0f, 0.0f, -1.0f };
		Vec3 body{};     ///< How far the body's colliders have moved.
		float facing{};  ///< How far the wearer has turned from +y, about their own middle.
	};

	struct Scene
	{
		Room room;
		std::vector<Collider> body;
		std::function<Pose(float)> poseAt;  ///< By seconds since the start.
		float seconds{ 10.0f };
		bool flat{};                 ///< Collide with today's single plane at the floor instead of the heights.
		float seatedFrom{ 1.0e9f };  ///< When the wearer counts as seated.
		bool atSeat{};               ///< The wearer is on a seat or sitting down.
		bool turnsBack{};            ///< Turn the cape back behind the wearer until they are seated, as the plugin does.
		Weave weave{};
		float back{ -1.0e9f };  ///< Where the middle of a tall back is along y; a cape may not get past it.
	};

	struct Draped
	{
		float lowest{ 1.0e9f };
		float highest{ -1.0e9f };
		float farthestBehind{};
		float behindLowest{ 1.0e9f };  ///< The lowest point of the part behind the furniture's rear edge at y = -20.
		float restSpeed{};             ///< The fastest a particle moved in the last second.
		int restless{};                ///< The most particles that moved faster than kRestless in one frame of the last second.
		float topSpeed{};
		float topHeight{ -1.0e9f };  ///< The highest a particle ever was above the shoulders.
		float strain{};
		int rays{};
		int raysLastSecond{};
		int past{};                   ///< Particles that ended up past the tall back.
		float underSitter{ 1.0e9f };  ///< The lowest point of the part behind the wearer's front.
		float inside{};               ///< How deep the cloth between the particles ended up inside an armrest.
		float widest{};               ///< How far to the side of the seat's middle the cape ended up at any height.
		float aside{};                ///< How far to the side of the seat's middle the cape ended up while still above an armrest.
	};

	Vec3 StartOf(const Scene& a_scene, const Pose& a_pose, std::uint32_t a_index)
	{
		const auto [columns, rows, spacing] = a_scene.weave;
		const float across = (static_cast<float>(a_index % columns) - 0.5f * static_cast<float>(columns - 1)) * spacing;
		const Vec3 bend = std::fabs(a_pose.down.z) > 0.5f ? Vec3{ 0.0f, 1.0f, 0.0f } : kUp;
		const Vec3 middle{ a_pose.body.x, a_pose.body.y, 0.0f };
		const Vec3 place = a_pose.shoulders + Vec3{ across, 0.0f, 0.0f } + bend * (0.006f * across * across) + a_pose.down * (spacing * static_cast<float>(a_index / columns));
		return a_scene.room.ToRoom(middle + FromAxisAngle(kUp, a_pose.facing).Rotate(place - middle));
	}

	/** @brief How deep the cloth, between its particles too, is inside the furniture's boxes from the third on, which are a throne's armrests. */
	float InsideArmrests(const Scene& a_scene, const ClothSolverMesh& a_mesh)
	{
		constexpr int kParts = 4;
		const Weave& weave = a_scene.weave;
		float deepest = 0.0f;
		for (std::uint32_t index = 0; index < weave.columns * (weave.rows - 1); ++index) {
			if (index % weave.columns == weave.columns - 1)
				continue;
			const auto at = [&](std::uint32_t a_particle) { return a_scene.room.ToLocal(a_mesh.particles[a_particle].position); };
			const Vec3 corner = at(index), across = at(index + 1) - corner, down = at(index + weave.columns) - corner;
			const Vec3 bend = at(index + weave.columns + 1) - corner - across - down;
			for (int part = 0; part < kParts * kParts; ++part) {
				const float right = static_cast<float>(part % kParts) / kParts, below = static_cast<float>(part / kParts) / kParts;
				const Vec3 place = corner + across * right + down * below + bend * (right * below);
				for (std::size_t box = 2; box < a_scene.room.boxes.size(); ++box) {
					const auto& [low, high] = a_scene.room.boxes[box];
					deepest = std::max(deepest, std::min({ high.z - place.z, place.x - low.x, high.x - place.x, place.y - low.y, high.y - place.y }));
				}
			}
		}
		return deepest;
	}

	/** @brief A cape pinned across the wearer's shoulders, stepped on the CPU through a scene. */
	Draped Drape(const Scene& a_scene)
	{
		const auto [columns, rows, spacing] = a_scene.weave;
		constexpr std::size_t kWalls = SeatBack::kMostWalls;
		ClothSolverMesh mesh = BuildHangingSheet(columns, rows, spacing, 1.0f, 0.0f);
		AddBendEdges(mesh, columns, rows, 1.0e-6f);
		for (std::uint32_t index = 0; index < mesh.particles.size(); ++index) {
			mesh.particles[index].position = StartOf(a_scene, a_scene.poseAt(0.0f), index);
			mesh.particles[index].previous = mesh.particles[index].position;
		}
		std::vector<Collider> colliders = a_scene.body;
		colliders.push_back(MakeGroundPlane({}, kUp, 1));
		std::vector<Transform> drivers(2 + kWalls);
		drivers[0] = { FromAxisAngle(kUp, a_scene.room.turn), a_scene.room.at };
		drivers[1].translation.z = a_scene.room.at.z;
		ApplyClothRestExemptions(mesh, colliders, drivers, kThickness);
		colliders.resize(colliders.size() + kWalls);
		std::array<ExternalSlot, kExternalColliderSlots> slots{};
		SeatBack seatBack;
		const GroundGrid::SurfaceBelow surfaceBelow = [&](const Vec3& a_from) { return a_scene.room.Below(a_from); };
		ClothSettings settings;
		settings.gravity = { 0.0f, 0.0f, -686.5f };
		settings.damping = 0.5f;
		settings.airDrag = kClothAirDrag;
		settings.substeps = 4;
		settings.iterations = 4;
		GroundGrid grid;
		Draped result;
		const int frames = static_cast<int>(a_scene.seconds / kFrameTime);
		std::vector<Vec3> before(mesh.particles.size());
		for (int frame = 0; frame < frames; ++frame) {
			const Pose pose = a_scene.poseAt(static_cast<float>(frame) * kFrameTime);
			Vec3 middle{};
			float lowest = 1.0e9f;
			for (std::uint32_t index = 0; index < mesh.particles.size(); ++index) {
				const Vec3 at = StartOf(a_scene, pose, index);
				middle = middle + at * (1.0f / static_cast<float>(mesh.particles.size()));
				lowest = std::min(lowest, at.z);
			}
			middle.z = GroundRayStart(a_scene.room.ToRoom(pose.shoulders).z, a_scene.atSeat, a_scene.room.at.z);
			if (a_scene.seatedFrom <= static_cast<float>(frame) * kFrameTime) {
				const Vec3 behind = FromAxisAngle(kUp, a_scene.room.turn + pose.facing).Rotate({ 0.0f, -1.0f, 0.0f });
				if (seatBack.Update(a_scene.room.ToRoom(pose.shoulders), behind, spacing * static_cast<float>(rows), kFrameTime, [&](const Vec3& a_from, const Vec3& a_direction) { return a_scene.room.Along(a_from, a_direction); }, surfaceBelow))
					grid.Restart();
				const std::vector<ExternalProxy> walls = seatBack.Proxies(a_scene.room.ToRoom(pose.shoulders));
				(void)AssignExternalSlots(slots, walls, 24.0f);
				for (std::size_t slot = 0; slot < kWalls; ++slot) {
					colliders[colliders.size() - kWalls + slot] = slots[slot].used ? ExternalSlotCollider(slots[slot], static_cast<int>(2 + slot)) : Collider{};
					drivers[2 + slot] = slots[slot].used ? ExternalSlotWorld(slots[slot]) : Transform{};
				}
			}
			grid.SitOn(seatBack.Ground());
			const int rays = grid.Update(middle, lowest, kFrameTime, surfaceBelow);
			result.rays += rays;
			settings.facing = {};
			if (a_scene.turnsBack && a_scene.seatedFrom > static_cast<float>(frame) * kFrameTime)
				settings.facing = { a_scene.room.ToRoom(pose.body), FromAxisAngle(kUp, a_scene.room.turn + pose.facing).Rotate({ 0.0f, -1.0f, 0.0f }) };
			drivers[0] = { FromAxisAngle(kUp, a_scene.room.turn + pose.facing), a_scene.room.ToRoom(pose.body) };
			std::vector<std::pair<std::uint32_t, Vec3>> pins;
			for (std::uint32_t column = 0; column < columns; ++column)
				pins.emplace_back(column, StartOf(a_scene, pose, column));
			for (std::size_t index = 0; index < before.size(); ++index)
				before[index] = mesh.particles[index].position;
			const ClothContactWorld contacts{ &colliders, &drivers, kThickness, a_scene.flat ? nullptr : grid.Ground() };
			StepCloth(mesh, settings, kFrameTime, ClothSolveMode::Colored, &contacts, &pins);
			float speed = 0.0f;
			int restless = 0;
			for (std::size_t index = 0; index < before.size(); ++index) {
				const float moved = Length(mesh.particles[index].position - before[index]) / kFrameTime;
				speed = std::max(speed, moved);
				restless += moved > kRestless ? 1 : 0;
				result.topHeight = std::max(result.topHeight, mesh.particles[index].position.z - a_scene.room.ToRoom(pose.shoulders).z);
			}
			result.topSpeed = std::max(result.topSpeed, frame > 0 ? speed : 0.0f);
			if (frame >= frames - 60) {
				result.restSpeed = std::max(result.restSpeed, speed);
				result.restless = std::max(result.restless, restless);
				result.raysLastSecond += rays;
			}
		}
		for (const ClothParticle& particle : mesh.particles) {
			const Vec3 local = a_scene.room.ToLocal(particle.position);
			result.lowest = std::min(result.lowest, local.z);
			result.highest = std::max(result.highest, local.z);
			result.farthestBehind = std::max(result.farthestBehind, -local.y);
			result.past += local.y < a_scene.back ? 1 : 0;
			result.widest = std::max(result.widest, std::fabs(local.x));
			if (local.y < -4.0f)
				result.underSitter = std::min(result.underSitter, local.z);
			if (local.z > 45.0f)
				result.aside = std::max(result.aside, std::fabs(local.x));
			if (local.y < -20.0f)
				result.behindLowest = std::min(result.behindLowest, local.z);
		}
		result.inside = InsideArmrests(a_scene, mesh);
		result.strain = MaxEdgeStrain(mesh);
		return result;
	}

	/** @brief A sitter's torso and lap over a seat 31 high, facing +y. */
	std::vector<Collider> Sitter()
	{
		return { MakeDefaultCapsule({ 0.0f, 0.0f, 40.0f }, { 0.0f, 0.0f, 80.0f }, 10.0f, 0), MakeDefaultCapsule({ 0.0f, 0.0f, 40.0f }, { 0.0f, 30.0f, 40.0f }, 9.0f, 0) };
	}

	const Pose kSitting{ { 0.0f, -12.0f, 82.0f } };
	const Box kSeat{ { -18.0f, -16.0f, 0.0f }, { 18.0f, 20.0f, 31.0f } };

	Room Bench() { return { { { { -60.0f, -16.0f, 0.0f }, { 60.0f, 20.0f, 31.0f } } } }; }
	Room Chair(float a_back, float a_thick) { return { { kSeat, { { -18.0f, -16.0f - a_thick, 0.0f }, { 18.0f, -16.0f, a_back } } } }; }

	/** @brief A seat as deep as a throne's, whose back rises a_gap behind the shoulders to above the sitter's head. */
	Room Throne(float a_gap) { return { { { { -30.0f, -12.0f - a_gap, 0.0f }, { 30.0f, 20.0f, 31.0f } }, { { -30.0f, -22.0f - a_gap, 0.0f }, { 30.0f, -12.0f - a_gap, 142.0f } } } }; }

	/** @brief A throne with armrests a_arm high on both sides of the seat. */
	Room ThroneWithArms(float a_gap, float a_arm, float a_halfWide = 5.0f)
	{
		Room room = Throne(a_gap);
		for (const float side : { -1.0f, 1.0f })
			room.boxes.push_back({ { 31.0f * side - a_halfWide, -12.0f - a_gap, 0.0f }, { 31.0f * side + a_halfWide, 20.0f, a_arm } });
		return room;
	}

	Room Turned(Room a_room, float a_turn)
	{
		a_room.turn = a_turn;
		a_room.at = { 1003.0f + 5.0f * a_turn, -2001.0f, kFloor };
		return a_room;
	}

	Scene Sitting(const Room& a_room)
	{
		return { .room = a_room, .body = Sitter(), .poseAt = [](float) { return kSitting; }, .atSeat = true };
	}

	/** @brief Someone on their back on a bed 40 high whose edge is at x = 20. a_cape is the way the cape lies from the shoulders before it falls. */
	Scene Lying(float a_turn, const Vec3& a_cape = { 0.0f, -1.0f, 0.0f })
	{
		Scene scene;
		scene.room = Turned({ { { { -60.0f, -80.0f, 0.0f }, { 20.0f, 80.0f, 40.0f } } } }, a_turn);
		scene.body = { MakeDefaultCapsule({ 0.0f, 40.0f, 51.0f }, { 0.0f, -10.0f, 51.0f }, 9.0f, 0) };
		scene.poseAt = [a_cape](float) { return Pose{ { 0.0f, 42.0f, 50.0f }, a_cape }; };
		return scene;
	}

	/** @brief Someone standing in front of a seat who sits down over a second. */
	Scene SittingDown(const Room& a_room)
	{
		Scene scene{ .room = a_room, .body = Sitter(), .atSeat = true };
		scene.poseAt = [](float a_seconds) {
			const float part = std::clamp(a_seconds - 0.5f, 0.0f, 1.0f);
			const float left = 1.0f - part * part * (3.0f - 2.0f * part);
			const Vec3 moved{ 0.0f, 36.0f * left, 38.0f * left };
			return Pose{ .shoulders = kSitting.shoulders + moved, .body = moved };
		};
		return scene;
	}

	/** @brief Someone who walks up to a seat, turns their back to it in a_turning seconds, which swings the cape out, and sits down. */
	Scene TurningToSit(const Room& a_room, float a_turning)
	{
		Scene scene{ .room = a_room, .body = Sitter(), .seatedFrom = 1.4f + a_turning, .atSeat = true, .turnsBack = true };
		scene.poseAt = [a_turning](float a_seconds) {
			const auto ease = [](float a_part) { a_part = std::clamp(a_part, 0.0f, 1.0f); return a_part * a_part * (3.0f - 2.0f * a_part); };
			const float walked = std::clamp(a_seconds / 0.8f, 0.0f, 1.0f), sat = ease((a_seconds - 0.6f - a_turning) / 0.8f);
			const Vec3 moved{ 0.0f, 36.0f * (1.0f - sat) + 70.0f * (1.0f - walked), 38.0f * (1.0f - sat) };
			return Pose{ .shoulders = kSitting.shoulders + moved, .body = moved, .facing = std::numbers::pi_v<float> * (1.0f - ease((a_seconds - 0.6f) / a_turning)) };
		};
		return scene;
	}

	/** @brief Someone who walks up a flight of stairs along +y and stops on top. */
	Scene Climbing(float a_turn)
	{
		Scene scene;
		for (int step = 0; step < 8; ++step)
			scene.room.boxes.push_back({ { -60.0f, 30.0f + 20.0f * static_cast<float>(step), 0.0f }, { 60.0f, 1000.0f, 12.0f * static_cast<float>(step + 1) } });
		scene.room = Turned(scene.room, a_turn);
		scene.body = { MakeDefaultCapsule({ 0.0f, 0.0f, 60.0f }, { 0.0f, 0.0f, 112.0f }, 10.0f, 0) };
		scene.poseAt = [](float a_seconds) {
			const float along = std::min(90.0f * a_seconds, 260.0f);
			const float up = std::clamp((along - 20.0f) * 0.6f, 0.0f, 96.0f);
			return Pose{ .shoulders = { 0.0f, along - 12.0f, up + 112.0f }, .body = { 0.0f, along, up } };
		};
		return scene;
	}

	void Print(const std::string& a_name, const Draped& a_draped)
	{
		std::cout << std::format("{:24} z {:6.1f}..{:5.1f} behind {:5.1f} to {:6.1f} rest {:6.1f} top {:5.0f} over {:5.1f} strain {:.2f} rays {:4} then {:3}/s, {} restless, {} past\n", a_name, a_draped.lowest,
			a_draped.highest, a_draped.farthestBehind, a_draped.behindLowest > 1.0e8f ? -1.0f : a_draped.behindLowest, a_draped.restSpeed, a_draped.topSpeed, a_draped.topHeight, a_draped.strain, a_draped.rays, a_draped.raysLastSecond, a_draped.restless, a_draped.past);
	}

	/** @brief Steps every scene on its own thread and returns the results in order. */
	std::vector<std::pair<std::string, Draped>> DrapeAll(const std::vector<std::pair<std::string, Scene>>& a_scenes)
	{
		std::vector<std::future<Draped>> running;
		for (const auto& [name, scene] : a_scenes)
			running.push_back(std::async(std::launch::async, [&scene] { return Drape(scene); }));
		std::vector<std::pair<std::string, Draped>> results;
		for (std::size_t index = 0; index < running.size(); ++index)
			results.emplace_back(a_scenes[index].first, running[index].get());
		return results;
	}
}

TEST_CASE("The ground runs straight between heights and level past its edge", "[smpphysics][ground]")
{
	GroundHeights ground;
	ground.originX = 10.0f;
	ground.originY = -20.0f;
	for (int y = 0; y < kGroundSide; ++y) {
		for (int x = 0; x < kGroundSide; ++x)
			ground.heights[static_cast<std::size_t>(y * kGroundSide + x)] = 4.0f * static_cast<float>(x);
	}
	Vec3 outward{};
	const Vec3 slope = Normalized(Vec3{ -4.0f / kGroundSpacing, 0.0f, 1.0f });
	CHECK(GroundDistance(ground, { 10.0f + 2.5f * kGroundSpacing, 0.0f, 15.0f }, outward) == Approx(5.0f * slope.z));
	CHECK(Length(outward - slope) < 1.0e-5f);
	CHECK(GroundDistance(ground, { -500.0f, 0.0f, 3.0f }, outward) == Approx(3.0f));
	CHECK(Length(outward - kUp) < 1.0e-5f);
	CHECK(GroundDistance(ground, { 5000.0f, 900.0f, 60.0f }, outward) == Approx(-4.0f));
	CHECK(Length(outward - kUp) < 1.0e-5f);
}

namespace
{
	/** @brief Updates a grid over a room for some seconds and returns how many rays the last second took. */
	int Settle(GroundGrid& a_grid, const Room& a_room, const Vec3& a_centre, float a_seconds = 3.0f)
	{
		int rays = 0;
		const int frames = static_cast<int>(a_seconds / kFrameTime);
		for (int frame = 0; frame < frames; ++frame) {
			const int cast = a_grid.Update(a_centre, a_room.at.z, kFrameTime, [&](const Vec3& a_from) { return a_room.Below(a_from); });
			rays += frame >= frames - 60 ? cast : 0;
		}
		return rays;
	}

	float HeightAt(const GroundGrid& a_grid, const Vec3& a_point)
	{
		REQUIRE(a_grid.Ground());
		Vec3 outward{};
		const float distance = GroundDistance(*a_grid.Ground(), { a_point.x, a_point.y, 1000.0f }, outward);
		return 1000.0f - distance / outward.z;
	}
}

TEST_CASE("The ground under a claim at rest finds a chair back thinner than the grid, whichever way it is turned", "[smpphysics][ground]")
{
	const float turn = GENERATE(0.0f, 0.4f, 0.785f, 1.571f);
	INFO("turn " << turn);
	const Room room = Turned(Chair(60.0f, 4.0f), turn);
	GroundGrid grid;
	const int rays = Settle(grid, room, room.ToRoom({ 0.0f, -14.0f, 100.0f }));
	CHECK(HeightAt(grid, room.ToRoom({ 0.0f, 5.0f, 0.0f })) - kFloor == Approx(31.0f).margin(0.01f));
	float ridge = 0.0f;
	for (float y = -26.0f; y <= -10.0f; y += 0.5f)
		ridge = std::max(ridge, HeightAt(grid, room.ToRoom({ 0.0f, y, 0.0f })) - kFloor);
	CHECK(ridge > 50.0f);
	CHECK(ridge < 61.0f);
	CHECK(HeightAt(grid, room.ToRoom({ 0.0f, -45.0f, 0.0f })) - kFloor == Approx(0.0f).margin(0.01f));
	CHECK(rays <= 25);
}

TEST_CASE("A claim on level ground casts one ray per second height and then only checks them", "[smpphysics][ground]")
{
	GroundGrid grid;
	const Room room;
	int first = 0;
	for (int frame = 0; frame < 6; ++frame) {
		const int cast = grid.Update({ 3.0f, 5.0f, 100.0f }, 0.0f, kFrameTime, [&](const Vec3& a_from) { return room.Below(a_from); });
		CHECK(cast <= 16);
		REQUIRE(grid.Ground());
		CHECK(std::ranges::max(grid.Ground()->heights) == Approx(0.0f).margin(0.01f));
		CHECK(std::ranges::min(grid.Ground()->heights) == Approx(0.0f).margin(0.01f));
		first += cast;
	}
	CHECK(first == 81);
	CHECK(Settle(grid, room, { 3.0f, 5.0f, 100.0f }) <= 21);
	int walking = 0;
	for (int frame = 0; frame < 60; ++frame)
		walking = std::max(walking, grid.Update({ 3.0f + 400.0f * static_cast<float>(frame) * kFrameTime, 5.0f, 100.0f }, 0.0f, kFrameTime, [&](const Vec3& a_from) { return room.Below(a_from); }));
	CHECK(walking == 9);
}

TEST_CASE("No ground under a claim leaves none to collide with until a ray meets some", "[smpphysics][ground]")
{
	GroundGrid grid;
	const Vec3 centre{ 0.0f, 0.0f, 100.0f };
	for (int frame = 0; frame < 60; ++frame)
		(void)grid.Update(centre, 0.0f, kFrameTime, [](const Vec3&) { return std::nullopt; });
	CHECK(grid.Ground() == nullptr);
	(void)Settle(grid, {}, centre, 6.0f);
	REQUIRE(grid.Ground() != nullptr);
	CHECK(std::ranges::min(grid.Ground()->heights) == Approx(0.0f).margin(0.01f));
}

TEST_CASE("Ground that appears under a resting claim comes up slowly, and at once for new ground", "[smpphysics][ground]")
{
	GroundGrid grid;
	const Vec3 centre{ 0.0f, 0.0f, 100.0f };
	(void)Settle(grid, {}, centre);
	const Room raised{ { { { -5000.0f, -5000.0f, 0.0f }, { 5000.0f, 5000.0f, 40.0f } } } };
	float before = 0.0f;
	for (int frame = 0; frame < 1200; ++frame) {
		(void)Settle(grid, raised, centre, 1.01f * kFrameTime);
		const float height = grid.Ground()->highest;
		CHECK(height - before <= 150.0f * kFrameTime + 0.01f);
		before = height;
	}
	CHECK(before == Approx(40.0f));
	(void)Settle(grid, raised, { 2000.0f, 0.0f, 100.0f }, 1.01f * kFrameTime);
	CHECK(HeightAt(grid, { 2000.0f, 0.0f, 0.0f }) == Approx(40.0f));
	grid.Restart();
	(void)grid.Update({ 2000.0f, 0.0f, 100.0f }, -20.0f, kFrameTime, [&](const Vec3& a_from) { return raised.Below(a_from); });
	CHECK(grid.Ground()->highest <= -20.0f + 150.0f * kFrameTime + 0.01f);
}

TEST_CASE("Someone who rises far above the ground's old rays has it measured again from there", "[smpphysics][ground]")
{
	const Room table{ { { { -200.0f, -200.0f, 0.0f }, { 200.0f, 200.0f, 60.0f } } } };
	GroundGrid grid;
	(void)Settle(grid, table, { 0.0f, 0.0f, 50.0f });
	CHECK(HeightAt(grid, {}) == Approx(0.0f).margin(0.01f));
	(void)Settle(grid, table, { 0.0f, 0.0f, 110.0f });
	CHECK(HeightAt(grid, {}) == Approx(60.0f));
}

TEST_CASE("A cape comes to rest on furniture and falls past it to the floor", "[smpphysics][ground]")
{
	std::vector<std::pair<std::string, Scene>> scenes;
	for (const float turn : { 0.0f, 0.785f, 1.3f }) {
		const std::string at = std::format(" turned {:.2f}", turn);
		scenes.emplace_back("bench" + at, Sitting(Turned(Bench(), turn)));
		scenes.emplace_back("chair" + at, Sitting(Turned(Chair(60.0f, 4.0f), turn)));
		scenes.emplace_back("sits down" + at, SittingDown(Turned(Chair(60.0f, 4.0f), turn)));
		scenes.emplace_back("lies on a bed" + at, Lying(turn));
		scenes.emplace_back("starts below the bed" + at, Lying(turn, { 0.0f, -0.3f, -0.954f }));
	}
	for (const auto& [name, draped] : DrapeAll(scenes)) {
		INFO(name);
		CHECK(draped.lowest > kThickness - 0.5f);
		CHECK(draped.lowest < 20.0f);
		CHECK(draped.restless <= kMayStir);
		CHECK(draped.topHeight < 20.0f);
		if (name.starts_with("bench") || name.starts_with("chair")) {
			CHECK(draped.behindLowest < 3.0f);
			CHECK(draped.farthestBehind > 25.0f);
		}
	}
}

TEST_CASE("A cape stays in front of a throne's tall back, however its wearer sits down", "[smpphysics][ground]")
{
	std::vector<std::pair<std::string, Scene>> scenes;
	for (const float turn : { 0.0f, 0.3f, 0.785f, 1.3f }) {
		for (const float gap : { 4.0f, 14.0f, 18.0f, 30.0f }) {
			for (Scene scene : { Sitting(Turned(Throne(gap), turn)), SittingDown(Turned(Throne(gap), turn)) }) {
				scene.seatedFrom = scene.poseAt(0.0f).body.y > 0.0f ? 1.5f : 0.0f;
				scene.back = -17.0f - gap;
				scenes.emplace_back(std::format("{:.2f} {}", turn, gap), scene);
			}
		}
		for (const float gap : { 18.0f, 26.0f }) {
			for (const float turning : { 1.2f, 2.0f }) {
				Scene scene = TurningToSit(Turned(Throne(gap), turn), turning);
				scene.back = -17.0f - gap;
				scenes.emplace_back(std::format("turns {} {:.2f} {}", turning, turn, gap), scene);
				scene.room = Turned(ThroneWithArms(gap, 58.0f), turn);
				scenes.emplace_back(std::format("turns between arms {} {:.2f} {}", turning, turn, gap), scene);
			}
		}
	}
	for (const auto& [name, draped] : DrapeAll(scenes)) {
		INFO(name);
		CHECK(draped.past == 0);
		CHECK(draped.topHeight < 30.0f);
		CHECK(draped.highest < 84.0f);
		CHECK(draped.aside < 72.0f);
		CHECK(draped.lowest > kThickness - 0.5f);
		CHECK(draped.restless <= 2 * kMayStir);
	}
}

TEST_CASE("The wall behind a sitter comes up from behind the cape and goes when it is gone", "[smpphysics][ground]")
{
	const Vec3 shoulders{ 5.0f, 7.0f, 100.0f }, behind{ 0.0f, -1.0f, 0.0f };
	const auto distance = [&](const SeatBack& a_back) {
		const auto walls = a_back.Proxies(shoulders);
		return walls.empty() ? -1.0f : shoulders.y - 0.5f * (walls[0].segmentA.y + walls[0].segmentB.y) - walls[0].radius;
	};
	std::optional<float> hit = 30.0f;
	const SeatBack::WallAlong wallAlong = [&](const Vec3&, const Vec3&) { return hit; };
	SeatBack back;
	const SeatBack::SurfaceBelow surfaceBelow = [](const Vec3&) { return std::optional{ 50.0f }; };
	CHECK(back.Proxies(shoulders).empty());
	CHECK(back.Update(shoulders, behind, 100.0f, kFrameTime, wallAlong, surfaceBelow));
	CHECK(distance(back) > 90.0f);
	CHECK_FALSE(back.Update(shoulders, behind, 100.0f, kFrameTime, wallAlong, surfaceBelow));
	for (int frame = 0; frame < 30; ++frame)
		(void)back.Update(shoulders, behind, 100.0f, kFrameTime, wallAlong, surfaceBelow);
	CHECK(distance(back) == Approx(30.0f).margin(0.01f));
	const std::vector<ExternalProxy> walls = back.Proxies(shoulders);
	REQUIRE(walls.size() == SeatBack::kMostWalls);
	for (const std::size_t side : { std::size_t{ 1 }, std::size_t{ 2 } })
		CHECK(std::fabs(0.5f * (walls[side].segmentA.x + walls[side].segmentB.x) - shoulders.x) - walls[side].radius == Approx(26.0f).margin(0.01f));
	CHECK(back.Ground().value().height == Approx(46.0f));
	CHECK(back.Proxies(shoulders + Vec3{ 300.0f, 0.0f, 0.0f }).empty());
	hit.reset();
	for (int frame = 0; frame < 30; ++frame)
		(void)back.Update(shoulders, behind, 100.0f, kFrameTime, wallAlong, surfaceBelow);
	CHECK(back.Proxies(shoulders).empty());
	CHECK_FALSE(back.Ground());
}

TEST_CASE("Only a seat that reaches up to the wall behind it holds the cape between its arms", "[smpphysics][ground]")
{
	const Vec3 shoulders{ 0.0f, 0.0f, 80.0f }, behind{ 0.0f, -1.0f, 0.0f };
	struct Seat
	{
		std::string name;
		float between{};  ///< The height of the surface between the seat and the wall.
		float halfWide{};
		std::optional<float> arm;
		bool holds{};
	};
	for (const Seat& seat : { Seat{ "chair before a house wall", 65.0f, 60.0f, {}, false }, Seat{ "stool before a house wall", 0.0f, 60.0f, {}, false }, Seat{ "stool against a wall", 31.0f, 12.0f, {}, false },
			 Seat{ "stool against a wall in a narrow room", 31.0f, 12.0f, 60.0f, false }, Seat{ "bench against a wall", 31.0f, 60.0f, {}, true }, Seat{ "narrow throne", 31.0f, 12.0f, 24.0f, true } }) {
		INFO(seat.name);
		SeatBack back;
		CHECK(back.Update(
			shoulders, behind, 100.0f, kFrameTime, [&](const Vec3& a_from, const Vec3& a_direction) { return a_direction.y < -0.5f ? std::optional{ 40.0f } : a_from.z < 41.0f ? seat.arm :
			                                                                                                                                                                     std::nullopt; },
			[&](const Vec3& a_from) { return std::optional{ std::fabs(a_from.x) > seat.halfWide ? 0.0f : a_from.y > 0.0f ? 31.0f :
																														   seat.between }; }));
		CHECK(back.Proxies(shoulders).size() == (seat.holds ? 3 : 1));
		CHECK(back.Ground().has_value() == seat.holds);
	}
}

TEST_CASE("The graphics card's cape hangs over a chair as the CPU's does", "[smpphysics][ground][gpu]")
{
	ContactGpuTest::ComPtr<ID3D11Device> device;
	ContactGpuTest::ComPtr<ID3D11DeviceContext> context;
	const D3D_FEATURE_LEVEL level = D3D_FEATURE_LEVEL_11_0;
	REQUIRE(D3D11CreateDevice(nullptr, D3D_DRIVER_TYPE_WARP, nullptr, 0, &level, 1, D3D11_SDK_VERSION, device.GetAddressOf(), nullptr, context.GetAddressOf()) == S_OK);
	globals::d3d::device = device.Get();
	globals::d3d::context = context.Get();
	Util::SetShaderRoot(std::filesystem::path(SMPPHYSICS_SHADER_DIR).wstring());
	Util::SetShaderCacheDir(TestShaderCacheDir());

	const Room room = Chair(60.0f, 4.0f);
	GroundGrid grid;
	(void)Settle(grid, room, { 0.0f, -14.0f, 100.0f });
	ClothSolverMesh mesh = BuildHangingSheet(6, 12, 6.0f, 1.0f, 0.0f);
	for (ClothParticle& particle : mesh.particles) {
		particle.position = Vec3{ particle.position.x - 13.0f, particle.position.y + 10.0f, 64.0f };
		particle.previous = particle.position;
		particle.inverseMass = 1.0f;
	}
	std::vector<std::pair<std::uint32_t, Vec3>> pins;
	for (std::uint32_t column = 0; column < 6; ++column) {
		mesh.particles[column].inverseMass = 0.0f;
		pins.emplace_back(column, mesh.particles[column].position);
	}
	ContactGpuTest::Scene scene;
	scene.colliders = { MakeGroundPlane({}, kUp, 0) };
	scene.contactSkin = 0.0f;
	scene.ground = *grid.Ground();
	const ContactGpuTest::ContactSceneGpu contact = ContactGpuTest::BuildContactScene(device.Get(), scene);
	ClothGpuSolver::FrameClaim frame;
	frame.token = 5;
	frame.settings.gravity = { 0.0f, 0.0f, -686.5f };
	frame.settings.damping = 0.5f;
	frame.settings.substeps = 4;
	frame.settings.iterations = 4;
	frame.deltaTime = kFrameTime;
	frame.particleRadius = kThickness;
	frame.treeSlot = 0u;
	frame.pins = &pins;
	const std::vector<Transform> drivers{ Transform{} };
	const ClothContactWorld contacts{ &scene.colliders, &drivers, kThickness, grid.Ground() };
	{
		ClothGpuSolver solver;
		std::string reason;
		INFO("reason: " << reason);
		REQUIRE(solver.AddClaim(5, mesh, reason));
		for (int step = 0; step < 30; ++step) {
			REQUIRE(solver.Dispatch({ frame }, contact.contact));
			StepCloth(mesh, frame.settings, kFrameTime, ClothSolveMode::Colored, &contacts, &pins);
		}
		std::vector<ClothGpu::Particle> particles;
		REQUIRE(solver.ReadParticles(5, particles));
		REQUIRE(particles.size() == mesh.particles.size());
		float worst = 0.0f;
		int touching = 0;
		Vec3 outward{};
		for (std::size_t index = 0; index < particles.size(); ++index) {
			const Vec3 position{ particles[index].position[0], particles[index].position[1], particles[index].position[2] };
			worst = std::max(worst, Length(position - mesh.particles[index].position));
			touching += GroundDistance(*grid.Ground(), position, outward) < kThickness + 0.1f ? 1 : 0;
		}
		CHECK(worst < 0.05f);
		CHECK(touching > 5);
	}
	globals::d3d::device = nullptr;
	globals::d3d::context = nullptr;
}

TEST_CASE("Probe: how a cape rests on furniture of all kinds, at every angle", "[.][ground-lab]")
{
	std::vector<std::pair<std::string, Scene>> scenes;
	Scene today = Sitting(Bench());
	today.flat = true;
	scenes.emplace_back("flat plane", today);
	for (const float turn : { 0.0f, 0.3f, 0.785f, 1.3f }) {
		const std::string at = std::format(" {:.2f}", turn);
		scenes.emplace_back("bench" + at, Sitting(Turned(Bench(), turn)));
		scenes.emplace_back("chair 60/4" + at, Sitting(Turned(Chair(60.0f, 4.0f), turn)));
		scenes.emplace_back("chair 75/2" + at, Sitting(Turned(Chair(75.0f, 2.0f), turn)));
		scenes.emplace_back("throne" + at, Sitting(Turned(Chair(142.0f, 10.0f), turn)));
		for (const float gap : { 4.0f, 10.0f, 16.0f, 30.0f }) {
			for (Scene high : { Sitting(Turned(Throne(gap), turn)), SittingDown(Turned(Throne(gap), turn)) }) {
				high.seatedFrom = high.poseAt(0.0f).body.y > 0.0f ? 1.5f : 0.0f;
				high.back = -17.0f - gap;
				scenes.emplace_back(std::format("throne {}{} {:.2f}", gap, high.poseAt(0.0f).body.y > 0.0f ? " down" : "", turn), high);
			}
		}
		for (const float gap : { 10.0f, 18.0f, 26.0f }) {
			for (const float turning : { 0.5f, 0.8f }) {
				Scene turned = TurningToSit(Turned(Throne(gap), turn), turning);
				turned.back = -17.0f - gap;
				scenes.emplace_back(std::format("turns to throne {} {:.1f} {:.2f}", gap, turning, turn), turned);
			}
		}
		scenes.emplace_back("sits down bench" + at, SittingDown(Turned(Bench(), turn)));
		scenes.emplace_back("sits down chair" + at, SittingDown(Turned(Chair(60.0f, 4.0f), turn)));
		scenes.emplace_back("lies on bed" + at, Lying(turn));
		scenes.emplace_back("starts under bed" + at, Lying(turn, { 0.0f, -0.3f, -0.954f }));
		scenes.emplace_back("climbs stairs" + at, Climbing(turn));
	}
	for (const auto& [name, draped] : DrapeAll(scenes))
		Print(name, draped);
}

TEST_CASE("A cape that swung behind a throne is not thrown over its sitter", "[smpphysics][ground]")
{
	// The game says someone is seated only about two seconds after they are in the seat.
	constexpr float kLate = 2.0f;
	std::vector<std::pair<std::string, Scene>> scenes;
	for (const auto& [gap, turning, way] : { std::array{ 9.0f, 1.2f, 0.0f }, std::array{ 9.0f, 1.7f, 0.08f }, std::array{ 14.0f, 1.7f, 0.08f }, std::array{ 18.0f, 1.7f, 0.08f } }) {
		for (const float tall : { 86.0f, 93.0f, 101.0f, 110.0f }) {
			Scene scene = TurningToSit(Turned(ThroneWithArms(gap, 60.0f), way), turning);
			scene.room.boxes[1].high.z = tall;
			scene.back = -17.0f - gap;
			scene.seatedFrom += kLate;
			scene.seconds = 7.0f;
			scenes.emplace_back(std::format("{} behind the shoulders, {} high, turning in {} s", gap, tall, turning), scene);
		}
	}
	for (const auto& [name, draped] : DrapeAll(scenes)) {
		INFO(name);
		CHECK(draped.past == 0);
		CHECK(draped.topHeight < 15.0f);
		CHECK(draped.highest < 86.0f);
	}
}

TEST_CASE("Someone who sits down on a throne sits on their cape, between the armrests", "[smpphysics][ground]")
{
	std::vector<std::pair<std::string, Scene>> scenes;
	for (const float turn : { 0.0f, 0.3f, 0.785f, 1.3f }) {
		for (const float gap : { 9.0f, 14.0f, 22.0f }) {
			for (const float arm : { 41.0f, 58.0f }) {
				Scene scene = TurningToSit(Turned(ThroneWithArms(gap, arm, 3.0f), turn), 1.7f);
				scene.room.boxes[0].low.x = -20.0f;  // The seat stops short of the armrests.
				scene.room.boxes[0].high.x = 20.0f;
				scene.weave = kCoarse;
				scene.back = -17.0f - gap;
				scene.seatedFrom += 2.0f;
				scenes.emplace_back(std::format("{} behind the shoulders, arms {} high, turned {}", gap, arm, turn), scene);
			}
		}
	}
	for (const auto& [name, draped] : DrapeAll(scenes)) {
		INFO(name);
		CHECK(draped.past == 0);
		CHECK(draped.topHeight < 30.0f);
		CHECK(draped.highest < 86.0f);
		CHECK(draped.inside < 1.5f);
		CHECK(draped.widest < 27.0f);
		CHECK(draped.underSitter > 26.0f);
	}
}

TEST_CASE("What rises above the shoulders stops being ground once its wearer sits", "[smpphysics][ground]")
{
	const auto below = [](const Vec3& a_from) { return std::optional{ a_from.z >= 105.0f ? 105.0f : 30.0f }; };
	GroundGrid grid;
	(void)grid.Update({ 0.0f, 0.0f, GroundRayStart(110.0f, true, 0.0f) }, 20.0f, kFrameTime, below);
	for (int frame = 0; frame < 120; ++frame)
		(void)grid.Update({ 0.0f, 0.0f, 110.0f }, 20.0f, kFrameTime, below);
	REQUIRE(grid.Ground());
	CHECK(grid.Ground()->highest == Approx(105.0f));
	for (int frame = 0; frame < 30; ++frame)
		(void)grid.Update({ 0.0f, 0.0f, 90.0f }, 20.0f, kFrameTime, below);
	CHECK(grid.Ground()->highest == Approx(30.0f));
	CHECK(GroundRayStart(14.0f, false, 0.0f) > 14.0f);
}

TEST_CASE("Someone who lies on the ground keeps it under their cape though the game calls them seated", "[smpphysics][ground]")
{
	constexpr float ground = 2.5f, shoulders = 1.7f;
	CHECK_FALSE(SitsUp(shoulders, 0.0f));
	CHECK(SitsUp(82.0f, 0.0f));
	const auto below = [](const Vec3& a_from) { return a_from.z >= ground ? std::optional{ ground } : std::nullopt; };
	GroundGrid grid;
	for (int frame = 0; frame < 180; ++frame) {
		const float height = std::max(shoulders, 90.0f - static_cast<float>(frame));
		(void)grid.Update({ 0.0f, 0.0f, GroundRayStart(height, true, 0.0f) }, 0.0f, kFrameTime, below);
		REQUIRE(grid.Ground());
		if (frame > 30)
			CHECK(std::ranges::min(grid.Ground()->heights) == Approx(ground));
	}
}

// A back above the shoulders holds the cape's pinned edge inside it, which keeps some of the cape stirring.
TEST_CASE("Sitting down on a chair whose thin back is as high as the shoulders does not fling the cape", "[smpphysics][ground]")
{
	std::vector<std::pair<std::string, Scene>> scenes;
	for (const float tall : { 60.0f, 70.0f, 78.0f, 84.0f }) {
		for (const float gap : { 2.0f, 6.0f, 10.0f }) {
			for (const float turn : { 0.0f, 0.3f, 0.785f, 1.3f }) {
				Scene scene = SittingDown(Turned({ { kSeat, { { -18.0f, -15.0f - gap, 0.0f }, { 18.0f, -12.0f - gap, tall } } } }, turn));
				scene.weave = kCoarse;
				scenes.emplace_back(std::format("{} high, {} behind the shoulders, turned {}", tall, gap, turn), scene);
			}
		}
	}
	for (const auto& [name, draped] : DrapeAll(scenes)) {
		INFO(name);
		CHECK(draped.topHeight < 30.0f);
		if (!name.starts_with("84"))
			CHECK(draped.restless <= kMayStir);
	}
}
