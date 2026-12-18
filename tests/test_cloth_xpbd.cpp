// Unit tests for the CPU XPBD cloth reference solver (src/smp/ClothXpbd.h).

#include "smp/ClothXpbd.h"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <utility>
#include <vector>

using namespace SmpPhysics;

namespace
{
	constexpr float kFrameTime = 1.0f / 60.0f;

	ClothSettings HangingSettings()
	{
		ClothSettings settings;
		settings.gravity = { 0.0f, -9.81f, 0.0f };
		settings.wind = {};
		settings.damping = 1.0f;
		settings.substeps = 4;
		settings.iterations = 4;
		return settings;
	}

	void RunFrames(ClothSolverMesh& a_mesh, const ClothSettings& a_settings, int a_frames, ClothSolveMode a_mode)
	{
		for (int frame = 0; frame < a_frames; ++frame)
			StepCloth(a_mesh, a_settings, kFrameTime, a_mode);
	}

	float MeanLowestRowX(const ClothSolverMesh& a_mesh, std::uint32_t a_columns, std::uint32_t a_rows)
	{
		float sum = 0.0f;
		const std::size_t first = static_cast<std::size_t>(a_rows - 1) * a_columns;
		for (std::uint32_t column = 0; column < a_columns; ++column)
			sum += a_mesh.particles[first + column].position.x;
		return sum / static_cast<float>(a_columns);
	}

	bool SameBits(float a_left, float a_right)
	{
		return std::bit_cast<std::uint32_t>(a_left) == std::bit_cast<std::uint32_t>(a_right);
	}

	bool SameBits(const Vec3& a_left, const Vec3& a_right)
	{
		return SameBits(a_left.x, a_right.x) && SameBits(a_left.y, a_right.y) && SameBits(a_left.z, a_right.z);
	}

	void RequireSameParticles(const std::vector<ClothParticle>& a_left, const std::vector<ClothParticle>& a_right)
	{
		REQUIRE(a_left.size() == a_right.size());
		for (std::size_t index = 0; index < a_left.size(); ++index) {
			INFO("particle " << index);
			REQUIRE(SameBits(a_left[index].position, a_right[index].position));
			REQUIRE(SameBits(a_left[index].previous, a_right[index].previous));
			REQUIRE(SameBits(a_left[index].velocity, a_right[index].velocity));
		}
	}
}

TEST_CASE("A hanging sheet settles with tethers and its pinned row stays put", "[smpphysics][clothxpbd]")
{
	const std::uint32_t columns = 8;
	const std::uint32_t rows = 16;
	ClothSolverMesh mesh = BuildHangingSheet(columns, rows, 0.1f, 1.0f, 0.0f);
	std::vector<Vec3> pinned;
	for (std::uint32_t column = 0; column < columns; ++column)
		pinned.push_back(mesh.particles[column].position);

	RunFrames(mesh, HangingSettings(), 300, ClothSolveMode::GaussSeidel);

	REQUIRE(MaxEdgeStrain(mesh) < 0.02f);
	for (std::uint32_t column = 0; column < columns; ++column) {
		INFO("pinned column " << column);
		REQUIRE(mesh.particles[column].position.x == pinned[column].x);
		REQUIRE(mesh.particles[column].position.y == pinned[column].y);
		REQUIRE(mesh.particles[column].position.z == pinned[column].z);
	}
}

TEST_CASE("Tethers reduce how far a hanging sheet stretches", "[smpphysics][clothxpbd]")
{
	const std::uint32_t columns = 8;
	const std::uint32_t rows = 16;
	ClothSolverMesh tethered = BuildHangingSheet(columns, rows, 0.1f, 1.0f, 0.0f);
	ClothSolverMesh untethered = tethered;
	untethered.tethers.clear();

	RunFrames(tethered, HangingSettings(), 300, ClothSolveMode::GaussSeidel);
	RunFrames(untethered, HangingSettings(), 300, ClothSolveMode::GaussSeidel);

	const float tetheredStrain = MaxEdgeStrain(tethered);
	const float untetheredStrain = MaxEdgeStrain(untethered);
	INFO("tethered strain " << tetheredStrain << ", untethered strain " << untetheredStrain);
	REQUIRE(tetheredStrain < untetheredStrain);
}

TEST_CASE("A sheet with no gravity or wind stays exactly at rest", "[smpphysics][clothxpbd]")
{
	ClothSolverMesh mesh = BuildHangingSheet(8, 16, 0.1f, 1.0f, 0.0f);
	const std::vector<ClothParticle> original = mesh.particles;
	ClothSettings settings = HangingSettings();
	settings.gravity = {};
	settings.wind = {};

	RunFrames(mesh, settings, 120, ClothSolveMode::GaussSeidel);
	RequireSameParticles(mesh.particles, original);
	for (const ClothParticle& particle : mesh.particles)
		REQUIRE(Length(particle.velocity) == 0.0f);
}

TEST_CASE("Wind along +X moves the lowest row downwind with bounded strain", "[smpphysics][clothxpbd]")
{
	const std::uint32_t columns = 8;
	const std::uint32_t rows = 16;
	ClothSolverMesh mesh = BuildHangingSheet(columns, rows, 0.1f, 1.0f, 0.0f);
	const float before = MeanLowestRowX(mesh, columns, rows);
	ClothSettings settings = HangingSettings();
	settings.wind = { 5.0f, 0.0f, 0.0f };

	float peakStrain = 0.0f;
	for (int frame = 0; frame < 300; ++frame) {
		StepCloth(mesh, settings, kFrameTime, ClothSolveMode::GaussSeidel);
		peakStrain = std::max(peakStrain, MaxEdgeStrain(mesh));
	}

	const float after = MeanLowestRowX(mesh, columns, rows);
	INFO("mean lowest row x before " << before << ", after " << after << ", peak strain " << peakStrain);
	REQUIRE(after > before);
	REQUIRE(peakStrain < 0.05f);
}

TEST_CASE("Gauss-Seidel and Jacobi settle to the same hanging pose", "[smpphysics][clothxpbd]")
{
	ClothSolverMesh gaussSeidel = BuildHangingSheet(8, 16, 0.1f, 1.0f, 0.0f);
	ClothSolverMesh jacobi = gaussSeidel;
	const ClothSettings settings = HangingSettings();

	RunFrames(gaussSeidel, settings, 480, ClothSolveMode::GaussSeidel);
	RunFrames(jacobi, settings, 480, ClothSolveMode::Jacobi);

	float maxDistance = 0.0f;
	for (std::size_t index = 0; index < gaussSeidel.particles.size(); ++index) {
		const float distance = Length(gaussSeidel.particles[index].position - jacobi.particles[index].position);
		if (distance > maxDistance)
			maxDistance = distance;
	}
	INFO("largest difference " << maxDistance);
	REQUIRE(maxDistance < 0.05f);
}

TEST_CASE("Cloth stepping is deterministic", "[smpphysics][clothxpbd]")
{
	for (const ClothSolveMode mode : { ClothSolveMode::GaussSeidel, ClothSolveMode::Jacobi }) {
		ClothSolverMesh first = BuildHangingSheet(8, 16, 0.1f, 1.0f, 0.0f);
		ClothSolverMesh second = first;
		const ClothSettings settings = HangingSettings();
		RunFrames(first, settings, 60, mode);
		RunFrames(second, settings, 60, mode);
		RequireSameParticles(first.particles, second.particles);
	}
}

TEST_CASE("Invalid cloth input leaves the mesh unchanged", "[smpphysics][clothxpbd]")
{
	ClothSolverMesh mesh = BuildHangingSheet(4, 4, 0.1f, 1.0f, 0.0f);
	const std::vector<ClothParticle> original = mesh.particles;
	const ClothSettings settings = HangingSettings();

	StepCloth(mesh, settings, 0.0f, ClothSolveMode::GaussSeidel);
	RequireSameParticles(mesh.particles, original);

	StepCloth(mesh, settings, -kFrameTime, ClothSolveMode::GaussSeidel);
	RequireSameParticles(mesh.particles, original);

	ClothSettings noSubsteps = settings;
	noSubsteps.substeps = 0;
	StepCloth(mesh, noSubsteps, kFrameTime, ClothSolveMode::GaussSeidel);
	RequireSameParticles(mesh.particles, original);

	ClothSolverMesh badEdge = mesh;
	badEdge.edges.back().a = static_cast<std::uint32_t>(badEdge.particles.size());
	StepCloth(badEdge, settings, kFrameTime, ClothSolveMode::GaussSeidel);
	RequireSameParticles(badEdge.particles, original);

	ClothSolverMesh badTether = mesh;
	badTether.tethers.back().anchor = static_cast<std::uint32_t>(badTether.particles.size());
	StepCloth(badTether, settings, kFrameTime, ClothSolveMode::GaussSeidel);
	RequireSameParticles(badTether.particles, original);
}

TEST_CASE("Building a hanging sheet counts edges and pins the top row", "[smpphysics][clothxpbd]")
{
	for (const auto& [columns, rows] : { std::pair{ 4u, 5u }, std::pair{ 8u, 16u } }) {
		ClothSolverMesh mesh = BuildHangingSheet(columns, rows, 0.1f, 2.0f, 0.25f);
		REQUIRE(mesh.particles.size() == static_cast<std::size_t>(columns) * rows);
		const std::size_t expectedEdges = (columns - 1u) * rows + columns * (rows - 1u) + 2u * (columns - 1u) * (rows - 1u);
		REQUIRE(mesh.edges.size() == expectedEdges);
		REQUIRE(mesh.tethers.size() == static_cast<std::size_t>(columns) * rows);
		for (std::uint32_t column = 0; column < columns; ++column) {
			REQUIRE(mesh.particles[column].inverseMass == 0.0f);
			REQUIRE(mesh.particles[columns + column].inverseMass == 2.0f);
		}
	}
}
