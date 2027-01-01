// Unit tests for the CPU XPBD cloth reference solver (src/smp/ClothXpbd.h).

#include "smp/ClothXpbd.h"

#include <catch2/catch_approx.hpp>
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
		settings.damping = 0.632f;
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

	ClothSolverMesh HangingChain(std::uint32_t a_particles, float a_compliance, float a_inverseMass = 1.0f)
	{
		ClothSolverMesh mesh;
		for (std::uint32_t index = 0; index < a_particles; ++index) {
			ClothParticle particle;
			particle.position = { 0.0f, -0.1f * static_cast<float>(index), 0.0f };
			particle.previous = particle.position;
			particle.inverseMass = index == 0 ? 0.0f : a_inverseMass;
			particle.windFactor = 1.0f;
			mesh.particles.push_back(particle);
			if (index > 0)
				mesh.edges.push_back({ index - 1, index, 0.1f, a_compliance });
		}
		return mesh;
	}

	ClothSettings ChainSettings()
	{
		ClothSettings settings;
		settings.gravity = { 0.0f, -9.81f, 0.0f };
		settings.wind = {};
		settings.damping = 0.632f;
		settings.substeps = 8;
		settings.iterations = 4;
		return settings;
	}

	float ChainStretch(const ClothSolverMesh& a_mesh)
	{
		float restLength = 0.0f;
		for (const ClothEdge& edge : a_mesh.edges)
			restLength += edge.restLength;
		const std::size_t last = a_mesh.particles.size() - 1;
		return Length(a_mesh.particles[last].position - a_mesh.particles[0].position) - restLength;
	}

	bool AllFinite(const ClothSolverMesh& a_mesh)
	{
		for (const ClothParticle& particle : a_mesh.particles) {
			if (!std::isfinite(particle.position.x) || !std::isfinite(particle.position.y) || !std::isfinite(particle.position.z))
				return false;
			if (!std::isfinite(particle.velocity.x) || !std::isfinite(particle.velocity.y) || !std::isfinite(particle.velocity.z))
				return false;
		}
		return true;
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

TEST_CASE("A lift carries a resting sheet with its pins without giving it speed", "[smpphysics][clothxpbd]")
{
	ClothSolverMesh mesh;
	ClothParticle pinned;
	pinned.inverseMass = 0.0f;
	ClothParticle hanging;
	hanging.position = { 0.0f, 0.0f, -10.0f };
	hanging.inverseMass = 1.0f;
	mesh.particles = { pinned, hanging };
	const std::vector<std::pair<std::uint32_t, Vec3>> pins{ { 0u, Vec3{ 0.0f, 0.0f, 20.0f } } };
	ClothSettings settings;
	settings.substeps = 1;
	settings.iterations = 1;
	settings.lift = { 0.0f, 0.0f, 20.0f };
	StepCloth(mesh, settings, 1.0f / 60.0f, ClothSolveMode::GaussSeidel, nullptr, &pins);
	CHECK(mesh.particles[1].position.z == Catch::Approx(10.0f));
	CHECK(Length(mesh.particles[1].velocity) == Catch::Approx(0.0f).margin(1e-3));
}

TEST_CASE("Wind along +X moves the lowest row downwind with bounded strain", "[smpphysics][clothxpbd]")
{
	const std::uint32_t columns = 8;
	const std::uint32_t rows = 16;
	ClothSolverMesh mesh = BuildHangingSheet(columns, rows, 0.1f, 1.0f, 0.0f);
	const float before = MeanLowestRowX(mesh, columns, rows);
	ClothSettings settings = HangingSettings();
	settings.wind = { 100.0f, 0.0f, 0.0f };
	settings.area = 500.0f;
	settings.mass = 1.0f;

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

TEST_CASE("Cloth damping follows pow(1 - damping, dt) and wind drag stops at wind velocity", "[smpphysics][clothxpbd]")
{
	ClothSolverMesh damped;
	damped.particles.resize(1);
	damped.particles[0].position = { 0.0f, 0.0f, 0.0f };
	damped.particles[0].previous = damped.particles[0].position;
	damped.particles[0].velocity = { 10.0f, 0.0f, 0.0f };
	damped.particles[0].inverseMass = 1.0f;
	ClothSettings dampingSettings;
	dampingSettings.damping = 0.4f;
	dampingSettings.substeps = 1;
	dampingSettings.iterations = 1;
	StepCloth(damped, dampingSettings, 0.25f, ClothSolveMode::GaussSeidel);
	CHECK(damped.particles[0].velocity.x == Catch::Approx(10.0f * ClothDampingFactor(0.4f, 0.25f)));
	CHECK(damped.particles[0].velocity.x == Catch::Approx(10.0f * std::pow(0.6f, 0.25f)));

	ClothSolverMesh following;
	following.particles.resize(1);
	following.particles[0].position = { 0.0f, 0.0f, 0.0f };
	following.particles[0].previous = following.particles[0].position;
	following.particles[0].velocity = { 100.0f, 0.0f, 0.0f };
	following.particles[0].inverseMass = 1.0f;
	following.particles[0].windFactor = 1.0f;
	ClothSettings windSettings;
	windSettings.wind = { 100.0f, 0.0f, 0.0f };
	windSettings.windTime = 0.3f;
	windSettings.area = 10.0f;
	windSettings.mass = 1.0f;
	windSettings.substeps = 1;
	windSettings.iterations = 1;
	StepCloth(following, windSettings, 0.1f, ClothSolveMode::GaussSeidel);
	CHECK(following.particles[0].velocity.x == Catch::Approx(100.0f).margin(1e-3f));
	CHECK(following.particles[0].velocity.y == Catch::Approx(0.0f));
	CHECK(following.particles[0].velocity.z == Catch::Approx(0.0f));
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

TEST_CASE("AddBendEdges adds skip-one edges with doubled rest lengths", "[smpphysics][clothxpbd]")
{
	const float spacing = 0.1f;
	const float compliance = 1e-3f;
	for (const auto& [columns, rows] : { std::pair{ 4u, 5u }, std::pair{ 6u, 3u }, std::pair{ 2u, 5u }, std::pair{ 5u, 2u } }) {
		ClothSolverMesh mesh = BuildHangingSheet(columns, rows, spacing, 1.0f, 0.0f);
		const std::size_t before = mesh.edges.size();
		const std::size_t expectedAdded = (columns >= 3 ? static_cast<std::size_t>(columns - 2) * rows : 0u) + (rows >= 3 ? static_cast<std::size_t>(columns) * (rows - 2) : 0u);
		AddBendEdges(mesh, columns, rows, compliance);
		REQUIRE(mesh.edges.size() == before + expectedAdded);
		for (std::size_t index = before; index < mesh.edges.size(); ++index) {
			const ClothEdge& edge = mesh.edges[index];
			INFO("bend edge " << index << " for " << columns << "x" << rows);
			REQUIRE(edge.a < mesh.particles.size());
			REQUIRE(edge.b < mesh.particles.size());
			REQUIRE(std::fabs(edge.restLength - 2.0f * spacing) < 1e-5f);
			REQUIRE(edge.compliance == compliance);
			const std::size_t rowA = edge.a / columns;
			const std::size_t columnA = edge.a % columns;
			const std::size_t rowB = edge.b / columns;
			const std::size_t columnB = edge.b % columns;
			REQUIRE(((rowA == rowB && columnB == columnA + 2) || (columnA == columnB && rowB == rowA + 2)));
		}
	}
}

TEST_CASE("AddBendEdges leaves a mismatched mesh unchanged", "[smpphysics][clothxpbd]")
{
	ClothSolverMesh mesh = BuildHangingSheet(4, 5, 0.1f, 1.0f, 0.0f);
	const ClothSolverMesh original = mesh;
	AddBendEdges(mesh, 5, 5, 1e-3f);
	REQUIRE(mesh.edges.size() == original.edges.size());
	for (std::size_t index = 0; index < mesh.edges.size(); ++index) {
		INFO("edge " << index);
		REQUIRE(mesh.edges[index].a == original.edges[index].a);
		REQUIRE(mesh.edges[index].b == original.edges[index].b);
		REQUIRE(SameBits(mesh.edges[index].restLength, original.edges[index].restLength));
		REQUIRE(SameBits(mesh.edges[index].compliance, original.edges[index].compliance));
	}
	REQUIRE(mesh.tethers.size() == original.tethers.size());
	for (std::size_t index = 0; index < mesh.tethers.size(); ++index) {
		INFO("tether " << index);
		REQUIRE(mesh.tethers[index].particle == original.tethers[index].particle);
		REQUIRE(mesh.tethers[index].anchor == original.tethers[index].anchor);
		REQUIRE(SameBits(mesh.tethers[index].maxLength, original.tethers[index].maxLength));
	}
	RequireSameParticles(mesh.particles, original.particles);
}

TEST_CASE("ColorClothEdges gives every batch disjoint endpoints", "[smpphysics][clothxpbd]")
{
	const auto checkColoring = [](const ClothSolverMesh& a_mesh) {
		const std::vector<std::vector<std::uint32_t>> batches = ColorClothEdges(a_mesh);
		const std::vector<bool> fixed = ClothFixedParticles(a_mesh);
		std::vector<std::size_t> occurrences(a_mesh.edges.size(), 0);
		for (const std::vector<std::uint32_t>& batch : batches) {
			std::vector<bool> used(a_mesh.particles.size(), false);
			for (const std::uint32_t index : batch) {
				REQUIRE(index < a_mesh.edges.size());
				const ClothEdge& edge = a_mesh.edges[index];
				REQUIRE(edge.a < a_mesh.particles.size());
				REQUIRE(edge.b < a_mesh.particles.size());
				if (!fixed[edge.a]) {
					REQUIRE_FALSE(used[edge.a]);
					used[edge.a] = true;
				}
				if (edge.b != edge.a && !fixed[edge.b]) {
					REQUIRE_FALSE(used[edge.b]);
					used[edge.b] = true;
				}
				++occurrences[index];
			}
		}
		for (std::size_t index = 0; index < a_mesh.edges.size(); ++index) {
			const ClothEdge& edge = a_mesh.edges[index];
			const bool inRange = edge.a < a_mesh.particles.size() && edge.b < a_mesh.particles.size();
			INFO("edge " << index);
			REQUIRE(occurrences[index] == (inRange && !(fixed[edge.a] && fixed[edge.b]) ? 1u : 0u));
		}
		return batches.size();
	};

	ClothSolverMesh grid = BuildHangingSheet(6, 5, 0.1f, 1.0f, 0.0f);
	grid.edges.push_back({ static_cast<std::uint32_t>(grid.particles.size()), 1, 0.1f, 0.0f });
	grid.edges.push_back({ 0, static_cast<std::uint32_t>(grid.particles.size() + 3), 0.1f, 0.0f });
	checkColoring(grid);

	ClothSolverMesh star;
	const std::uint32_t leaves = 70;
	star.particles.resize(leaves + 1);
	for (ClothParticle& particle : star.particles)
		particle.inverseMass = 1.0f;
	for (std::uint32_t leaf = 1; leaf <= leaves; ++leaf) {
		star.particles[leaf].position = { static_cast<float>(leaf), 0.0f, 0.0f };
		star.edges.push_back({ 0, leaf, 1.0f, 0.0f });
	}
	star.edges.push_back({ 0, leaves + 1, 1.0f, 0.0f });
	const std::size_t starBatches = checkColoring(star);
	INFO("star batches " << starBatches);
	REQUIRE(starBatches >= leaves);
}

TEST_CASE("Edges between fixed particles are left out and a fixed particle never splits a batch", "[smpphysics][clothxpbd]")
{
	ClothSolverMesh mesh = BuildHangingSheet(8, 6, 0.1f, 1.0f, 0.0f);
	for (std::uint32_t index = 0; index < 8u * 3u; ++index)
		mesh.particles[index].inverseMass = 0.0f;
	std::size_t dead = 0;
	for (const ClothEdge& edge : mesh.edges) {
		if (mesh.particles[edge.a].inverseMass == 0.0f && mesh.particles[edge.b].inverseMass == 0.0f)
			++dead;
	}
	REQUIRE(dead > 0);
	std::size_t scheduled = 0;
	for (const std::vector<std::uint32_t>& batch : ColorClothEdges(mesh))
		scheduled += batch.size();
	REQUIRE(scheduled == mesh.edges.size() - dead);

	ClothSolverMesh fan;
	fan.particles.resize(41);
	for (std::uint32_t leaf = 1; leaf <= 40; ++leaf)
		fan.particles[leaf].inverseMass = 1.0f;
	for (std::uint32_t leaf = 1; leaf <= 40; ++leaf)
		fan.edges.push_back({ 0, leaf, 1.0f, 0.0f });
	REQUIRE(ColorClothEdges(fan).size() == 1);
}

TEST_CASE("A hanging chain's stretch matches the XPBD compliance closed form", "[smpphysics][clothxpbd]")
{
	const float compliance = 1e-4f;
	const float gravity = 9.81f;
	const float inverseMass = 2.0f;
	ClothSettings settings;
	settings.gravity = { 0.0f, -gravity, 0.0f };
	settings.wind = {};
	settings.damping = 0.865f;
	settings.substeps = 8;
	settings.iterations = 8;
	constexpr int kFrames = 900;
	const float expected = compliance * gravity / inverseMass;

	ClothSolverMesh single = HangingChain(2, compliance, inverseMass);
	RunFrames(single, settings, kFrames, ClothSolveMode::GaussSeidel);
	REQUIRE(AllFinite(single));
	const float singleStretch = Length(single.particles[1].position - single.particles[0].position) - single.edges[0].restLength;
	INFO("single stretch " << singleStretch << ", expected " << expected);
	REQUIRE(std::fabs(singleStretch - expected) < 0.05f * expected);

	ClothSolverMesh chain = HangingChain(3, compliance, inverseMass);
	RunFrames(chain, settings, kFrames, ClothSolveMode::GaussSeidel);
	REQUIRE(AllFinite(chain));
	const float topStretch = Length(chain.particles[1].position - chain.particles[0].position) - chain.edges[0].restLength;
	const float lowerStretch = Length(chain.particles[2].position - chain.particles[1].position) - chain.edges[1].restLength;
	INFO("top stretch " << topStretch << ", lower stretch " << lowerStretch << ", expected " << expected);
	REQUIRE(std::fabs(topStretch - 2.0f * expected) < 0.05f * 2.0f * expected);
	REQUIRE(std::fabs(lowerStretch - expected) < 0.05f * expected);
}

TEST_CASE("A compliant hanging chain stretches under gravity", "[smpphysics][clothxpbd]")
{
	ClothSolverMesh rigid = HangingChain(2, 0.0f);
	ClothSolverMesh compliant = HangingChain(2, 1e-4f);
	const ClothSettings settings = ChainSettings();

	RunFrames(rigid, settings, 240, ClothSolveMode::GaussSeidel);
	RunFrames(compliant, settings, 240, ClothSolveMode::GaussSeidel);

	const float rigidStretch = ChainStretch(rigid);
	const float compliantStretch = ChainStretch(compliant);
	INFO("rigid stretch " << rigidStretch << ", compliant stretch " << compliantStretch);
	REQUIRE(AllFinite(compliant));
	REQUIRE(AllFinite(rigid));
	REQUIRE(std::fabs(rigidStretch) < 1e-5f);
	REQUIRE(compliantStretch > 1e-4f);
	REQUIRE(compliantStretch > rigidStretch);
}

TEST_CASE("More iterations do not stretch a compliant chain further", "[smpphysics][clothxpbd]")
{
	const auto stretchFor = [](std::uint32_t a_particles, std::uint32_t a_iterations) {
		ClothSolverMesh mesh = HangingChain(a_particles, 1e-4f);
		ClothSettings settings = ChainSettings();
		settings.iterations = a_iterations;
		RunFrames(mesh, settings, 240, ClothSolveMode::GaussSeidel);
		REQUIRE(AllFinite(mesh));
		return ChainStretch(mesh);
	};
	const float pair1 = stretchFor(2, 1);
	const float pair4 = stretchFor(2, 4);
	const float pair8 = stretchFor(2, 8);
	INFO("two-particle stretch iterations 1: " << pair1 << ", 4: " << pair4 << ", 8: " << pair8);
	REQUIRE(pair8 <= pair4 + 1e-7f);
	REQUIRE(pair4 <= pair1 + 1e-7f);

	const float chain1 = stretchFor(3, 1);
	const float chain4 = stretchFor(3, 4);
	const float chain8 = stretchFor(3, 8);
	INFO("three-particle stretch iterations 1: " << chain1 << ", 4: " << chain4 << ", 8: " << chain8);
	REQUIRE(chain8 <= chain4 + 1e-7f);
	REQUIRE(chain4 <= chain1 + 1e-7f);
	REQUIRE(std::fabs(chain8 - chain4) < std::fabs(chain4 - chain1));
}

TEST_CASE("A banner-sized sheet with bend edges stays stable under wind in both modes", "[smpphysics][clothxpbd]")
{
	const std::uint32_t columns = 12;
	const std::uint32_t rows = 40;
	for (const ClothSolveMode mode : { ClothSolveMode::GaussSeidel, ClothSolveMode::Colored }) {
		ClothSolverMesh mesh = BuildHangingSheet(columns, rows, 0.05f, 1.0f, 0.0f);
		AddBendEdges(mesh, columns, rows, 1e-3f);
		std::vector<Vec3> pinned;
		for (std::uint32_t column = 0; column < columns; ++column)
			pinned.push_back(mesh.particles[column].position);

		ClothSettings settings;
		settings.gravity = { 0.0f, -9.81f, 0.0f };
		settings.wind = { 100.0f, 0.0f, 0.0f };
		settings.area = 250.0f;
		settings.mass = 1.0f;
		settings.damping = 0.393f;
		settings.substeps = 16;
		settings.iterations = 1;

		float peakStrain = 0.0f;
		for (int frame = 0; frame < 600; ++frame) {
			StepCloth(mesh, settings, kFrameTime, mode);
			peakStrain = std::max(peakStrain, MaxEdgeStrain(mesh));
		}

		INFO("mode " << (mode == ClothSolveMode::GaussSeidel ? "GaussSeidel" : "Colored") << ", peak strain " << peakStrain);
		REQUIRE(peakStrain < 0.05f);
		REQUIRE(AllFinite(mesh));
		for (std::uint32_t column = 0; column < columns; ++column) {
			INFO("pinned column " << column);
			REQUIRE(mesh.particles[column].position.x == pinned[column].x);
			REQUIRE(mesh.particles[column].position.y == pinned[column].y);
			REQUIRE(mesh.particles[column].position.z == pinned[column].z);
		}
	}
}

TEST_CASE("Colored batches converge like Gauss-Seidel where Jacobi averaging does not", "[smpphysics][clothxpbd]")
{
	const std::uint32_t columns = 12;
	const std::uint32_t rows = 40;
	const auto peak = [&](ClothSolveMode a_mode) {
		ClothSolverMesh mesh = BuildHangingSheet(columns, rows, 0.05f, 1.0f, 0.0f);
		AddBendEdges(mesh, columns, rows, 1e-3f);
		ClothSettings settings;
		settings.gravity = { 10.0f, -9.81f, 0.0f };
		settings.wind = {};
		settings.area = 0.0f;
		settings.mass = 0.0f;
		settings.damping = 0.393f;
		settings.substeps = 16;
		settings.iterations = 1;
		float worst = 0.0f;
		for (int frame = 0; frame < 300; ++frame) {
			StepCloth(mesh, settings, kFrameTime, a_mode);
			worst = std::max(worst, MaxEdgeStrain(mesh));
		}
		return worst;
	};
	const float colored = peak(ClothSolveMode::Colored);
	const float jacobi = peak(ClothSolveMode::Jacobi);
	INFO("colored " << colored << ", jacobi " << jacobi);
	REQUIRE(colored < 0.05f);
	REQUIRE(colored * 4.0f < jacobi);
}

TEST_CASE("A swing holds a free particle within its radius of the target", "[smpphysics][clothxpbd]")
{
	ClothSolverMesh mesh = BuildHangingSheet(3, 3, 0.1f, 1.0f, 0.0f);
	constexpr std::uint32_t bottomMiddle = 7;
	const Vec3 target = mesh.particles[bottomMiddle].position;
	constexpr float radius = 0.001f;
	const std::vector<ClothSwing> swings{ { bottomMiddle, target, radius } };
	ClothSettings settings = HangingSettings();
	settings.gravity = { 981.0f, 0.0f, 0.0f };
	for (int frame = 0; frame < 60; ++frame)
		StepCloth(mesh, settings, kFrameTime, ClothSolveMode::GaussSeidel, nullptr, nullptr, &swings);
	CHECK(Length(mesh.particles[bottomMiddle].position - target) <= radius + 1e-5f);

	ClothSolverMesh unlimited = BuildHangingSheet(3, 3, 0.1f, 1.0f, 0.0f);
	for (int frame = 0; frame < 60; ++frame)
		StepCloth(unlimited, settings, kFrameTime, ClothSolveMode::GaussSeidel);
	CHECK(Length(unlimited.particles[bottomMiddle].position - target) > 5.0f * radius);
}

TEST_CASE("A particle carried by a moving target leaves at the target's speed", "[smpphysics][clothxpbd]")
{
	const auto leavingSpeed = [](bool a_smooth) {
		ClothSolverMesh mesh;
		mesh.particles.resize(1);
		mesh.particles[0].inverseMass = 1.0f;
		ClothSettings settings;
		settings.gravity = {};
		settings.substeps = 4;
		settings.iterations = 4;
		constexpr float perFrame = 2.0f;
		for (int frame = 1; frame <= 5; ++frame) {
			ClothSwing swing{ 0, { perFrame * static_cast<float>(frame), 0.0f, 0.0f }, 0.01f };
			if (a_smooth)
				swing.start = Vec3{ perFrame * static_cast<float>(frame - 1), 0.0f, 0.0f };
			const std::vector<ClothSwing> swings{ swing };
			StepCloth(mesh, settings, kFrameTime, ClothSolveMode::Colored, nullptr, nullptr, &swings);
		}
		return mesh.particles[0].velocity.x * kFrameTime / perFrame;
	};
	CHECK(leavingSpeed(true) == Catch::Approx(1.0f).margin(0.05f));
	CHECK(leavingSpeed(false) < 0.5f);
}

TEST_CASE("Air pressure slows a tilted free sheet's fall by pushing on its face", "[smpphysics][clothxpbd]")
{
	const auto fall = [](float a_airDrag) {
		ClothSolverMesh mesh;
		for (int row = 0; row < 3; ++row) {
			for (int column = 0; column < 3; ++column) {
				ClothParticle particle;
				particle.position = { 3.0f * static_cast<float>(column), 3.0f * static_cast<float>(row), 0.0f };
				particle.previous = particle.position;
				particle.inverseMass = 1.0f;
				mesh.particles.push_back(particle);
			}
		}
		for (std::uint32_t row = 0; row < 2; ++row) {
			for (std::uint32_t column = 0; column < 2; ++column) {
				const std::uint32_t first = row * 3 + column;
				mesh.triangles.push_back({ first, first + 1, first + 3 });
				mesh.triangles.push_back({ first + 1, first + 4, first + 3 });
			}
		}
		ClothSettings settings;
		settings.gravity = { 0.0f, 0.0f, -686.5f };
		settings.substeps = 4;
		settings.iterations = 4;
		settings.airDrag = a_airDrag;
		for (int frame = 0; frame < 30; ++frame)
			StepCloth(mesh, settings, 1.0f / 60.0f, ClothSolveMode::GaussSeidel);
		return mesh.particles[4].position.z;
	};
	const float free = fall(0.0f);
	const float pressed = fall(kClothAirDrag);
	CHECK(free < -80.0f);
	CHECK(pressed > free + 4.0f);
}

TEST_CASE("Cloth that gravity holds past its largest lag comes to rest there instead of circling", "[smpphysics][clothxpbd]")
{
	constexpr std::uint32_t columns = 8;
	constexpr std::uint32_t rows = 24;
	constexpr float spacing = 3.5f;
	const auto run = [&](const Vec3& a_velocity) {
		ClothSolverMesh mesh = BuildHangingSheet(columns, rows, spacing, 1.0f, 0.0f);
		std::vector<std::pair<std::uint32_t, Vec3>> pins;
		for (std::uint32_t index = 0; index < mesh.particles.size(); ++index) {
			ClothParticle& particle = mesh.particles[index];
			particle.position = particle.position + Vec3{ -0.5f * spacing * (columns - 1), 0.0f, 14.0f };
			particle.previous = particle.position;
			particle.velocity = a_velocity;
			if (index < columns) {
				particle.inverseMass = 0.0f;
				pins.emplace_back(index, particle.position);
			}
		}
		ClothSettings settings;
		settings.gravity = { 0.0f, -686.5f, 0.0f };
		settings.substeps = 4;
		settings.iterations = 4;
		settings.facing = { {}, { 1.0f, 0.0f, 0.0f }, a_velocity };
		float speed = 0.0f;
		float hem = 0.0f;
		for (int step = 0; step < 300; ++step) {
			for (auto& [index, target] : pins)
				target = target + a_velocity * kFrameTime;
			StepCloth(mesh, settings, kFrameTime, ClothSolveMode::Colored, nullptr, &pins);
			settings.facing.spine = settings.facing.spine + a_velocity * kFrameTime;
			if (step < 240)
				continue;
			for (std::size_t index = columns; index < mesh.particles.size(); ++index)
				speed += Length(mesh.particles[index].velocity - a_velocity) / static_cast<float>(60 * (mesh.particles.size() - columns));
			hem += mesh.particles.back().position.y / 60.0f;
		}
		INFO("mean speed " << speed << ", hem " << hem);
		CHECK(speed < 60.0f);
		CHECK(hem < -0.8f * spacing * (rows - 1));
	};
	run({});
	run({ 120.0f, 0.0f, -300.0f });
}

TEST_CASE("The pins' rigid motion is recovered as a shift and a small turn", "[smpphysics][clothxpbd]")
{
	ClothSolverMesh mesh;
	std::vector<std::pair<std::uint32_t, Vec3>> pins;
	const Vec3 shift{ 4.0f, -2.0f, 7.0f };
	const Vec3 turn{ 0.0f, 0.02f, 0.0f };
	for (int row = 0; row < 3; ++row) {
		for (int column = 0; column < 5; ++column) {
			ClothParticle particle;
			particle.position = { 3.0f * static_cast<float>(column) + 50.0f, -3.0f * static_cast<float>(row), 10.0f * static_cast<float>(column % 2) };
			mesh.particles.push_back(particle);
			pins.emplace_back(static_cast<std::uint32_t>(mesh.particles.size() - 1), particle.position + shift);
		}
	}
	const ClothFrameMotion still = ComputeClothFrameMotion(mesh, pins);
	REQUIRE(still.shift.x == Catch::Approx(shift.x).margin(1.0e-3f));
	REQUIRE(still.shift.y == Catch::Approx(shift.y).margin(1.0e-3f));
	REQUIRE(still.shift.z == Catch::Approx(shift.z).margin(1.0e-3f));
	REQUIRE(Length(still.turn) == Catch::Approx(0.0f).margin(1.0e-4f));

	for (auto& [index, target] : pins) {
		const ClothFrameMotion probe{ still.center, shift, turn };
		target = mesh.particles[index].position + probe.shift + Cross(probe.turn, mesh.particles[index].position - probe.center);
	}
	const ClothFrameMotion turned = ComputeClothFrameMotion(mesh, pins);
	REQUIRE(turned.turn.y == Catch::Approx(turn.y).margin(1.0e-3f));
}

TEST_CASE("A free particle takes the share of the pins' motion that the settings give it", "[smpphysics][clothxpbd]")
{
	const auto place = [](float a_inheritance) {
		ClothSolverMesh mesh;
		ClothParticle pinned;
		pinned.position = { 0.0f, 0.0f, 0.0f };
		pinned.inverseMass = 0.0f;
		ClothParticle free;
		free.position = { 0.0f, -10.0f, 0.0f };
		free.inverseMass = 1.0f;
		mesh.particles = { pinned, free };
		std::vector<std::pair<std::uint32_t, Vec3>> pins{ { 0u, Vec3{ 20.0f, 0.0f, 0.0f } } };
		ClothSettings settings;
		settings.substeps = 1;
		settings.iterations = 1;
		settings.frameInheritance = a_inheritance;
		StepCloth(mesh, settings, 1.0f / 60.0f, ClothSolveMode::GaussSeidel, nullptr, &pins);
		return mesh.particles[1].position.x;
	};
	REQUIRE(place(1.0f) - place(0.0f) == Catch::Approx(20.0f).margin(1.0e-3f));
	REQUIRE(place(0.5f) - place(0.0f) == Catch::Approx(10.0f).margin(1.0e-3f));
}

TEST_CASE("A particle squeezed between two surfaces settles between them instead of flipping", "[smpphysics][clothxpbd]")
{
	Collider floor;
	floor.type = Collider::Type::Plane;
	floor.driverIndex = 0;
	floor.center = { 0.0f, 0.0f, 0.0f };
	floor.normal = { 0.0f, 0.0f, 1.0f };
	Collider ceiling = floor;
	ceiling.center = { 0.0f, 0.0f, 1.2f };
	ceiling.normal = { 0.0f, 0.0f, -1.0f };
	const std::vector<Collider> colliders{ floor, ceiling };
	const std::vector<Transform> drivers{ Transform{} };
	ClothContactWorld world;
	world.colliders = &colliders;
	world.driverWorld = &drivers;
	world.particleRadius = 1.0f;

	ClothSolverMesh mesh;
	mesh.particles.resize(1);
	mesh.particles[0].position = { 0.0f, 0.0f, 0.5f };
	mesh.particles[0].previous = mesh.particles[0].position;
	mesh.particles[0].inverseMass = 1.0f;
	ClothSettings settings;
	settings.substeps = 4;
	settings.iterations = 1;

	float travelled = 0.0f;
	for (int frame = 0; frame < 120; ++frame) {
		const float before = mesh.particles[0].position.z;
		StepCloth(mesh, settings, kFrameTime, ClothSolveMode::Colored, &world);
		if (frame >= 60)
			travelled += std::abs(mesh.particles[0].position.z - before);
	}

	CHECK(mesh.particles[0].position.z == Catch::Approx(0.6f).margin(0.05f));
	CHECK(travelled < 0.05f);
}

TEST_CASE("Cloth a body overlaps is pushed out of it without being shot into the air", "[smpphysics][clothxpbd]")
{
	Collider body;
	body.type = Collider::Type::Capsule;
	body.driverIndex = 0;
	body.segmentA = { 0.0f, -10.0f, 0.0f };
	body.segmentB = { 0.0f, 10.0f, 0.0f };
	body.radius = 10.0f;
	const std::vector<Collider> colliders{ body };
	const std::vector<Transform> drivers{ Transform{} };
	ClothContactWorld world;
	world.colliders = &colliders;
	world.driverWorld = &drivers;
	world.particleRadius = 1.0f;

	ClothSolverMesh mesh;
	mesh.particles.resize(1);
	mesh.particles[0].position = { 0.0f, 0.0f, 4.0f };
	mesh.particles[0].previous = mesh.particles[0].position;
	mesh.particles[0].inverseMass = 1.0f;
	ClothSettings settings;
	settings.gravity = { 0.0f, 0.0f, -700.0f };
	settings.substeps = 4;
	settings.iterations = 1;

	float highest = 0.0f;
	for (int frame = 0; frame < 60; ++frame) {
		StepCloth(mesh, settings, kFrameTime, ClothSolveMode::Colored, &world);
		highest = std::max(highest, mesh.particles[0].position.z);
	}
	const float reach = body.radius + world.particleRadius;
	const float rise = kClothMaxThrow * kClothMaxThrow / (2.0f * Length(settings.gravity));

	CHECK(highest > reach - 0.5f);
	CHECK(highest < reach + rise + 0.5f);
}
