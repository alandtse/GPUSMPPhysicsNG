// Unit tests for building a cloth solver mesh from a triangle mesh (src/smp/ClothMeshBuild.h).

#include "smp/ClothMeshBuild.h"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

using namespace SmpPhysics;

namespace
{
	constexpr float kFrameTime = 1.0f / 60.0f;

	ClothSourceMesh MakeQuad()
	{
		ClothSourceMesh source;
		source.positions = { { 0.0f, 0.0f, 0.0f }, { 1.0f, 0.0f, 0.0f }, { 1.0f, 1.0f, 0.0f }, { 0.0f, 1.0f, 0.0f } };
		source.triangles = { { 0, 1, 2 }, { 0, 2, 3 } };
		source.pinWeight = { 1.0f, 0.0f, 0.0f, 0.0f };
		return source;
	}

	ClothSourceMesh MakeGrid(std::uint32_t a_columns, std::uint32_t a_rows, float a_spacing)
	{
		ClothSourceMesh source;
		for (std::uint32_t row = 0; row < a_rows; ++row) {
			for (std::uint32_t column = 0; column < a_columns; ++column)
				source.positions.push_back({ static_cast<float>(column) * a_spacing, -static_cast<float>(row) * a_spacing, 0.0f });
		}
		for (std::uint32_t row = 0; row + 1 < a_rows; ++row) {
			for (std::uint32_t column = 0; column + 1 < a_columns; ++column) {
				const std::uint32_t topLeft = row * a_columns + column;
				const std::uint32_t topRight = topLeft + 1;
				const std::uint32_t bottomLeft = topLeft + a_columns;
				const std::uint32_t bottomRight = bottomLeft + 1;
				source.triangles.push_back({ topLeft, topRight, bottomLeft });
				source.triangles.push_back({ topRight, bottomRight, bottomLeft });
			}
		}
		return source;
	}

	const ClothEdge* FindEdge(const ClothSolverMesh& a_mesh, std::uint32_t a_first, std::uint32_t a_second)
	{
		for (const ClothEdge& edge : a_mesh.edges) {
			if ((edge.a == a_first && edge.b == a_second) || (edge.a == a_second && edge.b == a_first))
				return &edge;
		}
		return nullptr;
	}

	bool SameBits(float a_left, float a_right)
	{
		return std::bit_cast<std::uint32_t>(a_left) == std::bit_cast<std::uint32_t>(a_right);
	}

	void RequireSameMesh(const ClothSolverMesh& a_left, const ClothSolverMesh& a_right)
	{
		REQUIRE(a_left.particles.size() == a_right.particles.size());
		for (std::size_t index = 0; index < a_left.particles.size(); ++index) {
			const ClothParticle& left = a_left.particles[index];
			const ClothParticle& right = a_right.particles[index];
			INFO("particle " << index);
			REQUIRE(SameBits(left.position.x, right.position.x));
			REQUIRE(SameBits(left.position.y, right.position.y));
			REQUIRE(SameBits(left.position.z, right.position.z));
			REQUIRE(SameBits(left.previous.x, right.previous.x));
			REQUIRE(SameBits(left.previous.y, right.previous.y));
			REQUIRE(SameBits(left.previous.z, right.previous.z));
			REQUIRE(SameBits(left.velocity.x, right.velocity.x));
			REQUIRE(SameBits(left.velocity.y, right.velocity.y));
			REQUIRE(SameBits(left.velocity.z, right.velocity.z));
			REQUIRE(SameBits(left.inverseMass, right.inverseMass));
			REQUIRE(SameBits(left.windFactor, right.windFactor));
		}
		REQUIRE(a_left.edges.size() == a_right.edges.size());
		for (std::size_t index = 0; index < a_left.edges.size(); ++index) {
			const ClothEdge& left = a_left.edges[index];
			const ClothEdge& right = a_right.edges[index];
			INFO("edge " << index);
			REQUIRE(left.a == right.a);
			REQUIRE(left.b == right.b);
			REQUIRE(SameBits(left.restLength, right.restLength));
			REQUIRE(SameBits(left.compliance, right.compliance));
		}
		REQUIRE(a_left.tethers.size() == a_right.tethers.size());
		for (std::size_t index = 0; index < a_left.tethers.size(); ++index) {
			const ClothTether& left = a_left.tethers[index];
			const ClothTether& right = a_right.tethers[index];
			INFO("tether " << index);
			REQUIRE(left.particle == right.particle);
			REQUIRE(left.anchor == right.anchor);
			REQUIRE(SameBits(left.maxLength, right.maxLength));
		}
	}
}

TEST_CASE("A quad becomes four particles with five structural edges and one bend edge", "[smpphysics][clothbuild]")
{
	const ClothSourceMesh source = MakeQuad();
	const auto checkBendCompliance = [&](float a_bend, float a_expectedCompliance) {
		ClothBuildSettings settings;
		settings.bend = a_bend;
		const ClothBuild build = BuildClothSolverMesh(source, settings);
		REQUIRE(build.ok);
		REQUIRE(build.reason.empty());
		REQUIRE(build.skippedTriangles == 0);
		REQUIRE(build.mesh.particles.size() == 4);
		REQUIRE(build.mesh.edges.size() == 6);
		for (std::uint32_t index = 0; index < 4; ++index) {
			const ClothParticle& particle = build.mesh.particles[index];
			INFO("particle " << index);
			REQUIRE(SameBits(particle.position.x, source.positions[index].x));
			REQUIRE(SameBits(particle.position.y, source.positions[index].y));
			REQUIRE(SameBits(particle.position.z, source.positions[index].z));
			REQUIRE(SameBits(particle.previous.x, source.positions[index].x));
			REQUIRE(SameBits(particle.previous.y, source.positions[index].y));
			REQUIRE(SameBits(particle.previous.z, source.positions[index].z));
			REQUIRE(particle.velocity.x == 0.0f);
			REQUIRE(particle.velocity.y == 0.0f);
			REQUIRE(particle.velocity.z == 0.0f);
		}
		const std::pair<std::uint32_t, std::uint32_t> structural[] = { { 0, 1 }, { 1, 2 }, { 0, 2 }, { 2, 3 }, { 0, 3 } };
		for (const auto& [first, second] : structural) {
			INFO("structural edge " << first << "-" << second);
			const ClothEdge* edge = FindEdge(build.mesh, first, second);
			REQUIRE(edge != nullptr);
			if (!edge)
				continue;
			const float expectedLength = first == 0 && second == 2 ? std::sqrt(2.0f) : 1.0f;
			REQUIRE(edge->compliance == 0.0f);
			REQUIRE(std::fabs(edge->restLength - expectedLength) < 1e-5f);
		}
		const ClothEdge* bendEdge = FindEdge(build.mesh, 1, 3);
		REQUIRE(bendEdge != nullptr);
		if (bendEdge) {
			REQUIRE(std::fabs(bendEdge->restLength - std::sqrt(2.0f)) < 1e-5f);
			REQUIRE(SameBits(bendEdge->compliance, a_expectedCompliance));
		}
	};
	checkBendCompliance(1.0f, 0.0f);
	checkBendCompliance(0.0f, kMaxBendCompliance);
}

TEST_CASE("Duplicated seam vertices weld to the same particles and edges", "[smpphysics][clothbuild]")
{
	ClothSourceMesh source;
	source.positions = { { 0.0f, 0.0f, 0.0f }, { 1.0f, 0.0f, 0.0f }, { 1.0f, 1.0f, 0.0f }, { 0.0f, 0.0f, 0.0f }, { 1.0f, 1.0f, 0.0f }, { 0.0f, 1.0f, 0.0f } };
	source.triangles = { { 0, 1, 2 }, { 3, 4, 5 } };
	source.pinWeight = { 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
	source.windFactor = { 1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f };
	ClothBuildSettings settings;
	settings.wind = 2.0f;
	const ClothBuild build = BuildClothSolverMesh(source, settings);
	REQUIRE(build.ok);
	REQUIRE(build.skippedTriangles == 0);
	REQUIRE(build.mesh.particles.size() == 4);
	REQUIRE(build.mesh.edges.size() == 6);
	const std::vector<std::uint32_t> expectedMapping = { 0, 1, 2, 0, 2, 3 };
	REQUIRE(build.vertexToParticle == expectedMapping);
	REQUIRE(build.vertexToParticle[0] == build.vertexToParticle[3]);
	REQUIRE(build.vertexToParticle[2] == build.vertexToParticle[4]);
	REQUIRE(std::fabs(build.mesh.particles[0].windFactor - 5.0f) < 1e-5f);
	REQUIRE(std::fabs(build.mesh.particles[1].windFactor - 4.0f) < 1e-5f);
	REQUIRE(std::fabs(build.mesh.particles[2].windFactor - 8.0f) < 1e-5f);
	REQUIRE(std::fabs(build.mesh.particles[3].windFactor - 12.0f) < 1e-5f);
	const std::pair<std::uint32_t, std::uint32_t> structural[] = { { 0, 1 }, { 1, 2 }, { 0, 2 }, { 2, 3 }, { 0, 3 } };
	for (const auto& [first, second] : structural) {
		INFO("structural edge " << first << "-" << second);
		const ClothEdge* edge = FindEdge(build.mesh, first, second);
		REQUIRE(edge != nullptr);
		if (edge)
			REQUIRE(edge->compliance == 0.0f);
	}
	REQUIRE(FindEdge(build.mesh, 1, 3) != nullptr);
}

TEST_CASE("A pinned-top grid tethers every free particle to its column top", "[smpphysics][clothbuild]")
{
	const std::uint32_t columns = 6;
	const std::uint32_t rows = 6;
	const float spacing = 0.25f;
	ClothSourceMesh source = MakeGrid(columns, rows, spacing);
	source.pinWeight.assign(source.positions.size(), 0.0f);
	for (std::uint32_t column = 0; column < columns; ++column)
		source.pinWeight[column] = 1.0f;
	ClothBuildSettings settings;
	settings.stretchLimit = 1.05f;
	const ClothBuild build = BuildClothSolverMesh(source, settings);
	REQUIRE(build.ok);
	REQUIRE(build.mesh.particles.size() == static_cast<std::size_t>(columns) * rows);
	for (std::uint32_t column = 0; column < columns; ++column)
		REQUIRE(build.mesh.particles[column].inverseMass == 0.0f);
	for (std::uint32_t index = columns; index < columns * rows; ++index)
		REQUIRE(build.mesh.particles[index].inverseMass == settings.inverseMass);
	REQUIRE(build.mesh.tethers.size() == static_cast<std::size_t>(columns) * (rows - 1));
	for (const ClothTether& tether : build.mesh.tethers) {
		REQUIRE(tether.particle >= columns);
		REQUIRE(tether.anchor < columns);
		REQUIRE(build.mesh.particles[tether.anchor].inverseMass == 0.0f);
	}
	for (std::uint32_t row = 1; row < rows; ++row) {
		for (std::uint32_t column = 0; column < columns; ++column) {
			const std::uint32_t particle = row * columns + column;
			const ClothTether* tether = nullptr;
			for (const ClothTether& candidate : build.mesh.tethers) {
				if (candidate.particle == particle)
					tether = &candidate;
			}
			INFO("particle " << particle);
			REQUIRE(tether != nullptr);
			if (!tether)
				continue;
			REQUIRE(tether->anchor == column);
			const float pathLength = static_cast<float>(row) * spacing;
			REQUIRE(std::fabs(tether->maxLength - pathLength * settings.stretchLimit) < 1e-4f);
		}
	}
}

TEST_CASE("A pin band keeps only the pinned rows farthest from the free cloth", "[smpphysics][clothbuild]")
{
	const std::uint32_t columns = 6;
	const std::uint32_t rows = 6;
	const float spacing = 0.25f;
	ClothSourceMesh source = MakeGrid(columns, rows, spacing);
	source.pinWeight.assign(source.positions.size(), 0.0f);
	for (std::uint32_t index = 0; index < 4 * columns; ++index)
		source.pinWeight[index] = 1.0f;
	ClothBuildSettings settings;
	settings.pinBand = 0.3f;
	const ClothBuild build = BuildClothSolverMesh(source, settings);
	REQUIRE(build.ok);
	for (std::uint32_t row = 0; row < rows; ++row) {
		for (std::uint32_t column = 0; column < columns; ++column)
			REQUIRE((build.mesh.particles[row * columns + column].inverseMass == 0.0f) == (row < 2));
	}
	for (const ClothTether& tether : build.mesh.tethers) {
		REQUIRE(tether.particle >= 2 * columns);
		REQUIRE(tether.anchor < 2 * columns);
	}
	REQUIRE(build.mesh.tethers.size() == static_cast<std::size_t>(columns) * (rows - 2));
}

TEST_CASE("A pin band leaves a loose piece that its author fixed to the wearer alone", "[smpphysics][clothbuild]")
{
	constexpr std::uint32_t kSide = 12, kCount = kSide * kSide;
	ClothSourceMesh source = MakeGrid(kSide, kSide, 0.25f);
	const ClothSourceMesh cape = source;
	for (const Vec3& position : cape.positions)
		source.positions.push_back(position + Vec3{ 0.0f, 50.0f, 0.0f });
	for (std::array<std::uint32_t, 3> triangle : cape.triangles)
		source.triangles.push_back({ triangle[0] + kCount, triangle[1] + kCount, triangle[2] + kCount });
	source.pinWeight.assign(2 * kCount, 1.0f);
	std::fill(source.pinWeight.begin() + kCount / 2, source.pinWeight.begin() + kCount, 0.0f);
	std::fill(source.pinWeight.end() - 4, source.pinWeight.end(), 0.0f);
	ClothBuildSettings settings;
	settings.pinBand = 0.3f;
	const ClothBuild build = BuildClothSolverMesh(source, settings);
	REQUIRE(build.ok);
	const auto pinned = [&](std::uint32_t a_from) { return std::count_if(build.mesh.particles.begin() + a_from, build.mesh.particles.begin() + a_from + kCount, [](const ClothParticle& a_particle) { return a_particle.inverseMass == 0.0f; }); };
	CHECK(pinned(0) == 2 * kSide);
	CHECK(pinned(kCount) == kCount - 4);
}

TEST_CASE("A particle pins when its largest welded pin weight reaches the threshold", "[smpphysics][clothbuild]")
{
	const float threshold = 0.5f;
	{
		ClothSourceMesh source = MakeQuad();
		source.pinWeight = { 0.4f, 0.6f, 0.1f, 0.2f };
		ClothBuildSettings settings;
		settings.pinThreshold = threshold;
		const ClothBuild build = BuildClothSolverMesh(source, settings);
		REQUIRE(build.ok);
		REQUIRE(build.mesh.particles[0].inverseMass > 0.0f);
		REQUIRE(build.mesh.particles[1].inverseMass == 0.0f);
		REQUIRE(build.mesh.particles[2].inverseMass > 0.0f);
		REQUIRE(build.mesh.particles[3].inverseMass > 0.0f);
	}
	{
		ClothSourceMesh source;
		source.positions = { { 0.0f, 0.0f, 0.0f }, { 1.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }, { 0.0f, 0.0f, 0.0f } };
		source.triangles = { { 0, 1, 2 } };
		source.pinWeight = { 0.2f, 0.0f, 0.0f, 0.9f };
		ClothBuildSettings settings;
		settings.pinThreshold = threshold;
		const ClothBuild build = BuildClothSolverMesh(source, settings);
		REQUIRE(build.ok);
		REQUIRE(build.mesh.particles.size() == 3);
		REQUIRE(build.vertexToParticle[3] == build.vertexToParticle[0]);
		REQUIRE(build.mesh.particles[build.vertexToParticle[0]].inverseMass == 0.0f);
	}
}

TEST_CASE("Degenerate triangles are skipped and invalid input is refused", "[smpphysics][clothbuild]")
{
	ClothSourceMesh source;
	source.positions = { { 0.0f, 0.0f, 0.0f }, { 1.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }, { 1.0f, 1.0f, 0.0f },
		{ std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f }, { 2.0f, 0.0f, 0.0f } };
	source.triangles = { { 0, 1, 2 }, { 0, 2, 3 }, { 0, 1, 1 }, { 0, 1, 5 }, { 0, 1, 4 } };
	source.pinWeight = { 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
	ClothBuildSettings settings;
	const ClothBuild build = BuildClothSolverMesh(source, settings);
	REQUIRE(build.ok);
	REQUIRE(build.skippedTriangles == 3);
	REQUIRE(build.mesh.particles.size() == 5);
	REQUIRE(build.vertexToParticle[4] >= build.mesh.particles.size());
	REQUIRE(build.mesh.edges.size() == 6);

	const auto requireFail = [](const ClothSourceMesh& a_source, const ClothBuildSettings& a_settings) {
		const ClothBuild failed = BuildClothSolverMesh(a_source, a_settings);
		REQUIRE_FALSE(failed.ok);
		REQUIRE_FALSE(failed.reason.empty());
	};
	{
		ClothSourceMesh bad = source;
		bad.triangles.push_back({ 0, 1, 6 });
		requireFail(bad, settings);
	}
	{
		ClothSourceMesh bad = source;
		bad.pinWeight.pop_back();
		requireFail(bad, settings);
	}
	{
		ClothSourceMesh bad = source;
		bad.windFactor = { 1.0f };
		requireFail(bad, settings);
	}
	{
		ClothBuildSettings bad = settings;
		bad.inverseMass = 0.0f;
		requireFail(source, bad);
		bad = settings;
		bad.inverseMass = std::numeric_limits<float>::infinity();
		requireFail(source, bad);
		bad = settings;
		bad.pinThreshold = std::numeric_limits<float>::quiet_NaN();
		requireFail(source, bad);
		bad = settings;
		bad.weldDistance = 0.0f;
		requireFail(source, bad);
		bad = settings;
		bad.bend = -0.1f;
		requireFail(source, bad);
		bad = settings;
		bad.bend = 1.1f;
		requireFail(source, bad);
		bad = settings;
		bad.bend = std::numeric_limits<float>::quiet_NaN();
		requireFail(source, bad);
		bad = settings;
		bad.stretchLimit = 0.99f;
		requireFail(source, bad);
		bad = settings;
		bad.wind = std::numeric_limits<float>::infinity();
		requireFail(source, bad);
	}
	{
		ClothSourceMesh bad = source;
		bad.pinWeight.clear();
		requireFail(bad, settings);
		bad = source;
		bad.pinWeight.assign(source.positions.size(), 0.0f);
		requireFail(bad, settings);
	}
	{
		ClothSourceMesh crowded;
		const std::size_t count = static_cast<std::size_t>(kMaxClothParticles) + 1;
		crowded.positions.reserve(count);
		for (std::size_t index = 0; index < count; ++index) {
			if (index == 0)
				crowded.positions.push_back({ 0.0f, 0.0f, 0.0f });
			else if (index == 1)
				crowded.positions.push_back({ 1.0f, 0.0f, 0.0f });
			else if (index == 2)
				crowded.positions.push_back({ 0.0f, 1.0f, 0.0f });
			else
				crowded.positions.push_back({ static_cast<float>(index), 0.0f, 0.0f });
		}
		crowded.triangles = { { 0, 1, 2 } };
		crowded.pinWeight.assign(count, 0.0f);
		crowded.pinWeight[0] = 1.0f;
		ClothBuildSettings welded = settings;
		welded.weldDistance = 1.0f;
		requireFail(crowded, welded);
	}
}

TEST_CASE("Building the same mesh twice gives the same result", "[smpphysics][clothbuild]")
{
	ClothSourceMesh source = MakeGrid(6, 6, 0.25f);
	source.pinWeight.assign(source.positions.size(), 0.0f);
	for (std::uint32_t column = 0; column < 6; ++column)
		source.pinWeight[column] = 1.0f;
	source.windFactor.resize(source.positions.size());
	for (std::size_t index = 0; index < source.windFactor.size(); ++index)
		source.windFactor[index] = 0.5f + static_cast<float>(index % 7) * 0.1f;
	ClothBuildSettings settings;
	settings.inverseMass = 3.0f;
	settings.pinThreshold = 0.6f;
	settings.bend = 0.4f;
	settings.stretchLimit = 1.03f;
	settings.wind = 2.0f;
	const ClothBuild first = BuildClothSolverMesh(source, settings);
	const ClothBuild second = BuildClothSolverMesh(source, settings);
	REQUIRE(first.ok);
	REQUIRE(second.ok);
	REQUIRE(first.reason == second.reason);
	REQUIRE(first.skippedTriangles == second.skippedTriangles);
	REQUIRE(first.vertexToParticle == second.vertexToParticle);
	RequireSameMesh(first.mesh, second.mesh);
}

TEST_CASE("A built grid hangs under gravity in colored mode with bounded strain", "[smpphysics][clothbuild]")
{
	const std::uint32_t columns = 6;
	const std::uint32_t rows = 6;
	ClothSourceMesh source = MakeGrid(columns, rows, 0.1f);
	source.pinWeight.assign(source.positions.size(), 0.0f);
	for (std::uint32_t column = 0; column < columns; ++column)
		source.pinWeight[column] = 1.0f;
	ClothBuildSettings buildSettings;
	const ClothBuild build = BuildClothSolverMesh(source, buildSettings);
	REQUIRE(build.ok);
	ClothSolverMesh mesh = build.mesh;
	std::vector<Vec3> pinned;
	for (std::uint32_t column = 0; column < columns; ++column)
		pinned.push_back(mesh.particles[column].position);
	ClothSettings settings;
	settings.gravity = { 0.0f, -9.81f, 0.0f };
	settings.wind = {};
	settings.damping = 1.0f;
	settings.substeps = 4;
	settings.iterations = 4;
	const float strainLimit = buildSettings.stretchLimit - 1.0f + 0.05f;
	float peakStrain = 0.0f;
	for (int frame = 0; frame < 120; ++frame) {
		StepCloth(mesh, settings, kFrameTime, ClothSolveMode::Colored);
		peakStrain = std::max(peakStrain, MaxEdgeStrain(mesh));
	}
	INFO("peak strain " << peakStrain);
	REQUIRE(peakStrain < strainLimit);
	for (const ClothParticle& particle : mesh.particles) {
		REQUIRE(std::isfinite(particle.position.x));
		REQUIRE(std::isfinite(particle.position.y));
		REQUIRE(std::isfinite(particle.position.z));
		REQUIRE(std::isfinite(particle.velocity.x));
		REQUIRE(std::isfinite(particle.velocity.y));
		REQUIRE(std::isfinite(particle.velocity.z));
	}
	for (std::uint32_t column = 0; column < columns; ++column) {
		INFO("pinned column " << column);
		REQUIRE(mesh.particles[column].position.x == pinned[column].x);
		REQUIRE(mesh.particles[column].position.y == pinned[column].y);
		REQUIRE(mesh.particles[column].position.z == pinned[column].z);
	}
	const std::vector<std::vector<std::uint32_t>> batches = ColorClothEdges(mesh);
	const std::vector<bool> fixed = ClothFixedParticles(mesh);
	std::vector<std::size_t> occurrences(mesh.edges.size(), 0);
	for (const std::vector<std::uint32_t>& batch : batches) {
		std::vector<bool> used(mesh.particles.size(), false);
		for (const std::uint32_t index : batch) {
			REQUIRE(index < mesh.edges.size());
			if (index >= mesh.edges.size())
				continue;
			const ClothEdge& edge = mesh.edges[index];
			REQUIRE(edge.a < used.size());
			REQUIRE(edge.b < used.size());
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
	for (std::size_t index = 0; index < occurrences.size(); ++index) {
		const ClothEdge& edge = mesh.edges[index];
		REQUIRE(occurrences[index] == (fixed[edge.a] && fixed[edge.b] ? 0u : 1u));
	}
}
