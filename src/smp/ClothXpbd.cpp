// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#include "ClothXpbd.h"

#include "WindDrag.h"

#include <algorithm>
#include <cmath>

namespace SmpPhysics
{
	namespace
	{
		[[nodiscard]] float InverseMassOf(const ClothParticle& a_particle) noexcept
		{
			return a_particle.inverseMass > 0.0f ? a_particle.inverseMass : 0.0f;
		}

		[[nodiscard]] bool IsValidStep(const ClothSolverMesh& a_mesh, const ClothSettings& a_settings, float a_dt) noexcept
		{
			if (!(a_dt > 0.0f) || !std::isfinite(a_dt) || a_settings.substeps == 0)
				return false;
			const std::size_t particleCount = a_mesh.particles.size();
			for (const ClothEdge& edge : a_mesh.edges) {
				if (edge.a >= particleCount || edge.b >= particleCount)
					return false;
			}
			for (const ClothTether& tether : a_mesh.tethers) {
				if (tether.particle >= particleCount || tether.anchor >= particleCount)
					return false;
			}
			return true;
		}

		struct EdgeCorrection
		{
			Vec3 first{};
			Vec3 second{};
			float firstWeight{};
			float secondWeight{};
		};

		[[nodiscard]] bool SolveEdge(const ClothSolverMesh& a_mesh, const ClothEdge& a_edge, float a_dtSub, float& a_lambda, EdgeCorrection& a_out) noexcept
		{
			const ClothParticle& first = a_mesh.particles[a_edge.a];
			const ClothParticle& second = a_mesh.particles[a_edge.b];
			const float firstWeight = InverseMassOf(first);
			const float secondWeight = InverseMassOf(second);
			if (!(firstWeight + secondWeight > 0.0f))
				return false;
			const Vec3 offset = second.position - first.position;
			const float length = Length(offset);
			if (!(length > kDirectionEpsilon) || !std::isfinite(length))
				return false;
			const float error = length - a_edge.restLength;
			if (!std::isfinite(error))
				return false;
			const float compliance = a_edge.compliance > 0.0f && std::isfinite(a_edge.compliance) ? a_edge.compliance : 0.0f;
			const float alphaTilde = compliance > 0.0f ? compliance / (a_dtSub * a_dtSub) : 0.0f;
			const float denominator = firstWeight + secondWeight + alphaTilde;
			if (!(denominator > 0.0f) || !std::isfinite(denominator))
				return false;
			const float deltaLambda = (-error - alphaTilde * a_lambda) / denominator;
			if (!std::isfinite(deltaLambda))
				return false;
			const float updatedLambda = a_lambda + deltaLambda;
			if (!std::isfinite(updatedLambda))
				return false;
			if (deltaLambda == 0.0f) {
				a_lambda = updatedLambda;
				a_out = { {}, {}, firstWeight, secondWeight };
				return true;
			}
			const Vec3 direction = offset / length;
			const Vec3 firstCorrection = direction * (-deltaLambda * firstWeight);
			const Vec3 secondCorrection = direction * (deltaLambda * secondWeight);
			if (!IsFiniteVector(firstCorrection) || !IsFiniteVector(secondCorrection))
				return false;
			a_lambda = updatedLambda;
			a_out = { firstCorrection, secondCorrection, firstWeight, secondWeight };
			return true;
		}

		struct TetherCorrection
		{
			Vec3 particle{};
			Vec3 anchor{};
			float particleWeight{};
			float anchorWeight{};
		};

		[[nodiscard]] bool SolveTether(const ClothSolverMesh& a_mesh, const ClothTether& a_tether, TetherCorrection& a_out) noexcept
		{
			const ClothParticle& particle = a_mesh.particles[a_tether.particle];
			const ClothParticle& anchor = a_mesh.particles[a_tether.anchor];
			const float particleWeight = InverseMassOf(particle);
			const float anchorWeight = InverseMassOf(anchor);
			if (!(particleWeight + anchorWeight > 0.0f))
				return false;
			const Vec3 offset = particle.position - anchor.position;
			const float length = Length(offset);
			if (!(length > kDirectionEpsilon) || !std::isfinite(length))
				return false;
			if (!(length > a_tether.maxLength))
				return false;
			const float denominator = particleWeight + anchorWeight;
			const float lambda = -(length - a_tether.maxLength) / denominator;
			const Vec3 direction = offset / length;
			const Vec3 particleCorrection = direction * (lambda * particleWeight);
			const Vec3 anchorCorrection = direction * (-lambda * anchorWeight);
			if (!IsFiniteVector(particleCorrection) || !IsFiniteVector(anchorCorrection))
				return false;
			a_out = { particleCorrection, anchorCorrection, particleWeight, anchorWeight };
			return true;
		}

		void ApplyCorrection(ClothParticle& a_particle, float a_weight, const Vec3& a_correction) noexcept
		{
			if (!(a_weight > 0.0f))
				return;
			const Vec3 moved = a_particle.position + a_correction;
			if (IsFiniteVector(moved))
				a_particle.position = moved;
		}

		void SolveEdgesGaussSeidel(ClothSolverMesh& a_mesh, float a_dtSub, std::vector<float>& a_lambdas)
		{
			for (std::size_t index = 0; index < a_mesh.edges.size(); ++index) {
				const ClothEdge& edge = a_mesh.edges[index];
				EdgeCorrection correction;
				if (!SolveEdge(a_mesh, edge, a_dtSub, a_lambdas[index], correction))
					continue;
				ApplyCorrection(a_mesh.particles[edge.a], correction.firstWeight, correction.first);
				ApplyCorrection(a_mesh.particles[edge.b], correction.secondWeight, correction.second);
			}
		}

		void SolveEdgesJacobi(ClothSolverMesh& a_mesh, float a_dtSub, std::vector<float>& a_lambdas, std::vector<Vec3>& a_accumulated, std::vector<std::uint32_t>& a_count)
		{
			const std::size_t particleCount = a_mesh.particles.size();
			std::fill(a_accumulated.begin(), a_accumulated.end(), Vec3{});
			std::fill(a_count.begin(), a_count.end(), 0u);
			for (std::size_t index = 0; index < a_mesh.edges.size(); ++index) {
				const ClothEdge& edge = a_mesh.edges[index];
				const float firstWeight = InverseMassOf(a_mesh.particles[edge.a]);
				const float secondWeight = InverseMassOf(a_mesh.particles[edge.b]);
				if (firstWeight > 0.0f)
					++a_count[edge.a];
				if (secondWeight > 0.0f)
					++a_count[edge.b];
				EdgeCorrection correction;
				if (!SolveEdge(a_mesh, edge, a_dtSub, a_lambdas[index], correction))
					continue;
				if (firstWeight > 0.0f)
					a_accumulated[edge.a] = a_accumulated[edge.a] + correction.first;
				if (secondWeight > 0.0f)
					a_accumulated[edge.b] = a_accumulated[edge.b] + correction.second;
			}
			for (std::size_t index = 0; index < particleCount; ++index) {
				if (a_count[index] > 0)
					ApplyCorrection(a_mesh.particles[index], InverseMassOf(a_mesh.particles[index]), a_accumulated[index] / static_cast<float>(a_count[index]));
			}
		}

		void SolveEdgesColored(ClothSolverMesh& a_mesh, float a_dtSub, std::vector<float>& a_lambdas, const std::vector<std::vector<std::uint32_t>>& a_batches)
		{
			for (const std::vector<std::uint32_t>& batch : a_batches) {
				for (const std::uint32_t index : batch) {
					const ClothEdge& edge = a_mesh.edges[index];
					EdgeCorrection correction;
					if (!SolveEdge(a_mesh, edge, a_dtSub, a_lambdas[index], correction))
						continue;
					ApplyCorrection(a_mesh.particles[edge.a], correction.firstWeight, correction.first);
					ApplyCorrection(a_mesh.particles[edge.b], correction.secondWeight, correction.second);
				}
			}
		}

		void SolveSwings(ClothSolverMesh& a_mesh, const std::vector<ClothSwing>& a_swings, float a_blend)
		{
			for (const ClothSwing& swing : a_swings) {
				if (swing.index >= a_mesh.particles.size())
					continue;
				ClothParticle& particle = a_mesh.particles[swing.index];
				if (!(particle.inverseMass > 0.0f) || !IsFiniteVector(particle.position) || !IsFiniteVector(swing.target))
					continue;
				const Vec3 start = swing.start.value_or(swing.target);
				const Vec3 target = start + (swing.target - start) * a_blend;
				const Vec3 offset = particle.position - target;
				const float distance = Length(offset);
				if (distance > swing.radius && distance > 0.0f)
					particle.position = target + offset * (swing.radius / distance);
			}
		}

		void SolveContacts(ClothSolverMesh& a_mesh, const ClothContactWorld& a_contacts, float a_step)
		{
			if (!a_contacts.colliders || !a_contacts.driverWorld)
				return;
			for (ClothParticle& particle : a_mesh.particles) {
				if (!(particle.inverseMass > 0.0f))
					continue;
				const Contact contact = QueryColliders(*a_contacts.colliders, *a_contacts.driverWorld, particle.position, a_contacts.particleRadius, particle.exemptMask, a_contacts.ground);
				if (!(contact.depth > 0.0f))
					continue;
				Vec3 correction = contact.normal * contact.depth;
				const Contact against = QueryColliders(*a_contacts.colliders, *a_contacts.driverWorld, particle.position + correction, a_contacts.particleRadius, particle.exemptMask, a_contacts.ground);
				const bool squeezed = against.depth > 0.0f && Dot(against.normal, contact.normal) < kClothSqueezeCosine;
				if (squeezed)
					correction = correction + against.normal * (against.depth * 0.5f);
				ApplyCorrection(particle, particle.inverseMass, correction);
				const auto limitThrow = [&](const Contact& a_push) {
					const bool onGround = (*a_contacts.colliders)[static_cast<std::size_t>(a_push.collider)].type == Collider::Type::Plane;
					const float kept = onGround ? 0.0f : kClothMaxThrow * a_step;
					particle.previous = particle.previous + a_push.normal * std::max(Dot(particle.position - particle.previous, a_push.normal) - kept, 0.0f);
				};
				limitThrow(contact);
				if (squeezed)
					limitThrow(against);
			}
		}

		void SolveTethersGaussSeidel(ClothSolverMesh& a_mesh)
		{
			for (const ClothTether& tether : a_mesh.tethers) {
				TetherCorrection correction;
				if (!SolveTether(a_mesh, tether, correction))
					continue;
				ApplyCorrection(a_mesh.particles[tether.particle], correction.particleWeight, correction.particle);
				ApplyCorrection(a_mesh.particles[tether.anchor], correction.anchorWeight, correction.anchor);
			}
		}

		void SolveTethersColored(ClothSolverMesh& a_mesh, const std::vector<std::vector<std::uint32_t>>& a_batches)
		{
			for (const std::vector<std::uint32_t>& batch : a_batches) {
				for (const std::uint32_t index : batch) {
					const ClothTether& tether = a_mesh.tethers[index];
					TetherCorrection correction;
					if (!SolveTether(a_mesh, tether, correction))
						continue;
					ApplyCorrection(a_mesh.particles[tether.particle], correction.particleWeight, correction.particle);
					ApplyCorrection(a_mesh.particles[tether.anchor], correction.anchorWeight, correction.anchor);
				}
			}
		}

		void SolveTethersJacobi(ClothSolverMesh& a_mesh, std::vector<Vec3>& a_accumulated, std::vector<std::uint32_t>& a_count)
		{
			const std::size_t particleCount = a_mesh.particles.size();
			std::fill(a_accumulated.begin(), a_accumulated.end(), Vec3{});
			std::fill(a_count.begin(), a_count.end(), 0u);
			for (const ClothTether& tether : a_mesh.tethers) {
				const float particleWeight = InverseMassOf(a_mesh.particles[tether.particle]);
				const float anchorWeight = InverseMassOf(a_mesh.particles[tether.anchor]);
				if (particleWeight > 0.0f)
					++a_count[tether.particle];
				if (anchorWeight > 0.0f)
					++a_count[tether.anchor];
				TetherCorrection correction;
				if (!SolveTether(a_mesh, tether, correction))
					continue;
				if (particleWeight > 0.0f)
					a_accumulated[tether.particle] = a_accumulated[tether.particle] + correction.particle;
				if (anchorWeight > 0.0f)
					a_accumulated[tether.anchor] = a_accumulated[tether.anchor] + correction.anchor;
			}
			for (std::size_t index = 0; index < particleCount; ++index) {
				if (a_count[index] > 0)
					ApplyCorrection(a_mesh.particles[index], InverseMassOf(a_mesh.particles[index]), a_accumulated[index] / static_cast<float>(a_count[index]));
			}
		}
	}

	std::vector<bool> ClothFixedParticles(const ClothSolverMesh& a_mesh)
	{
		std::vector<bool> fixed(a_mesh.particles.size(), false);
		for (std::size_t index = 0; index < fixed.size(); ++index)
			fixed[index] = !(a_mesh.particles[index].inverseMass > 0.0f);
		return fixed;
	}

	std::vector<std::vector<std::uint32_t>> ColorClothPairs(std::size_t a_particleCount, const std::vector<std::pair<std::uint32_t, std::uint32_t>>& a_pairs, const std::vector<bool>& a_fixed)
	{
		std::vector<std::vector<std::uint64_t>> used(a_particleCount);
		std::vector<std::vector<std::uint32_t>> batches;
		for (std::uint32_t index = 0; index < a_pairs.size(); ++index) {
			const auto [first, second] = a_pairs[index];
			if (first >= a_particleCount || second >= a_particleCount)
				continue;
			const bool firstFixed = first < a_fixed.size() && a_fixed[first];
			const bool secondFixed = second < a_fixed.size() && a_fixed[second];
			if (firstFixed && secondFixed)
				continue;
			const auto isTaken = [&used](std::uint32_t a_particle, std::size_t a_color) {
				const std::size_t word = a_color / 64;
				return word < used[a_particle].size() && ((used[a_particle][word] >> (a_color % 64)) & 1u) != 0u;
			};
			const auto mark = [&used](std::uint32_t a_particle, std::size_t a_color) {
				std::vector<std::uint64_t>& words = used[a_particle];
				const std::size_t word = a_color / 64;
				if (words.size() <= word)
					words.resize(word + 1, 0);
				words[word] |= std::uint64_t{ 1 } << (a_color % 64);
			};
			std::size_t color = 0;
			while ((!firstFixed && isTaken(first, color)) || (!secondFixed && isTaken(second, color)))
				++color;
			if (!firstFixed)
				mark(first, color);
			if (!secondFixed)
				mark(second, color);
			if (batches.size() <= color)
				batches.resize(color + 1);
			batches[color].push_back(index);
		}
		return batches;
	}

	std::vector<std::vector<std::uint32_t>> ColorClothEdges(const ClothSolverMesh& a_mesh)
	{
		std::vector<std::pair<std::uint32_t, std::uint32_t>> pairs;
		pairs.reserve(a_mesh.edges.size());
		for (const ClothEdge& edge : a_mesh.edges)
			pairs.emplace_back(edge.a, edge.b);
		return ColorClothPairs(a_mesh.particles.size(), pairs, ClothFixedParticles(a_mesh));
	}

	std::vector<std::vector<std::uint32_t>> ColorClothTethers(const ClothSolverMesh& a_mesh)
	{
		std::vector<std::pair<std::uint32_t, std::uint32_t>> pairs;
		pairs.reserve(a_mesh.tethers.size());
		for (const ClothTether& tether : a_mesh.tethers)
			pairs.emplace_back(tether.particle, tether.anchor);
		return ColorClothPairs(a_mesh.particles.size(), pairs, ClothFixedParticles(a_mesh));
	}

	ClothSolverMesh BuildHangingSheet(std::uint32_t a_columns, std::uint32_t a_rows, float a_spacing, float a_inverseMass, float a_tetherSlack)
	{
		ClothSolverMesh mesh;
		if (a_columns == 0 || a_rows == 0)
			return mesh;
		const std::size_t columns = a_columns;
		const std::size_t rows = a_rows;
		const std::size_t particleCount = columns * rows;
		mesh.particles.resize(particleCount);
		for (std::size_t row = 0; row < rows; ++row) {
			for (std::size_t column = 0; column < columns; ++column) {
				const Vec3 position{ static_cast<float>(column) * a_spacing, -static_cast<float>(row) * a_spacing, 0.0f };
				ClothParticle& particle = mesh.particles[row * columns + column];
				particle.position = position;
				particle.previous = position;
				particle.inverseMass = row == 0 ? 0.0f : a_inverseMass;
				particle.windFactor = 1.0f;
			}
		}

		const auto addEdge = [&](std::size_t a_first, std::size_t a_second) {
			const Vec3 offset = mesh.particles[a_second].position - mesh.particles[a_first].position;
			mesh.edges.push_back({ static_cast<std::uint32_t>(a_first), static_cast<std::uint32_t>(a_second), Length(offset), 0.0f });
		};
		for (std::size_t row = 0; row < rows; ++row) {
			for (std::size_t column = 0; column + 1 < columns; ++column) {
				const std::size_t first = row * columns + column;
				addEdge(first, first + 1);
			}
			if (row + 1 < rows) {
				for (std::size_t column = 0; column < columns; ++column) {
					const std::size_t first = row * columns + column;
					addEdge(first, first + columns);
				}
			}
		}
		for (std::size_t row = 0; row + 1 < rows; ++row) {
			for (std::size_t column = 0; column + 1 < columns; ++column) {
				const std::size_t first = row * columns + column;
				addEdge(first, first + columns + 1);
				addEdge(first + 1, first + columns);
			}
		}

		for (std::size_t row = 0; row < rows; ++row) {
			for (std::size_t column = 0; column < columns; ++column) {
				const std::size_t particle = row * columns + column;
				const std::size_t anchor = column;
				const float restDistance = Length(mesh.particles[particle].position - mesh.particles[anchor].position);
				mesh.tethers.push_back({ static_cast<std::uint32_t>(particle), static_cast<std::uint32_t>(anchor), restDistance * (1.0f + a_tetherSlack) });
			}
		}
		return mesh;
	}

	void AddBendEdges(ClothSolverMesh& a_mesh, std::uint32_t a_columns, std::uint32_t a_rows, float a_compliance)
	{
		if (a_columns == 0 || a_rows == 0)
			return;
		const std::size_t columns = a_columns;
		const std::size_t rows = a_rows;
		if (a_mesh.particles.size() != columns * rows)
			return;
		const auto addEdge = [&](std::size_t a_first, std::size_t a_second) {
			const Vec3 offset = a_mesh.particles[a_second].position - a_mesh.particles[a_first].position;
			a_mesh.edges.push_back({ static_cast<std::uint32_t>(a_first), static_cast<std::uint32_t>(a_second), Length(offset), a_compliance });
		};
		for (std::size_t row = 0; row < rows; ++row) {
			for (std::size_t column = 0; column + 2 < columns; ++column) {
				const std::size_t first = row * columns + column;
				addEdge(first, first + 2);
			}
		}
		for (std::size_t row = 0; row + 2 < rows; ++row) {
			for (std::size_t column = 0; column < columns; ++column) {
				const std::size_t first = row * columns + column;
				addEdge(first, first + columns * 2);
			}
		}
	}

	namespace
	{
		/** @brief The acceleration air pressure gives every particle: each face pushes back on its own motion through the air along its normal. */
		void AirAcceleration(const ClothSolverMesh& a_mesh, const ClothSettings& a_settings, std::vector<Vec3>& a_acceleration)
		{
			a_acceleration.assign(a_mesh.particles.size(), Vec3{});
			const Vec3 air = a_settings.wind * (std::isfinite(a_settings.windFactor) ? a_settings.windFactor : 0.0f);
			for (const std::array<std::uint32_t, 3>& triangle : a_mesh.triangles) {
				const ClothParticle& first = a_mesh.particles[triangle[0]];
				const ClothParticle& second = a_mesh.particles[triangle[1]];
				const ClothParticle& third = a_mesh.particles[triangle[2]];
				const Vec3 normal = Cross(second.position - first.position, third.position - first.position);
				const float twiceArea = Length(normal);
				if (!(twiceArea > 1.0e-8f))
					continue;
				const Vec3 unit = normal / twiceArea;
				const Vec3 relative = (first.velocity + second.velocity + third.velocity) / 3.0f - air;
				const float along = Dot(relative, unit);
				const Vec3 share = unit * (-a_settings.airDrag * (0.5f * twiceArea / 3.0f) * along * std::fabs(along));
				for (const std::uint32_t corner : triangle)
					a_acceleration[corner] = a_acceleration[corner] + share;
			}
			for (Vec3& acceleration : a_acceleration) {
				const float length = Length(acceleration);
				if (!std::isfinite(length))
					acceleration = {};
				else if (length > kClothMaxAirAcceleration)
					acceleration = acceleration * (kClothMaxAirAcceleration / length);
			}
		}
	}

	ClothFrameMotion ComputeClothFrameMotion(const ClothSolverMesh& a_mesh, const std::vector<std::pair<std::uint32_t, Vec3>>& a_pins)
	{
		ClothFrameMotion motion;
		Vec3 centerSum{};
		Vec3 shiftSum{};
		std::uint32_t count = 0;
		for (const auto& [index, target] : a_pins) {
			if (index >= a_mesh.particles.size() || !IsFiniteVector(a_mesh.particles[index].position) || !IsFiniteVector(target))
				continue;
			centerSum = centerSum + a_mesh.particles[index].position;
			shiftSum = shiftSum + (target - a_mesh.particles[index].position);
			++count;
		}
		if (count == 0)
			return motion;
		const float inverseCount = 1.0f / static_cast<float>(count);
		motion.center = centerSum * inverseCount;
		motion.shift = shiftSum * inverseCount;
		if (Length(motion.shift) > kClothPinTeleportDistance)
			return ClothFrameMotion{};
		Vec3 moment{};
		float inertia[3][3]{};
		for (const auto& [index, target] : a_pins) {
			if (index >= a_mesh.particles.size() || !IsFiniteVector(a_mesh.particles[index].position) || !IsFiniteVector(target))
				continue;
			const Vec3 arm = a_mesh.particles[index].position - motion.center;
			moment = moment + Cross(arm, target - a_mesh.particles[index].position - motion.shift);
			const float armComponents[3]{ arm.x, arm.y, arm.z };
			const float lengthSquared = Dot(arm, arm);
			for (int row = 0; row < 3; ++row) {
				for (int column = 0; column < 3; ++column)
					inertia[row][column] += (row == column ? lengthSquared : 0.0f) - armComponents[row] * armComponents[column];
			}
		}
		const float ridge = 1.0e-3f * (inertia[0][0] + inertia[1][1] + inertia[2][2]) + 1.0e-6f;
		for (int axis = 0; axis < 3; ++axis)
			inertia[axis][axis] += ridge;
		const float cofactor0[3]{ inertia[1][1] * inertia[2][2] - inertia[1][2] * inertia[2][1], inertia[0][2] * inertia[2][1] - inertia[0][1] * inertia[2][2], inertia[0][1] * inertia[1][2] - inertia[0][2] * inertia[1][1] };
		const float cofactor1[3]{ inertia[1][2] * inertia[2][0] - inertia[1][0] * inertia[2][2], inertia[0][0] * inertia[2][2] - inertia[0][2] * inertia[2][0], inertia[0][2] * inertia[1][0] - inertia[0][0] * inertia[1][2] };
		const float cofactor2[3]{ inertia[1][0] * inertia[2][1] - inertia[1][1] * inertia[2][0], inertia[0][1] * inertia[2][0] - inertia[0][0] * inertia[2][1], inertia[0][0] * inertia[1][1] - inertia[0][1] * inertia[1][0] };
		const float determinant = inertia[0][0] * cofactor0[0] + inertia[0][1] * cofactor1[0] + inertia[0][2] * cofactor2[0];
		if (determinant > 1.0e-9f) {
			const float scale = 1.0f / determinant;
			motion.turn = {
				(cofactor0[0] * moment.x + cofactor0[1] * moment.y + cofactor0[2] * moment.z) * scale,
				(cofactor1[0] * moment.x + cofactor1[1] * moment.y + cofactor1[2] * moment.z) * scale,
				(cofactor2[0] * moment.x + cofactor2[1] * moment.y + cofactor2[2] * moment.z) * scale
			};
		}
		return motion;
	}

	namespace
	{
		/**
		 * @brief Turns all free cloth and its velocity back around the spine by as much as its middle lags past kClothMaxLag.
		 * @details Cloth that moves on around the spine, as the wearer sees it, is stopped: turned back with its speed it would circle on the spot and be flung out level.
		 */
		void TurnBackLaggingCloth(ClothSolverMesh& a_mesh, const ClothFacing& a_facing, const Vec3& a_gravity, float a_dt)
		{
			const float gravityLength = Length(a_gravity);
			if (!(Length(a_facing.rest) > 0.0f) || !(gravityLength > 0.0f))
				return;
			const Vec3 side = Cross(a_gravity * (-1.0f / gravityLength), a_facing.rest);
			Vec3 middle{};
			std::size_t count = 0;
			for (const ClothParticle& particle : a_mesh.particles) {
				if (particle.inverseMass > 0.0f && IsFiniteVector(particle.position)) {
					middle = middle + (particle.position - a_facing.spine);
					++count;
				}
			}
			if (count == 0)
				return;
			middle = middle * (1.0f / static_cast<float>(count));
			const float along = Dot(middle, a_facing.rest);
			const float across = Dot(middle, side);
			if (!(std::hypot(along, across) >= kClothMinMiddle))
				return;
			const float lag = std::atan2(across, along);
			const float excess = std::min((std::abs(lag) - kClothMaxLag) * std::min(kClothTurnBackRate * a_dt, 1.0f), kClothTurnBackSpeed * a_dt);
			if (!(excess > 0.0f))
				return;
			const float turn = lag > 0.0f ? -excess : excess;
			const auto turned = [&](const Vec3& a_vector) {
				const float x = Dot(a_vector, a_facing.rest);
				const float y = Dot(a_vector, side);
				return a_vector + a_facing.rest * (x * std::cos(turn) - y * std::sin(turn) - x) + side * (x * std::sin(turn) + y * std::cos(turn) - y);
			};
			for (ClothParticle& particle : a_mesh.particles) {
				if (!(particle.inverseMass > 0.0f) || !IsFiniteVector(particle.position))
					continue;
				particle.position = a_facing.spine + turned(particle.position - a_facing.spine);
				const Vec3 velocity = turned(particle.velocity - a_facing.velocity);
				const Vec3 arm = particle.position - a_facing.spine;
				const Vec3 onward = (side * Dot(arm, a_facing.rest) - a_facing.rest * Dot(arm, side)) * (lag > 0.0f ? 1.0f : -1.0f);
				const float reachSquared = Dot(onward, onward);
				particle.velocity = a_facing.velocity + (reachSquared > 0.0f ? velocity - onward * (std::max(Dot(velocity, onward), 0.0f) / reachSquared) : velocity);
			}
		}
	}

	void StepCloth(ClothSolverMesh& a_mesh, const ClothSettings& a_settings, float a_dt, ClothSolveMode a_mode, const ClothContactWorld* a_contacts,
		const std::vector<std::pair<std::uint32_t, Vec3>>* a_pins, const std::vector<ClothSwing>* a_swings)
	{
		if (!IsValidStep(a_mesh, a_settings, a_dt))
			return;
		const float dtSub = a_dt / static_cast<float>(a_settings.substeps);
		if (!(dtSub > 0.0f) || !std::isfinite(dtSub))
			return;
		const float dampingFactor = ClothDampingFactor(a_settings.damping, dtSub);

		if (IsFiniteVector(a_settings.lift) && Length(a_settings.lift) > 0.0f) {
			for (ClothParticle& particle : a_mesh.particles) {
				if (IsFiniteVector(particle.position))
					particle.position = particle.position + a_settings.lift;
			}
		}

		if (a_pins && a_settings.frameInheritance > 0.0f) {
			ClothFrameMotion motion = ComputeClothFrameMotion(a_mesh, *a_pins);
			const float gravityLength = Length(a_settings.gravity);
			if (gravityLength > 0.0f) {
				const Vec3 down = a_settings.gravity * (1.0f / gravityLength);
				motion.shift = motion.shift - down * Dot(motion.shift, down);
			}
			for (ClothParticle& particle : a_mesh.particles) {
				if (particle.inverseMass > 0.0f && IsFiniteVector(particle.position))
					particle.position = particle.position + (motion.shift + Cross(motion.turn, particle.position - motion.center)) * a_settings.frameInheritance;
			}
		}

		TurnBackLaggingCloth(a_mesh, a_settings.facing, a_settings.gravity, a_dt);

		std::vector<Vec3> pinStarts;
		if (a_pins) {
			pinStarts.reserve(a_pins->size());
			for (const auto& [index, target] : *a_pins) {
				if (index >= a_mesh.particles.size()) {
					pinStarts.push_back(target);
					continue;
				}
				ClothParticle& particle = a_mesh.particles[index];
				if (!IsFiniteVector(particle.position) || Length(target - particle.position) > kClothPinTeleportDistance)
					particle.position = target;
				particle.velocity = {};
				pinStarts.push_back(particle.position);
			}
		}

		std::vector<float> edgeLambdas(a_mesh.edges.size(), 0.0f);
		std::vector<std::vector<std::uint32_t>> edgeBatches;
		std::vector<std::vector<std::uint32_t>> tetherBatches;
		if (a_mode == ClothSolveMode::Colored) {
			edgeBatches = ColorClothEdges(a_mesh);
			tetherBatches = ColorClothTethers(a_mesh);
		}
		std::vector<Vec3> accumulated;
		std::vector<std::uint32_t> constraintCount;
		std::vector<Vec3> airAcceleration;
		if (a_mode == ClothSolveMode::Jacobi) {
			accumulated.resize(a_mesh.particles.size());
			constraintCount.resize(a_mesh.particles.size());
		}

		for (std::uint32_t substep = 0; substep < a_settings.substeps; ++substep) {
			const float blend = static_cast<float>(substep + 1) / static_cast<float>(a_settings.substeps);
			if (a_pins) {
				for (std::size_t pin = 0; pin < a_pins->size(); ++pin) {
					const auto& [index, target] = (*a_pins)[pin];
					if (index < a_mesh.particles.size())
						a_mesh.particles[index].position = pinStarts[pin] + (target - pinStarts[pin]) * blend;
				}
			}
			std::fill(edgeLambdas.begin(), edgeLambdas.end(), 0.0f);
			if (a_settings.airDrag > 0.0f)
				AirAcceleration(a_mesh, a_settings, airAcceleration);
			for (std::size_t particleIndex = 0; particleIndex < a_mesh.particles.size(); ++particleIndex) {
				ClothParticle& particle = a_mesh.particles[particleIndex];
				if (!(particle.inverseMass > 0.0f))
					continue;
				particle.previous = particle.position;
				Vec3 acceleration = a_settings.gravity;
				if (a_settings.airDrag > 0.0f)
					acceleration = acceleration + airAcceleration[particleIndex];
				if (std::isfinite(a_settings.mass) && a_settings.mass > 0.0f) {
					const Vec3 force = WindForce(a_settings.wind, a_settings.windTime, a_settings.area, a_settings.mass,
						particle.windFactor * a_settings.windFactor, {}, particle.position, particle.velocity);
					acceleration = acceleration + force / a_settings.mass;
				}
				const Vec3 steppedVelocity = particle.velocity + acceleration * dtSub;
				const Vec3 dampedVelocity = IsFiniteVector(steppedVelocity) ? steppedVelocity * dampingFactor : Vec3{};
				particle.velocity = dampedVelocity;
				const Vec3 predicted = particle.position + dampedVelocity * dtSub;
				if (IsFiniteVector(predicted)) {
					particle.position = predicted;
				} else {
					particle.position = particle.previous;
					particle.velocity = {};
				}
			}

			for (std::uint32_t iteration = 0; iteration < a_settings.iterations; ++iteration) {
				if (a_mode == ClothSolveMode::GaussSeidel) {
					SolveEdgesGaussSeidel(a_mesh, dtSub, edgeLambdas);
					SolveTethersGaussSeidel(a_mesh);
				} else if (a_mode == ClothSolveMode::Colored) {
					SolveEdgesColored(a_mesh, dtSub, edgeLambdas, edgeBatches);
					SolveTethersColored(a_mesh, tetherBatches);
				} else {
					SolveEdgesJacobi(a_mesh, dtSub, edgeLambdas, accumulated, constraintCount);
					SolveTethersJacobi(a_mesh, accumulated, constraintCount);
				}
				if (a_swings)
					SolveSwings(a_mesh, *a_swings, blend);
				if (a_contacts && iteration + 1u == a_settings.iterations)
					SolveContacts(a_mesh, *a_contacts, dtSub);
			}

			for (ClothParticle& particle : a_mesh.particles) {
				if (!(particle.inverseMass > 0.0f))
					continue;
				const Vec3 velocity = (particle.position - particle.previous) / dtSub;
				if (IsFiniteVector(velocity)) {
					particle.velocity = velocity;
				} else {
					particle.position = particle.previous;
					particle.velocity = {};
				}
			}
		}
	}

	float MaxEdgeStrain(const ClothSolverMesh& a_mesh)
	{
		float maxStrain = 0.0f;
		bool found = false;
		for (const ClothEdge& edge : a_mesh.edges) {
			if (edge.a >= a_mesh.particles.size() || edge.b >= a_mesh.particles.size())
				continue;
			if (!(edge.restLength > 0.0f) || !std::isfinite(edge.restLength))
				continue;
			const float length = Length(a_mesh.particles[edge.b].position - a_mesh.particles[edge.a].position);
			if (!std::isfinite(length))
				continue;
			const float strain = length / edge.restLength - 1.0f;
			if (!std::isfinite(strain))
				continue;
			if (!found || strain > maxStrain) {
				maxStrain = strain;
				found = true;
			}
		}
		return found ? maxStrain : 0.0f;
	}
}
