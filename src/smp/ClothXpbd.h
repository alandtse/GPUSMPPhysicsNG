// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "Collision.h"
#include "Math.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

namespace SmpPhysics
{
	struct ClothParticle
	{
		Vec3 position{};
		Vec3 previous{};
		Vec3 velocity{};
		float inverseMass{};
		float windFactor{};
		std::uint32_t exemptMask{};  ///< The colliders the particle starts inside, one bit per collider index, which never push it.
	};

	struct ClothEdge
	{
		std::uint32_t a{};
		std::uint32_t b{};
		float restLength{};
		float compliance{};
	};

	struct ClothTether
	{
		std::uint32_t particle{};
		std::uint32_t anchor{};
		float maxLength{};
	};

	inline constexpr float kClothMaxLinearDamping = 0.999f;
	/** @brief Acceleration per unit of triangle area share and squared normal air speed, in Skyrim units. */
	inline constexpr float kClothAirDrag = 3.0e-4f;
	/** @brief The most air pressure may accelerate a particle, in Skyrim units per second squared. */
	inline constexpr float kClothMaxAirAcceleration = 1500.0f;
	/** @brief The share of the pins' motion that free cloth takes along each frame; zero is off. Motion along gravity is left out so a fall still billows the cloak. */
	inline constexpr float kClothFrameInheritance = 0.0f;

	/** @brief A small rigid motion: a point x moves by shift + turn x (x - center). */
	struct ClothFrameMotion
	{
		Vec3 center{};
		Vec3 shift{};
		Vec3 turn{};
	};

	/** @brief The per-substep velocity factor pow(1 - clamp(a_linearDamping, 0, 0.999), a_dtSub). */
	[[nodiscard]] inline float ClothDampingFactor(float a_linearDamping, float a_dtSub) noexcept
	{
		const float damping = std::isfinite(a_linearDamping) ? std::clamp(a_linearDamping, 0.0f, kClothMaxLinearDamping) : 0.0f;
		return std::pow(1.0f - damping, a_dtSub);
	}

	/// A soft pin: a free particle that may stray at most radius from its target.
	struct ClothSwing
	{
		std::uint32_t index{};
		Vec3 target{};
		float radius{};
		std::optional<Vec3> start{};  ///< Where the target was a step ago; it moves from there through the step. Without one it stays put.
	};

	/** @brief How far around the wearer's spine the middle of the free cloth may lag from where it rests before the cloth is turned back, in radians. Mirrors kClothMaxLag in ClothRecords.hlsli. */
	inline constexpr float kClothMaxLag = 0.7f;
	/** @brief The share of its lag past kClothMaxLag the cloth is turned back by, per second; all of it at once would shake cloth that something holds there. Mirrors kClothTurnBackRate in ClothRecords.hlsli. */
	inline constexpr float kClothTurnBackRate = 10.0f;
	/** @brief The fastest the cloth is turned back, in radians per second. Mirrors kClothTurnBackSpeed in ClothRecords.hlsli. */
	inline constexpr float kClothTurnBackSpeed = 20.0f;
	/** @brief A middle closer to the spine than this has no side to lag to, in Skyrim units. Mirrors kClothMinMiddle in ClothRecords.hlsli. */
	inline constexpr float kClothMinMiddle = 4.0f;

	/// The upright line through the wearer's spine and the horizontal unit direction from it to where the free cloth's middle rests; a zero direction leaves the cloth free to go anywhere around the wearer.
	struct ClothFacing
	{
		Vec3 spine{};
		Vec3 rest{};
		Vec3 velocity{};  ///< How fast the spine moves, in Skyrim units per second.
	};

	struct ClothSettings
	{
		Vec3 gravity{};
		Vec3 wind{};  ///< World wind velocity in Skyrim units per second.
		float windTime{};
		float windFactor{ 1.0f };  ///< The claim's wind exposure, 0 fully sheltered to 1 fully exposed.
		float damping{};           ///< Linear damping per second.
		float area{};              ///< The wind-facing area of one particle.
		float mass{};              ///< The mass of one particle; zero switches wind off.
		float airDrag{};           ///< Air pressure on each triangle's face; zero switches it off.
		float frameInheritance{};  ///< The share of the pins' rigid motion this frame that free particles take along, 0 to 1.
		Vec3 lift{};               ///< Translation every particle takes this frame before the pins move, without gaining velocity.
		ClothFacing facing{};
		std::uint32_t substeps{};
		std::uint32_t iterations{};
	};

	enum class ClothSolveMode
	{
		GaussSeidel,
		Jacobi,
		Colored
	};

	/// Colliders a cloth particle is pushed out of: each particle is a sphere of this radius tested against every collider.
	struct ClothContactWorld
	{
		const std::vector<Collider>* colliders{};
		const std::vector<Transform>* driverWorld{};
		float particleRadius{};
		const GroundHeights* ground{};  ///< What a plane collider stands for, or null for the plane itself.
	};

	struct ClothSolverMesh
	{
		std::vector<ClothParticle> particles;
		std::vector<ClothEdge> edges;
		std::vector<ClothTether> tethers;
		std::vector<std::array<std::uint32_t, 3>> triangles;  ///< The cloth's faces, for air pressure.
	};

	/// Marks the particles the solver never moves (no inverse mass), so constraints that only touch them share a batch freely.
	[[nodiscard]] std::vector<bool> ClothFixedParticles(const ClothSolverMesh& a_mesh);

	/// Groups index pairs into batches in which no two pairs share an index, so a batch can be solved in parallel.
	/// A fixed index never conflicts, and a pair with both indices fixed is left out of every batch.
	[[nodiscard]] std::vector<std::vector<std::uint32_t>> ColorClothPairs(std::size_t a_particleCount, const std::vector<std::pair<std::uint32_t, std::uint32_t>>& a_pairs, const std::vector<bool>& a_fixed = {});

	/// Groups edge indices into batches in which no two edges share a free particle, so a batch can be solved in parallel. Edges between two fixed particles move nothing and are left out.
	[[nodiscard]] std::vector<std::vector<std::uint32_t>> ColorClothEdges(const ClothSolverMesh& a_mesh);

	/// Groups tether indices into batches in which no two tethers share a free particle, so a batch can be solved in parallel.
	[[nodiscard]] std::vector<std::vector<std::uint32_t>> ColorClothTethers(const ClothSolverMesh& a_mesh);

	[[nodiscard]] ClothSolverMesh BuildHangingSheet(std::uint32_t a_columns, std::uint32_t a_rows, float a_spacing, float a_inverseMass, float a_tetherSlack);

	/// Adds a distance edge between every particle and its second neighbour right and down (skip-one), rest length from the stored positions, with the given compliance.
	void AddBendEdges(ClothSolverMesh& a_mesh, std::uint32_t a_columns, std::uint32_t a_rows, float a_compliance);

	/** @brief How far a pin may be from its particle and still be reached by moving through the frame; farther snaps. Mirrors kClothPinTeleportDistance in ClothRecords.hlsli. */
	inline constexpr float kClothPinTeleportDistance = 400.0f;
	/** @brief A second contact after a push whose normal has a cosine with the first below this leaves the particle squeezed between two surfaces; it takes half of that push. Mirrors kClothSqueezeCosine in ClothRecords.hlsli. */
	inline constexpr float kClothSqueezeCosine = 0.5f;
	/** @brief The fastest a push out of a body leaves a particle moving, in game units a second; cloth caught under a body that lies down is otherwise shot out. The ground leaves it none. Mirrors kClothMaxThrow in ClothRecords.hlsli. */
	inline constexpr float kClothMaxThrow = 100.0f;

	/**
	 * @param a_pins The pinned particles' targets for the end of the step; each moves toward its target a substep at a time, as a kinematic body does,
	 *               instead of jumping there before the first substep.
	 * @param a_swings Free particles held within a radius of their targets after every iteration.
	 */
	/** @brief The rigid motion that carries the pinned particles from where they are to their targets. */
	[[nodiscard]] ClothFrameMotion ComputeClothFrameMotion(const ClothSolverMesh& a_mesh, const std::vector<std::pair<std::uint32_t, Vec3>>& a_pins);

	void StepCloth(ClothSolverMesh& a_mesh, const ClothSettings& a_settings, float a_dt, ClothSolveMode a_mode, const ClothContactWorld* a_contacts = nullptr,
		const std::vector<std::pair<std::uint32_t, Vec3>>* a_pins = nullptr, const std::vector<ClothSwing>* a_swings = nullptr);

	[[nodiscard]] float MaxEdgeStrain(const ClothSolverMesh& a_mesh);
}
