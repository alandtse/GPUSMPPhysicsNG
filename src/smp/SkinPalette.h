#pragma once

#include "Math.h"

#include <array>
#include <cmath>
#include <cstdint>

namespace SmpPhysics
{
	/** @brief A palette slot the solver does not simulate, which keeps its engine matrix. */
	inline constexpr std::uint32_t kStaticBone = 0xFFFFFFFFu;

	/** @brief Three rows of a 3x4 matrix, row major, translation in the fourth column: the layout of one bone in the engine's skinning buffers. */
	using SkinRows = std::array<float, 12>;

	/**
	 * @brief Packs a skin-to-bone transform as SkinRows with its scale folded into the rotation.
	 * @param a_rotation The transform's 3x3 rotation, row major.
	 */
	[[nodiscard]] inline SkinRows PackSkinToBone(const float (&a_rotation)[3][3], float a_scale, float a_translationX, float a_translationY, float a_translationZ) noexcept
	{
		return { a_rotation[0][0] * a_scale, a_rotation[0][1] * a_scale, a_rotation[0][2] * a_scale, a_translationX,
			a_rotation[1][0] * a_scale, a_rotation[1][1] * a_scale, a_rotation[1][2] * a_scale, a_translationY,
			a_rotation[2][0] * a_scale, a_rotation[2][1] * a_scale, a_rotation[2][2] * a_scale, a_translationZ };
	}

	/**
	 * @brief The matrix the engine uploads for a bone: its world transform composed with its skin-to-bone transform.
	 * @param a_world The bone's world pose as the solver tracks it, which carries no scale.
	 * @param a_worldScale The scale of the bone's node, which the solver leaves untouched.
	 * @param a_skinToBone The bone's skin-to-bone transform from PackSkinToBone.
	 */
	[[nodiscard]] inline SkinRows ComposeSkinRows(const Transform& a_world, float a_worldScale, const SkinRows& a_skinToBone) noexcept
	{
		float rotation[3][3];
		ToRotationMatrix(a_world.rotation, rotation);
		const float translation[3] = { a_world.translation.x, a_world.translation.y, a_world.translation.z };
		SkinRows result{};
		for (int row = 0; row < 3; ++row) {
			for (int column = 0; column < 4; ++column) {
				float sum = 0.0f;
				for (int inner = 0; inner < 3; ++inner)
					sum += rotation[row][inner] * a_skinToBone[static_cast<std::size_t>(inner * 4 + column)];
				result[static_cast<std::size_t>(row * 4 + column)] = sum * a_worldScale;
			}
			result[static_cast<std::size_t>(row * 4 + 3)] += translation[row];
		}
		return result;
	}

	/** @brief Inverts a 3x4 affine matrix whose rows are stored as SkinRows. Returns false for a singular or non-finite matrix. */
	[[nodiscard]] inline bool InvertSkinRows(const SkinRows& a_rows, SkinRows& a_out) noexcept
	{
		const float a00 = a_rows[0], a01 = a_rows[1], a02 = a_rows[2], tx = a_rows[3];
		const float a10 = a_rows[4], a11 = a_rows[5], a12 = a_rows[6], ty = a_rows[7];
		const float a20 = a_rows[8], a21 = a_rows[9], a22 = a_rows[10], tz = a_rows[11];
		const float c00 = a11 * a22 - a12 * a21;
		const float c01 = a12 * a20 - a10 * a22;
		const float c02 = a10 * a21 - a11 * a20;
		const float determinant = a00 * c00 + a01 * c01 + a02 * c02;
		if (!std::isfinite(determinant) || std::fabs(determinant) <= 1e-12f)
			return false;
		const float inverse = 1.0f / determinant;
		const float i00 = c00 * inverse;
		const float i01 = (a02 * a21 - a01 * a22) * inverse;
		const float i02 = (a01 * a12 - a02 * a11) * inverse;
		const float i10 = c01 * inverse;
		const float i11 = (a00 * a22 - a02 * a20) * inverse;
		const float i12 = (a02 * a10 - a00 * a12) * inverse;
		const float i20 = c02 * inverse;
		const float i21 = (a01 * a20 - a00 * a21) * inverse;
		const float i22 = (a00 * a11 - a01 * a10) * inverse;
		const float itx = -(i00 * tx + i01 * ty + i02 * tz);
		const float ity = -(i10 * tx + i11 * ty + i12 * tz);
		const float itz = -(i20 * tx + i21 * ty + i22 * tz);
		a_out = { i00, i01, i02, itx, i10, i11, i12, ity, i20, i21, i22, itz };
		for (const float value : a_out) {
			if (!std::isfinite(value))
				return false;
		}
		return true;
	}
}
