// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#include "ClothSkin.h"

#include "Utils/StringUtils.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string_view>

namespace SmpPhysics
{
	namespace
	{
		bool IsAsciiSpace(char a_character) noexcept
		{
			return a_character == ' ' || a_character == '\t' || a_character == '\n' || a_character == '\r' || a_character == '\f' || a_character == '\v';
		}

		[[nodiscard]] Vec3 BindPoint(const BindTransform& a_bind, const Vec3& a_point) noexcept
		{
			const Vec3 rotated{
				a_bind.rotation[0][0] * a_point.x + a_bind.rotation[0][1] * a_point.y + a_bind.rotation[0][2] * a_point.z,
				a_bind.rotation[1][0] * a_point.x + a_bind.rotation[1][1] * a_point.y + a_bind.rotation[1][2] * a_point.z,
				a_bind.rotation[2][0] * a_point.x + a_bind.rotation[2][1] * a_point.y + a_bind.rotation[2][2] * a_point.z
			};
			return a_bind.translation + rotated * a_bind.scale;
		}

		/** @brief The bone's own origin in skin space. */
		[[nodiscard]] Vec3 BindOrigin(const BindTransform& a_bind) noexcept
		{
			const Vec3 moved = a_bind.translation * (a_bind.scale != 0.0f ? -1.0f / a_bind.scale : 0.0f);
			return {
				a_bind.rotation[0][0] * moved.x + a_bind.rotation[1][0] * moved.y + a_bind.rotation[2][0] * moved.z,
				a_bind.rotation[0][1] * moved.x + a_bind.rotation[1][1] * moved.y + a_bind.rotation[2][1] * moved.z,
				a_bind.rotation[0][2] * moved.x + a_bind.rotation[1][2] * moved.y + a_bind.rotation[2][2] * moved.z
			};
		}
	}

	namespace
	{
		Vec3 SkinOneVertex(const ClothSkin& a_skin, const SkinnedVertex& a_vertex, std::size_t a_boneCount, const std::vector<Transform>& a_boneWorld)
		{
			Vec3 blended{};
			float total = 0.0f;
			for (std::size_t slot = 0; slot < Util::kSkinInfluences; ++slot) {
				const int bone = a_vertex.bone[slot];
				const float weight = a_vertex.weight[slot];
				if (bone < 0 || static_cast<std::size_t>(bone) >= a_boneCount || !(weight > 0.0f))
					continue;
				const auto index = static_cast<std::size_t>(bone);
				const Vec3 bonePoint = BindPoint(a_skin.bones[index].bind, a_vertex.position);
				blended = blended + a_boneWorld[index].TransformPoint(bonePoint) * weight;
				total += weight;
			}
			const Vec3 skinned = total > 0.0f && std::isfinite(total) ? blended / total : a_vertex.position;
			return IsFiniteVector(skinned) ? skinned : a_vertex.position;
		}
	}

	std::string_view TrimAscii(std::string_view a_text) noexcept
	{
		std::size_t begin = 0;
		std::size_t end = a_text.size();
		while (begin < end && IsAsciiSpace(a_text[begin]))
			++begin;
		while (end > begin && IsAsciiSpace(a_text[end - 1]))
			--end;
		return a_text.substr(begin, end - begin);
	}

	bool IsRenamedBoneName(std::string_view a_name) noexcept
	{
		constexpr std::string_view renamed{ "hdtSSEPhysics_AutoRename_" };
		return a_name.starts_with(renamed);
	}

	std::string_view OriginalBoneName(std::string_view a_name) noexcept
	{
		const std::size_t space = a_name.find(' ');
		return IsRenamedBoneName(a_name) && space != std::string_view::npos ? a_name.substr(space + 1) : a_name;
	}

	BindTransform ScaledBind(const BindTransform& a_bind, float a_boneScale) noexcept
	{
		BindTransform bind = a_bind;
		bind.scale *= a_boneScale;
		bind.translation = bind.translation * a_boneScale;
		return bind;
	}

	float ClothSkinArea(const ClothSkin& a_skin)
	{
		float area = 0.0f;
		for (const std::array<std::uint32_t, 3>& triangle : a_skin.triangles) {
			if (triangle[0] >= a_skin.vertices.size() || triangle[1] >= a_skin.vertices.size() || triangle[2] >= a_skin.vertices.size())
				continue;
			const Vec3& first = a_skin.vertices[triangle[0]].position;
			const Vec3& second = a_skin.vertices[triangle[1]].position;
			const Vec3& third = a_skin.vertices[triangle[2]].position;
			if (!IsFiniteVector(first) || !IsFiniteVector(second) || !IsFiniteVector(third))
				continue;
			const float twiceArea = Length(Cross(second - first, third - first));
			if (std::isfinite(twiceArea) && twiceArea > kMinimumTriangleArea)
				area += 0.5f * twiceArea;
		}
		return area;
	}

	std::vector<Vec3> SkinClothVertices(const ClothSkin& a_skin, const std::vector<Transform>& a_boneWorld)
	{
		const std::size_t boneCount = std::min(a_skin.bones.size(), a_boneWorld.size());
		std::vector<Vec3> positions;
		positions.reserve(a_skin.vertices.size());
		for (const SkinnedVertex& vertex : a_skin.vertices)
			positions.push_back(SkinOneVertex(a_skin, vertex, boneCount, a_boneWorld));
		return positions;
	}

	std::vector<float> ClothPinWeights(const ClothSkin& a_skin, const std::vector<std::string>& a_pinBones)
	{
		std::vector<std::string_view> pins;
		pins.reserve(a_pinBones.size());
		for (const std::string& pin : a_pinBones)
			pins.push_back(TrimAscii(pin));
		std::vector<bool> pinBone(a_skin.bones.size(), false);
		for (std::size_t bone = 0; bone < a_skin.bones.size(); ++bone) {
			const std::string_view name = TrimAscii(a_skin.bones[bone].name);
			pinBone[bone] = std::ranges::any_of(pins, [name](std::string_view a_pin) { return Util::IEquals(name, a_pin); });
		}

		std::vector<float> weights;
		weights.reserve(a_skin.vertices.size());
		for (const SkinnedVertex& vertex : a_skin.vertices) {
			float total = 0.0f;
			float pinned = 0.0f;
			for (std::size_t slot = 0; slot < Util::kSkinInfluences; ++slot) {
				const int bone = vertex.bone[slot];
				const float weight = vertex.weight[slot];
				if (bone < 0 || static_cast<std::size_t>(bone) >= a_skin.bones.size() || !(weight > 0.0f))
					continue;
				total += weight;
				if (pinBone[static_cast<std::size_t>(bone)])
					pinned += weight;
			}
			const float share = total > 0.0f && std::isfinite(total) ? pinned / total : 0.0f;
			weights.push_back(std::isfinite(share) ? std::clamp(share, 0.0f, 1.0f) : 0.0f);
		}
		return weights;
	}

	ClothSourceMesh MakeClothSource(const ClothSkin& a_skin, const std::vector<Transform>& a_boneWorld, const std::vector<std::string>& a_pinBones)
	{
		ClothSourceMesh source;
		source.positions = SkinClothVertices(a_skin, a_boneWorld);
		source.triangles = a_skin.triangles;
		source.pinWeight = ClothPinWeights(a_skin, a_pinBones);
		return source;
	}

	namespace
	{
		/** @brief For each particle, the lowest-index vertex welded into it whose weight reaches a_threshold, or kNoPinVertex. */
		std::vector<std::uint32_t> FirstVertexPerParticle(const ClothBuild& a_build, const std::vector<float>& a_weights, float a_threshold)
		{
			std::vector<std::uint32_t> representative(a_build.mesh.particles.size(), kNoPinVertex);
			const std::size_t vertexCount = std::min(a_build.vertexToParticle.size(), a_weights.size());
			for (std::size_t vertex = 0; vertex < vertexCount; ++vertex) {
				const std::uint32_t particle = a_build.vertexToParticle[vertex];
				if (particle >= representative.size() || representative[particle] != kNoPinVertex || !(a_weights[vertex] >= a_threshold))
					continue;
				representative[particle] = static_cast<std::uint32_t>(vertex);
			}
			return representative;
		}
	}

	std::vector<ClothPinBinding> ClothPinBindings(const ClothBuild& a_build, const std::vector<float>& a_pinWeights, float a_pinThreshold)
	{
		const std::vector<std::uint32_t> representative = FirstVertexPerParticle(a_build, a_pinWeights, a_pinThreshold);
		std::vector<ClothPinBinding> bindings;
		for (std::size_t particle = 0; particle < representative.size(); ++particle) {
			if (a_build.mesh.particles[particle].inverseMass == 0.0f && representative[particle] != kNoPinVertex)
				bindings.push_back({ static_cast<std::uint32_t>(particle), representative[particle] });
		}
		return bindings;
	}

	std::vector<std::pair<std::uint32_t, Vec3>> ClothPinTargets(
		const std::vector<ClothPinBinding>& a_bindings, const ClothSkin& a_skin, const std::vector<Transform>& a_boneWorld)
	{
		const std::size_t boneCount = std::min(a_skin.bones.size(), a_boneWorld.size());
		std::vector<std::pair<std::uint32_t, Vec3>> targets;
		targets.reserve(a_bindings.size());
		for (const ClothPinBinding& binding : a_bindings) {
			if (binding.vertex < a_skin.vertices.size())
				targets.push_back({ binding.particle, SkinOneVertex(a_skin, a_skin.vertices[binding.vertex], boneCount, a_boneWorld) });
		}
		return targets;
	}

	std::vector<std::uint32_t> ClothParticleVertices(const ClothBuild& a_build)
	{
		const std::vector<float> everyVertex(a_build.vertexToParticle.size(), 0.0f);
		return FirstVertexPerParticle(a_build, everyVertex, 0.0f);
	}

	bool ClothSideFlipped(const Vec3& a_actualOffset, const Vec3& a_skinnedOffset)
	{
		const float actual = std::hypot(a_actualOffset.x, a_actualOffset.y);
		const float skinned = std::hypot(a_skinnedOffset.x, a_skinnedOffset.y);
		if (!std::isfinite(actual) || !std::isfinite(skinned) || actual < kClothSideMinOffset || skinned < kClothSideMinOffset)
			return false;
		return (a_actualOffset.x * a_skinnedOffset.x + a_actualOffset.y * a_skinnedOffset.y) / (actual * skinned) < kClothSideFlipCosine;
	}

	float ClothRideLift(float a_previousZ, float a_currentZ, bool a_grounded)
	{
		const float lift = a_currentZ - a_previousZ;
		return a_grounded && std::isfinite(lift) ? lift : 0.0f;
	}

	ClothFacingBinding BindClothFacing(const ClothBuild& a_build, const ClothSkin& a_skin, const std::vector<ClothPinBinding>& a_pins)
	{
		std::vector<float> weights(a_skin.bones.size(), 0.0f);
		float total = 0.0f;
		for (const ClothPinBinding& pin : a_pins) {
			if (pin.vertex >= a_skin.vertices.size())
				continue;
			const SkinnedVertex& vertex = a_skin.vertices[pin.vertex];
			for (std::size_t slot = 0; slot < Util::kSkinInfluences; ++slot) {
				const int bone = vertex.bone[slot];
				if (bone < 0 || static_cast<std::size_t>(bone) >= weights.size() || !(vertex.weight[slot] > 0.0f) || !std::isfinite(vertex.weight[slot]))
					continue;
				weights[static_cast<std::size_t>(bone)] += vertex.weight[slot];
				total += vertex.weight[slot];
			}
		}
		ClothFacingBinding binding;
		if (!(total > 0.0f))
			return binding;
		for (std::size_t bone = 0; bone < weights.size(); ++bone) {
			if (weights[bone] > 0.0f)
				binding.spine = binding.spine + BindOrigin(a_skin.bones[bone].bind) * (weights[bone] / total);
		}
		Vec3 middle{};
		std::size_t count = 0;
		const std::vector<std::uint32_t> particleVertices = ClothParticleVertices(a_build);
		for (std::size_t particle = 0; particle < particleVertices.size(); ++particle) {
			if (particleVertices[particle] >= a_skin.vertices.size() || !(a_build.mesh.particles[particle].inverseMass > 0.0f))
				continue;
			middle = middle + a_skin.vertices[particleVertices[particle]].position;
			++count;
		}
		if (count == 0)
			return binding;
		Vec3 offset = middle * (1.0f / static_cast<float>(count)) - binding.spine;
		offset.z = 0.0f;
		const float distance = Length(offset);
		if (!std::isfinite(distance) || distance < kClothMinMiddle)
			return binding;
		binding.rest = offset / distance;
		for (std::size_t bone = 0; bone < weights.size(); ++bone) {
			if (weights[bone] > 0.0f)
				binding.bones.emplace_back(static_cast<std::uint32_t>(bone), weights[bone] / total);
		}
		return binding;
	}

	ClothFacing PoseClothFacing(const ClothFacingBinding& a_binding, const ClothSkin& a_skin, const std::vector<Transform>& a_boneWorld)
	{
		Vec3 spine{};
		Vec3 rest{};
		Vec3 up{};
		for (const auto& [bone, share] : a_binding.bones) {
			if (bone >= a_skin.bones.size() || bone >= a_boneWorld.size())
				return {};
			const auto posed = [&](const Vec3& a_point) { return a_boneWorld[bone].TransformPoint(BindPoint(a_skin.bones[bone].bind, a_point)); };
			const Vec3 origin = posed(a_binding.spine);
			spine = spine + origin * share;
			rest = rest + (posed(a_binding.spine + a_binding.rest) - origin) * share;
			up = up + (posed(a_binding.spine + Vec3{ 0.0f, 0.0f, 1.0f }) - origin) * share;
		}
		const float upright = Length(up);
		rest.z = 0.0f;
		const float level = Length(rest);
		if (!IsFiniteVector(spine) || !std::isfinite(upright) || !std::isfinite(level) || !(level > 0.0f) || !(up.z > kClothUprightCosine * upright))
			return {};
		return { spine, rest / level };
	}

	std::vector<ClothSwingBinding> ClothSwingBindings(const ClothBuild& a_build, float a_swing)
	{
		std::vector<ClothSwingBinding> bindings;
		if (!std::isfinite(a_swing) || !(a_swing > 0.0f))
			return bindings;
		const std::vector<std::uint32_t> representative = ClothParticleVertices(a_build);
		std::vector<float> reach(a_build.mesh.particles.size(), 0.0f);
		for (const ClothTether& tether : a_build.mesh.tethers) {
			if (tether.particle < reach.size() && std::isfinite(tether.maxLength) && (reach[tether.particle] == 0.0f || tether.maxLength < reach[tether.particle]))
				reach[tether.particle] = tether.maxLength;
		}
		for (std::size_t particle = 0; particle < representative.size(); ++particle) {
			if (a_build.mesh.particles[particle].inverseMass > 0.0f && representative[particle] != kNoPinVertex && reach[particle] > 0.0f)
				bindings.push_back({ static_cast<std::uint32_t>(particle), representative[particle], reach[particle] * a_swing });
		}
		return bindings;
	}

	std::vector<ClothSwing> ClothSwingTargets(const std::vector<ClothSwingBinding>& a_bindings, const ClothSkin& a_skin, const std::vector<Transform>& a_boneWorld)
	{
		const std::size_t boneCount = std::min(a_skin.bones.size(), a_boneWorld.size());
		std::vector<ClothSwing> targets;
		targets.reserve(a_bindings.size());
		for (const ClothSwingBinding& binding : a_bindings) {
			if (binding.vertex < a_skin.vertices.size())
				targets.push_back({ binding.particle, SkinOneVertex(a_skin, a_skin.vertices[binding.vertex], boneCount, a_boneWorld), binding.radius });
		}
		return targets;
	}

	std::vector<std::array<std::uint32_t, 3>> ClothTrianglesFromIndices(const std::vector<std::uint16_t>& a_indices)
	{
		std::vector<std::array<std::uint32_t, 3>> triangles;
		triangles.reserve(a_indices.size() / 3);
		for (std::size_t index = 0; index + 2 < a_indices.size(); index += 3)
			triangles.push_back({ a_indices[index], a_indices[index + 1], a_indices[index + 2] });
		return triangles;
	}
}
