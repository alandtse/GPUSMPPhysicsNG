#pragma once

#include <cstdint>

namespace SmpPhysics::ActivateGate
{
	/** @brief What the view is on that a held Activate key could take. */
	enum class Aim : std::uint32_t
	{
		None,
		Thing,  ///< The cloth of a banner or another thing nobody wears.
		Person  ///< The hair or clothes of a living character, whom a slow press must still talk to.
	};

	struct Target
	{
		Aim aim{};
		std::uint32_t owner{};  ///< The reference it belongs to, or 0.
	};

	/**
	 * @brief Hooks the player's Activate handler so that holding the key on hair or cloth takes hold of it, as it does with an object.
	 * @details Not for VR, and safe to call more than once. A short press reaches the game unchanged, and so does a long one that has nothing
	 *          to hold. The hold lasts until the next press, which the game does not see.
	 */
	void Install();

	/** @brief What the view is on this frame. Call every frame the key is down. */
	void SetTarget(const Target& a_target) noexcept;

	/** @brief Whether the key is down, so that the view has to be aimed. */
	[[nodiscard]] bool IsDown() noexcept;

	/** @brief Whether what the view is on is to be taken, or kept. */
	[[nodiscard]] bool IsClosed() noexcept;

	/** @brief Ends the hold without a press, as what was held has slipped away. */
	void LetGo() noexcept;
}
