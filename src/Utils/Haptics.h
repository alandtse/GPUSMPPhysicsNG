// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "smp/GripHaptics.h"

#include <cstddef>
#include <cstdint>

/**
 * @brief Vibrates the VR controllers the way HIGGS does: a running event sends its strength again every 5 ms.
 * @details A frame is too long between two pulses, so one thread does it for both hands; it sleeps while nothing plays.
 */
namespace Util::Haptics
{
	/** @brief Starts an event on a hand, 0 for the left and 1 for the right, over what already plays there; the stronger of the two is felt. */
	void Play(std::size_t a_hand, const SmpPhysics::HapticEvent& a_event);
	/** @brief Pulses sent to the controllers since the game started. */
	[[nodiscard]] std::uint32_t PulsesSent();
}
