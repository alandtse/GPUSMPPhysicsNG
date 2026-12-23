#pragma once

#include <nlohmann/json.hpp>

namespace SmpPhysics
{
	/**
	 * @brief Rewrites a Settings.json saved before settings were combined, so what the player chose carries over.
	 * @details The claim limit takes the lower of the two old limits, or is left out when that is the old default of 128 so the current default applies, and the ground switch stays on when either old one was on.
	 */
	void CarryOverSavedSettings(nlohmann::json& a_document);
}
