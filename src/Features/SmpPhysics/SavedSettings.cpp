#include "Features/SmpPhysics/SavedSettings.h"

#include <algorithm>

namespace SmpPhysics
{
	void CarryOverSavedSettings(nlohmann::json& a_document)
	{
		if (const auto simulated = a_document.find("MaxSimulatedClaims"); simulated != a_document.end()) {
			const int limit = simulated->get<int>();
			a_document["MaxClaims"] = std::min(limit, a_document.value("MaxClaims", limit));
			a_document.erase("MaxSimulatedClaims");
		}
		if (const auto clothFloor = a_document.find("ClothFloor"); clothFloor != a_document.end()) {
			const bool capesStop = clothFloor->get<bool>();
			a_document["WorldFloor"] = capesStop || a_document.value("WorldFloor", true);
			a_document.erase("ClothFloor");
		}
	}
}
