#include "Features/SmpPhysics/SavedSettings.h"

#include <algorithm>

namespace SmpPhysics
{
	namespace
	{
		constexpr int kFormerDefaultClaims = 128;
	}

	void CarryOverSavedSettings(nlohmann::json& a_document)
	{
		if (const auto simulated = a_document.find("MaxSimulatedClaims"); simulated != a_document.end()) {
			const int limit = simulated->get<int>();
			const int lower = std::min(limit, a_document.value("MaxClaims", limit));
			if (lower == kFormerDefaultClaims)
				a_document.erase("MaxClaims");
			else
				a_document["MaxClaims"] = lower;
			a_document.erase("MaxSimulatedClaims");
		}
		if (const auto clothFloor = a_document.find("ClothFloor"); clothFloor != a_document.end()) {
			const bool capesStop = clothFloor->get<bool>();
			a_document["WorldFloor"] = capesStop || a_document.value("WorldFloor", true);
			a_document.erase("ClothFloor");
		}
	}
}
