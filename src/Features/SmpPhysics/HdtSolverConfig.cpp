#include "Features/SmpPhysics/HdtSolverConfig.h"

#include <nlohmann/json.hpp>

#include <algorithm>

namespace SmpPhysics
{
	namespace
	{
		/** @brief One section of a configuration file; an empty object when the text does not parse or has no such section. */
		nlohmann::json ReadSection(std::string_view a_text, const char* a_section)
		{
			constexpr std::string_view kByteOrderMark = "\xEF\xBB\xBF";
			if (a_text.starts_with(kByteOrderMark))
				a_text.remove_prefix(kByteOrderMark.size());
			const nlohmann::json document = nlohmann::json::parse(a_text, nullptr, false, true);
			if (!document.is_object())
				return nlohmann::json::object();
			const auto section = document.find(a_section);
			return section != document.end() && section->is_object() ? *section : nlohmann::json::object();
		}

		void ApplySolverSection(std::string_view a_text, HdtSolverConfig& a_config)
		{
			const nlohmann::json solver = ReadSection(a_text, "solver");
			const auto number = [&solver](const char* a_key, auto a_current) {
				const auto found = solver.find(a_key);
				return found != solver.end() && found->is_number() ? found->get<decltype(a_current)>() : a_current;
			};
			a_config.iterations = std::clamp(number("numIterations", a_config.iterations), 4, 128);
			a_config.erp = std::clamp(number("erp", a_config.erp), 0.01f, 1.0f);
			a_config.minFps = std::clamp(number("min-fps", a_config.minFps), 1, 300);
			a_config.maxSubSteps = std::clamp(number("maxSubSteps", a_config.maxSubSteps), 1, 60);
		}

		void ApplyViewSection(std::string_view a_text, HdtViewRules& a_rules)
		{
			const nlohmann::json smp = ReadSection(a_text, "smp");
			const auto apply = [&smp](const char* a_key, bool& a_value) {
				if (const auto found = smp.find(a_key); found != smp.end() && found->is_boolean())
					a_value = found->get<bool>();
			};
			apply("disableSMPHairWhenWigEquipped", a_rules.disableHairUnderWig);
			apply("disable1stPersonViewPhysics", a_rules.disableInFirstPerson);
			apply("skipDeadActors", a_rules.skipDeadActors);
			apply("hideSMPHairWhenInvisible", a_rules.hideInvisibleHair);
		}
	}

	HdtSolverConfig ParseHdtSolverConfig(std::string_view a_defaults, std::string_view a_user)
	{
		HdtSolverConfig config;
		ApplySolverSection(a_defaults, config);
		ApplySolverSection(a_user, config);
		return config;
	}

	HdtViewRules ParseHdtViewRules(std::string_view a_defaults, std::string_view a_user)
	{
		HdtViewRules rules;
		ApplyViewSection(a_defaults, rules);
		ApplyViewSection(a_user, rules);
		return rules;
	}
}
