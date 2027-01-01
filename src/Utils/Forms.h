#pragma once

#include "Utils/TestBench/CrowdRecipe.h"

namespace Util
{
	/** @return FormatFormKey's text for a form, empty for none and for one made in this session. */
	[[nodiscard]] inline std::string FormKeyOf(const RE::TESForm* a_form)
	{
		const auto* file = a_form && !a_form->IsDynamicForm() ? a_form->GetFile(0) : nullptr;
		return file ? TestBench::FormatFormKey({ std::string(file->GetFilename()), a_form->GetLocalFormID() }) : std::string();
	}

	/** @brief Whether an armor is worn as hair: it takes a hair slot and, unlike a hood or a helmet, not the head. */
	[[nodiscard]] inline bool IsWig(const RE::TESObjectARMO& a_armor)
	{
		using Slot = RE::BGSBipedObjectForm::BipedObjectSlot;
		return (a_armor.HasPartOf(Slot::kHair) || a_armor.HasPartOf(Slot::kLongHair)) && !a_armor.HasPartOf(Slot::kHead);
	}
}
