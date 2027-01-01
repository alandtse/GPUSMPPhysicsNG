// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

// Built without the plugin PCH: the SMF header's typedefs conflict with imgui.h.
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX

#include <RE/Skyrim.h>
#include <REX/REX.h>
#include <SKSE/SKSE.h>

#include <algorithm>
#include <cctype>
#include <string>
#include <utility>
#include <vector>

namespace logger = SKSE::log;

#include "SKSEMenuFramework.h"

#include "Utils/StringUtils.h"
#include "ui/LicensesPage.h"
#include "ui/ListSearch.h"
#include "ui/ListView.h"
#include "ui/PressTwice.h"
#include "ui/UiModel.h"

namespace SettingsUi
{
	namespace
	{
		constexpr std::size_t kMaxPages = 6;
		std::vector<Model*> models;

		void Tip(const std::string& a_text)
		{
			constexpr float kTipWidthInCharacters = 35.0f;
			if (a_text.empty() || !ImGuiMCP::IsItemHovered(ImGuiMCP::ImGuiHoveredFlags_AllowWhenDisabled))
				return;
			if (ImGuiMCP::BeginTooltip()) {
				ImGuiMCP::PushTextWrapPos(ImGuiMCP::GetFontSize() * kTipWidthInCharacters);
				ImGuiMCP::TextUnformatted(a_text.c_str());
				ImGuiMCP::PopTextWrapPos();
				ImGuiMCP::EndTooltip();
			}
		}

		void WrappedText(const std::string& a_text, const ImGuiMCP::ImVec4& a_colour)
		{
			ImGuiMCP::PushStyleColor(ImGuiMCP::ImGuiCol_Text, a_colour);
			ImGuiMCP::TextWrapped("%s", a_text.c_str());
			ImGuiMCP::PopStyleColor(1);
		}

		void MutedText(const std::string& a_text)
		{
			constexpr ImGuiMCP::ImVec4 kMuted{ 0.72f, 0.72f, 0.72f, 1.0f };
			WrappedText(a_text, kMuted);
		}

		void RenderStatus(const StatusLine& a_status)
		{
			constexpr ImGuiMCP::ImVec4 kColours[] = { { 0.40f, 0.85f, 0.45f, 1.0f }, { 0.95f, 0.75f, 0.30f, 1.0f }, { 1.0f, 0.45f, 0.45f, 1.0f } };
			WrappedText(a_status.text, kColours[static_cast<std::size_t>(a_status.level)]);
			ImGuiMCP::Separator();
		}

		/** @brief The short answer beside the button pressed last, such as Copied. */
		struct Reply
		{
			std::string button;
			std::string text;
			double until{};
		} reply;

		void SetReply(const std::string& a_button, const char* a_text)
		{
			constexpr double kSecondsShown = 3.0;
			reply = { a_button, a_text, ImGuiMCP::GetTime() + kSecondsShown };
		}

		void ShowReply(const std::string& a_button)
		{
			if (reply.button != a_button || ImGuiMCP::GetTime() >= reply.until)
				return;
			ImGuiMCP::SameLine(0.0f, -1.0f);
			ImGuiMCP::TextUnformatted(reply.text.c_str());
		}

		/** @brief A button that copies a_text and says so. */
		void CopyButton(const char* a_label, const std::string& a_text)
		{
			const std::string id = a_label + a_text;
			if (ImGuiMCP::Button(a_label, { 0, 0 })) {
				ImGuiMCP::SetClipboardText(a_text.c_str());
				SetReply(id, "Copied");
			}
			ShowReply(id);
		}

		/** @brief Draws a filter box above a list of row.items and returns true when an item was clicked; the page scrolls to the selected item when it changes elsewhere. */
		bool RenderList(Row& row, const std::string& a_id)
		{
			if (row.items.empty() && row.itemsFn)
				row.items = row.itemsFn();
			constexpr std::size_t kMaxRows = 300;
			constexpr float kWidth = 420.0f;
			constexpr float kListBoxRows = 8.0f;
			constexpr int kMaxItemState = 3;
			if (!row.hideLabel) {
				ImGuiMCP::TextUnformatted(row.label.c_str());
				Tip(row.tooltip);
			}
			ImGuiMCP::SetNextItemWidth(kWidth);
			ImGuiMCP::InputTextWithHint(("##gsp_filter_" + row.label).c_str(), "Search by name, plugin or file", row.filterText.data(), row.filterText.size());
			if (row.hideLabel)
				Tip(row.tooltip);
			const std::string filter = Util::SearchKey(row.filterText.data());
			if (row.progressFn) {
				const auto [done, total] = row.progressFn();
				if (total) {
					const std::string text = std::format("Scanning physics files: {} of {}", done, total);
					ImGuiMCP::ProgressBar(ScanFraction(done, total), { kWidth, 0.0f }, text.c_str());
				}
			}
			const std::vector<std::string> files = row.itemFilesFn ? row.itemFilesFn() : std::vector<std::string>{};
			const std::vector<std::string> plugins = row.itemPluginsFn ? row.itemPluginsFn() : std::vector<std::string>{};
			std::vector<int> status;
			if (row.itemStatusFn) {
				status = row.itemStatusFn();
				ImGuiMCP::SetNextItemWidth(kWidth);
				const int before = row.showMode;
				ImGuiMCP::Combo(("Show##gsp_show_" + row.label).c_str(), &row.showMode, "Everything\0With physics\0With problems\0", -1);
				if (row.showMode != before && row.showMode != 0 && row.onShowFiltered)
					row.onShowFiltered();
			}
			std::vector<std::string> sortLabels;
			for (const SortChoice& choice : row.sorts)
				sortLabels.push_back(choice.label);
			for (const char* label : { "Default order", "Name A-Z", "Name Z-A" })
				sortLabels.emplace_back(label);
			if (row.itemStatusFn) {
				sortLabels.emplace_back("Worst physics first");
				sortLabels.emplace_back("With physics first");
			}
			if (row.itemBonesFn) {
				sortLabels.emplace_back("Most bones first");
				sortLabels.emplace_back("Fewest bones first");
			}
			std::string joinedSorts;
			for (const std::string& label : sortLabels)
				joinedSorts += label + '\0';
			if (!row.sortStarted) {
				row.sortStarted = true;
				row.sortIndex = static_cast<int>(row.sorts.size()) + 1;
			}
			row.sortIndex = std::clamp(row.sortIndex, 0, static_cast<int>(sortLabels.size()) - 1);
			ImGuiMCP::SetNextItemWidth(kWidth);
			ImGuiMCP::Combo(("Sort by##gsp_sort_" + row.label).c_str(), &row.sortIndex, joinedSorts.c_str(), -1);
			constexpr std::size_t kSortsWithoutScan = 3;
			if (!row.scanAsked && row.onShowFiltered && static_cast<std::size_t>(row.sortIndex) >= row.sorts.size() + kSortsWithoutScan) {
				row.scanAsked = true;
				row.onShowFiltered();
			}
			std::vector<int> order;
			std::vector<std::string> badges;
			if (static_cast<std::size_t>(row.sortIndex) < row.sorts.size()) {
				const SortChoice& choice = row.sorts[static_cast<std::size_t>(row.sortIndex)];
				order = choice.orderFn ? choice.orderFn() : std::vector<int>{};
				badges = choice.badgeFn ? choice.badgeFn() : std::vector<std::string>{};
			} else {
				constexpr Sort kBuiltIn[] = { Sort::Natural, Sort::NameAscending, Sort::NameDescending, Sort::WorstFirst, Sort::HasPhysicsFirst, Sort::MostBones, Sort::FewestBones };
				const std::vector<int> bones = row.itemBonesFn ? row.itemBonesFn() : std::vector<int>{};
				order = SortedOrder(kBuiltIn[static_cast<std::size_t>(row.sortIndex) - row.sorts.size()], row.items, status, bones);
			}
			if (order.size() != row.items.size())
				order.clear();
			const auto statusOf = [&status](std::size_t a_index) { return a_index < status.size() ? status[a_index] : 0; };
			const int selected = row.selectedFn ? row.selectedFn() : *row.intValue;
			const bool scroll = ShouldScroll(selected, row.lastSelected, row.pickedIndex);
			if (selected != row.lastSelected)
				row.pickedIndex = -1;
			bool clicked = false;
			if (!row.items.empty()) {
				const bool previous = ImGuiMCP::Button(("Previous##gsp_prev_" + row.label).c_str(), { 0, 0 });
				ImGuiMCP::SameLine(0.0f, -1.0f);
				const bool next = ImGuiMCP::Button(("Next##gsp_next_" + row.label).c_str(), { 0, 0 });
				if (previous || next) {
					std::vector<std::string> lowerNames;
					lowerNames.reserve(row.items.size());
					for (std::size_t index = 0; index < row.items.size(); ++index)
						lowerNames.push_back(SearchText(row.items[index], index < files.size() ? files[index] : std::string_view{}, index < plugins.size() ? plugins[index] : std::string_view{}));
					const int target = StepVisible(lowerNames, filter, row.showMode, status, selected, next ? 1 : -1, order);
					if (target != selected) {
						*row.intValue = target;
						clicked = true;
						if (row.onActivated)
							row.onActivated();
					}
				}
			}
			if (ImGuiMCP::BeginListBox(a_id.c_str(), { kWidth, kListBoxRows * ImGuiMCP::GetTextLineHeightWithSpacing() })) {
				std::size_t shown = 0;
				std::size_t hidden = 0;
				for (std::size_t position = 0; position < row.items.size(); ++position) {
					const std::size_t index = order.empty() ? position : static_cast<std::size_t>(order[position]);
					const std::string& name = row.items[index];
					constexpr const char* kStateTags[] = { "", "  [OK]", "  [REPAIRED]", "  [FAULT]" };
					const int state = std::clamp(statusOf(index), 0, kMaxItemState);
					if (!RowVisible(SearchText(name, index < files.size() ? files[index] : std::string_view{}, index < plugins.size() ? plugins[index] : std::string_view{}), filter, row.showMode, state))
						continue;
					if (shown >= kMaxRows) {
						++hidden;
						continue;
					}
					++shown;
					const bool isSelected = static_cast<int>(index) == selected;
					const bool coloured = state > 0;
					if (coloured) {
						constexpr ImGuiMCP::ImVec4 kColours[] = { { 0.40f, 0.85f, 0.45f, 1.0f }, { 0.95f, 0.65f, 0.10f, 1.0f }, { 0.95f, 0.35f, 0.35f, 1.0f } };
						ImGuiMCP::PushStyleColor(ImGuiMCP::ImGuiCol_Text, kColours[state - 1]);
					}
					if (ImGuiMCP::Selectable((name + kStateTags[state] + (index < badges.size() && !badges[index].empty() ? "  [" + badges[index] + "]" : std::string{}) + "##gsp_item_" + std::to_string(index)).c_str(), isSelected,
							row.onActivated ? ImGuiMCP::ImGuiSelectableFlags_AllowDoubleClick : 0, { 0, 0 })) {
						*row.intValue = static_cast<int>(index);
						row.pickedIndex = static_cast<int>(index);
						clicked = true;
					}
					if (row.itemTipFn && ImGuiMCP::IsItemHovered())
						Tip(row.itemTipFn(static_cast<int>(index)));
					if (row.onActivated && ImGuiMCP::IsItemHovered() && ImGuiMCP::IsMouseDoubleClicked(0))
						row.onActivated();
					if (coloured)
						ImGuiMCP::PopStyleColor(1);
					if (isSelected && scroll)
						ImGuiMCP::SetScrollHereY(0.5f);
				}
				if (hidden)
					ImGuiMCP::TextDisabled("%zu more match; type to narrow the list.", hidden);
				ImGuiMCP::EndListBox();
			}
			row.lastSelected = selected;
			return clicked;
		}

		void RenderPage(Model* model)
		{
			if (!model)
				return;
			if (model->alerts) {
				constexpr ImGuiMCP::ImVec4 kAlertBackground{ 0.45f, 0.05f, 0.05f, 1.0f };
				constexpr ImGuiMCP::ImVec4 kAlertText{ 1.0f, 0.92f, 0.92f, 1.0f };
				const std::vector<std::string> alerts = model->alerts();
				if (!alerts.empty()) {
					ImGuiMCP::PushStyleColor(ImGuiMCP::ImGuiCol_ChildBg, kAlertBackground);
					ImGuiMCP::PushStyleColor(ImGuiMCP::ImGuiCol_Text, kAlertText);
					if (ImGuiMCP::BeginChild("##gsp_alerts", { 0, 0 }, ImGuiMCP::ImGuiChildFlags_Border | ImGuiMCP::ImGuiChildFlags_AutoResizeY, 0)) {
						for (const std::string& alert : alerts)
							ImGuiMCP::TextWrapped("%s", alert.c_str());
					}
					ImGuiMCP::EndChild();
					ImGuiMCP::PopStyleColor(2);
				}
			}
			if (model->status)
				RenderStatus(model->status());
			bool folded = false;
			for (Row& row : model->rows) {
				const bool hidden = row.shown && !row.shown();
				if (row.kind == Row::Kind::Section) {
					folded = hidden || !ImGuiMCP::CollapsingHeader((row.label + "##gsp_section").c_str(), row.startsOpen ? ImGuiMCP::ImGuiTreeNodeFlags_DefaultOpen : 0);
					continue;
				}
				if (hidden || folded)
					continue;
				const std::string id = row.label + "##gsp_" + row.label;
				bool changed = false;
				const bool disabled = row.enabled && !row.enabled();
				if (disabled)
					ImGuiMCP::BeginDisabled(true);
				switch (row.kind) {
				case Row::Kind::Checkbox:
					changed = ImGuiMCP::Checkbox(id.c_str(), row.boolValue);
					Tip(row.tooltip);
					break;
				case Row::Kind::Slider:
					changed = ImGuiMCP::SliderFloat(id.c_str(), row.floatValue, row.minimum, row.maximum, row.format, ImGuiMCP::ImGuiSliderFlags_AlwaysClamp);
					Tip(row.tooltip);
					break;
				case Row::Kind::IntSlider:
					changed = ImGuiMCP::SliderInt(id.c_str(), row.intValue, static_cast<int>(row.minimum), static_cast<int>(row.maximum), row.format, ImGuiMCP::ImGuiSliderFlags_AlwaysClamp);
					Tip(row.tooltip);
					break;
				case Row::Kind::Header:
					ImGuiMCP::SeparatorText(row.label.c_str());
					break;
				case Row::Kind::Section:
					break;
				case Row::Kind::Note:
					MutedText(row.textFn ? row.textFn() : row.label);
					if (row.tooltipFn && ImGuiMCP::IsItemHovered())
						Tip(row.tooltipFn());
					break;
				case Row::Kind::Button:
					if (row.sameLine)
						ImGuiMCP::SameLine(0.0f, -1.0f);
					{
						const std::string copy = row.clipboardFn ? row.clipboardFn() : std::string();
						const bool noText = row.clipboardFn && copy.empty();
						if (noText)
							ImGuiMCP::BeginDisabled(true);
						changed = ImGuiMCP::Button(id.c_str(), { 0, 0 });
						if (noText)
							ImGuiMCP::EndDisabled();
						Tip(row.tooltip);
						if (changed && !copy.empty()) {
							ImGuiMCP::SetClipboardText(copy.c_str());
							SetReply(id, "Copied");
						}
						ShowReply(id);
					}
					break;
				case Row::Kind::Combo:
					{
						if (row.liveItems) {
							row.joinedItems.clear();
							row.items.clear();
						}
						if (row.joinedItems.empty()) {
							if (row.items.empty() && row.itemsFn)
								row.items = row.itemsFn();
							for (const std::string& item : row.items) {
								row.joinedItems += item;
								row.joinedItems.push_back('\0');
							}
							if (row.joinedItems.empty())
								row.joinedItems.assign("(none)", sizeof("(none)"));
						}
						if (row.selectedFn)
							*row.intValue = row.selectedFn();
						constexpr float kComboWidth = 300.0f;
						ImGuiMCP::SetNextItemWidth(kComboWidth);
						changed = ImGuiMCP::Combo(id.c_str(), row.intValue, row.joinedItems.c_str(), -1);
						Tip(row.tooltip);
					}
					break;
				case Row::Kind::List:
					changed = RenderList(row, id);
					break;
				}
				const bool released = row.onReleased && ImGuiMCP::IsItemDeactivatedAfterEdit();
				if (!row.note.empty())
					MutedText(row.note);
				if (disabled)
					ImGuiMCP::EndDisabled();
				if (changed && row.onChanged)
					row.onChanged();
				if (released)
					row.onReleased();
			}
			if (model->claims) {
				const std::vector<ClaimLine> lines = model->claims();
				if (lines.empty())
					MutedText("Nobody nearby wears anything with physics.");
				const std::string* group = nullptr;
				for (const ClaimLine& line : lines) {
					if (!group || *group != line.group)
						ImGuiMCP::SeparatorText(line.group.c_str());
					group = &line.group;
					if (line.enabled < 0) {
						MutedText(line.text);
						continue;
					}
					ImGuiMCP::PushID(static_cast<int>(line.id));
					bool enabled = line.enabled != 0;
					if (ImGuiMCP::Checkbox("##gpu", &enabled) && model->onEnabled)
						model->onEnabled(line.id, enabled);
					ImGuiMCP::SameLine(0.0f, -1.0f);
					ImGuiMCP::TextUnformatted((line.state.empty() ? line.text : line.text + "  [holding still: " + line.state + "]").c_str());
					if (model->onRemember) {
						if (ImGuiMCP::Button("Always use CPU for this file##gsp_keep_file", { 0, 0 }))
							model->onRemember(line.id, false);
						Tip("Leaves this physics file to hdtSMP64 on every character. Remembered in every save.");
						if (line.canRememberBase) {
							ImGuiMCP::SameLine(0.0f, -1.0f);
							if (ImGuiMCP::Button("Only on characters of this type##gsp_keep_base", { 0, 0 }))
								model->onRemember(line.id, true);
							Tip("Leaves this physics file to hdtSMP64 on this character and others made from the same base. Remembered in every save.");
						}
					}
					ImGuiMCP::PopID();
				}
			}
			if (model->rules) {
				const std::vector<std::string> saved = model->rules();
				ImGuiMCP::SeparatorText("Always on the CPU");
				if (saved.empty())
					MutedText("Nothing. Use the Always use CPU buttons above to add a file.");
				for (std::size_t index = 0; index < saved.size(); ++index) {
					ImGuiMCP::PushID(static_cast<int>(index));
					if (ImGuiMCP::Button("Remove##gsp_rule_remove", { 0, 0 }) && model->onRemoveRule)
						model->onRemoveRule(index);
					ImGuiMCP::SameLine(0.0f, -1.0f);
					ImGuiMCP::TextUnformatted(saved[index].c_str());
					ImGuiMCP::PopID();
				}
			}
			if (model->reports) {
				const std::vector<ReportBlock> blocks = model->reports();
				if (blocks.empty())
					MutedText("No problems found so far.");
				std::string all;
				for (const ReportBlock& block : blocks)
					all += block.text + '\n';
				if (!blocks.empty())
					CopyButton("Copy everything##gsp_report_copy_all", all);
				for (std::size_t index = 0; index < blocks.size(); ++index) {
					ImGuiMCP::PushID(static_cast<int>(index));
					if (ImGuiMCP::CollapsingHeader((blocks[index].title + "##gsp_report_header").c_str(), 0)) {
						ImGuiMCP::TextWrapped("%s", blocks[index].text.c_str());
						CopyButton("Copy##gsp_report_copy", blocks[index].text);
					}
					ImGuiMCP::PopID();
				}
			}
			if (!model->showFooter)
				return;
			ImGuiMCP::Separator();
			// One line in either state: a line that went away on Save would put Reset under the pointer.
			if (model->unsaved)
				MutedText(model->unsaved() ? "You have unsaved changes. They work now, but are lost when you close the game." : "Your settings are saved.");
			if (model->onSave) {
				const std::string id = "Save settings##gsp_save";
				if (ImGuiMCP::Button(id.c_str(), { 0, 0 }))
					SetReply(id, model->onSave() ? "Saved" : "Could not write Settings.json");
				ShowReply(id);
			}
			if (model->onReset) {
				PressTwice& reset = model->reset;
				const std::string id = "gsp_reset";
				const bool armed = reset.Armed(ImGuiMCP::GetTime());
				if (ImGuiMCP::Button(armed ? "Press again to reset everything###gsp_reset" : "Reset everything to defaults###gsp_reset", { 0, 0 }) && reset.Press(ImGuiMCP::GetTime())) {
					model->onReset();
					SetReply(id, "Reset. Save settings to keep it.");
				}
				Tip("Puts every setting on every page back to its default. Your Always on the CPU list is kept.");
				ShowReply(id);
			}
		}
	}

	namespace
	{
		template <std::size_t N>
		void RenderNth()
		{
			RenderPage(N < models.size() ? models[N] : nullptr);
		}
		constexpr void (*kRenderers[kMaxPages])() = { RenderNth<0>, RenderNth<1>, RenderNth<2>, RenderNth<3>, RenderNth<4>, RenderNth<5> };
	}

	void Register(const std::vector<Model*>& a_models)
	{
		if (!SKSEMenuFramework::IsInstalled()) {
			logger::info("SKSE Menu Framework not installed; in-game settings disabled.");
			return;
		}
		models = a_models;
		if (models.size() > kMaxPages)
			models.resize(kMaxPages);
		// The header caches the module handle in a static initialised when this DLL loads, which is null if SKSEMenuFramework.dll loads after us.
		menuFramework = GetModuleHandle(L"SKSEMenuFramework");
		SKSEMenuFramework::SetSection("GPU SMP Physics NG");
		for (std::size_t page = 0; page < models.size(); ++page)
			SKSEMenuFramework::AddSectionItem(models[page]->title, kRenderers[page]);
		AddLicensesPage();
		logger::info("Registered SMF page (framework v{:.1f}).", SKSEMenuFramework::GetMenuFrameworkVersion());
	}
}
