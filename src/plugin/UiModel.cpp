#include "pch.h"

#include "plugin/UiModel.h"

#include "Globals.h"
#include "Utils/D3D.h"
#include "Utils/DevBenchUx.h"
#include "Utils/ShaderFailure.h"
#include "Utils/TestBench/IdleCache.h"
#include "Utils/TestBench/TestCrowd.h"
#include "Utils/TestBench/TestCrowdActions.h"
#include "Utils/TestBench/TestCrowdLayout.h"
#include "engine/NifProbe.h"
#include "plugin/Instance.h"
#include "plugin/Settings.h"
#include "ui/HealthTally.h"
#include "ui/StatusText.h"
#include "ui/UiModel.h"

#include <chrono>
#include <tuple>

namespace
{
	using SettingsUi::Row;

	Row Check(const char* a_label, const char* a_tooltip, bool* a_value, std::function<void()> a_changed = {})
	{
		Row row;
		row.kind = Row::Kind::Checkbox;
		row.label = a_label;
		row.tooltip = a_tooltip;
		row.boolValue = a_value;
		row.onChanged = std::move(a_changed);
		return row;
	}

	Row Slide(const char* a_label, const char* a_tooltip, float* a_value, float a_min, float a_max, const char* a_format)
	{
		Row row;
		row.kind = Row::Kind::Slider;
		row.label = a_label;
		row.tooltip = a_tooltip;
		row.floatValue = a_value;
		row.minimum = a_min;
		row.maximum = a_max;
		row.format = a_format;
		return row;
	}

	Row SlideInt(const char* a_label, const char* a_tooltip, int* a_value, int a_min, int a_max)
	{
		Row row;
		row.kind = Row::Kind::IntSlider;
		row.label = a_label;
		row.tooltip = a_tooltip;
		row.intValue = a_value;
		row.minimum = static_cast<float>(a_min);
		row.maximum = static_cast<float>(a_max);
		row.format = "%d";
		return row;
	}

	Row Header(const char* a_label)
	{
		Row row;
		row.kind = Row::Kind::Header;
		row.label = a_label;
		return row;
	}

	/** @brief A heading that folds away the rows after it, up to the next Section. */
	Row Section(const char* a_label, bool a_startsOpen = false)
	{
		Row row;
		row.kind = Row::Kind::Section;
		row.label = a_label;
		row.startsOpen = a_startsOpen;
		return row;
	}

	/** @brief Adds text drawn under a control, for what must be read without hovering, as in VR. */
	Row WithNote(Row a_row, const char* a_note)
	{
		a_row.note = a_note;
		return a_row;
	}

	/** @brief Runs a_apply when the user lets go of a slider, for settings that rebuild what is simulated. */
	Row WhenReleased(Row a_row, std::function<void()> a_apply)
	{
		a_row.onReleased = std::move(a_apply);
		return a_row;
	}

	Row Note(const char* a_label)
	{
		Row row;
		row.kind = Row::Kind::Note;
		row.label = a_label;
		return row;
	}

	Row Button(const char* a_label, const char* a_tooltip, std::function<void()> a_click, bool a_sameLine = false)
	{
		Row row;
		row.kind = Row::Kind::Button;
		row.label = a_label;
		row.tooltip = a_tooltip;
		row.onChanged = std::move(a_click);
		row.sameLine = a_sameLine;
		return row;
	}

	std::vector<std::string> RuleModeItems()
	{
		return { "Same as hdtSMP64", "Always", "Never" };
	}

	std::vector<std::string> VertexClothModeItems()
	{
		return { "On its bones", "As cloth where the mod asks", "As cloth for every cape" };
	}

	Row Pick(const char* a_label, const char* a_tooltip, int* a_value, std::function<std::vector<std::string>()> a_items, std::function<void()> a_changed = {})
	{
		Row row;
		row.kind = Row::Kind::Combo;
		row.label = a_label;
		row.tooltip = a_tooltip;
		row.intValue = a_value;
		row.itemsFn = std::move(a_items);
		row.onChanged = std::move(a_changed);
		return row;
	}

	Row Browse(const char* a_label, const char* a_tooltip, int* a_value, std::function<std::vector<std::string>()> a_items, std::function<int()> a_selected, std::function<void()> a_picked)
	{
		Row row;
		row.kind = Row::Kind::List;
		row.label = a_label;
		row.tooltip = a_tooltip;
		row.intValue = a_value;
		row.itemsFn = std::move(a_items);
		row.selectedFn = std::move(a_selected);
		row.onChanged = std::move(a_picked);
		return row;
	}

	/** @brief Leaves a row out on flat Skyrim, for controls that only act on VR hands. */
	Row VrOnly(Row a_row)
	{
		a_row.shown = [] { return REL::Module::IsVR(); };
		return a_row;
	}

	/** @brief The switch for taking hold of hair and cloth, which a hand does in VR and the Activate key in flat Skyrim. */
	Row GrabRow(bool* a_setting)
	{
		if (REL::Module::IsVR())
			return Check("Hold hair with a closed hand", "Closing a hand on hair, clothing or a banner holds it until the hand opens.", a_setting);
		return Check("Hold hair with the Activate key", "Holding the key on hair, clothing or a banner takes hold of it, and it follows your view until you press the key again. A short press talks or opens as usual.", a_setting);
	}

	/** @brief Hides a row, or a Section with all its rows, while developer mode is off. */
	Row NeedsDeveloperMode(Row a_row)
	{
		a_row.shown = [inner = std::move(a_row.shown)] { return globals::state->IsDeveloperMode() && (!inner || inner()); };
		return a_row;
	}

	Row Text(std::function<std::string()> a_text)
	{
		Row row;
		row.kind = Row::Kind::Note;
		row.textFn = std::move(a_text);
		return row;
	}

	/** @brief Runs a registered TestCrowd command, or an SmpPhysics feature command such as the wig ones, with a_args, as devbench's invokeCommand would. */
	void RunCrowdCommand(const char* a_name, const json& a_args = json::object())
	{
		const auto& registry = Util::DevBenchUx::Registry::GetSingleton();
		if (const auto* tool = registry.FindToolCommand(TestBench::kOwnerName, a_name))
			tool->fn(a_args);
		else if (const auto* feature = registry.FindCommand(Instance().GetShortName(), a_name))
			feature->fn(&Instance(), a_args);
		else
			logger::warn("[GPU SMP Physics] the Developer page ran '{}', which no command registers", a_name);
	}

	std::vector<std::string> WithFirst(const char* a_first, const std::vector<std::string>& a_rest)
	{
		std::vector<std::string> items{ a_first };
		items.insert(items.end(), a_rest.begin(), a_rest.end());
		return items;
	}

	/** @brief A list of forms as the item lists take them, whatever kind of form it holds. */
	template <class Form>
	std::vector<RE::TESForm*> AsForms(const std::vector<Form*>& a_forms)
	{
		return { a_forms.begin(), a_forms.end() };
	}

	/** @brief The physics files the last scan found for each item of a list, re-read when a scan finishes. */
	struct ScannedFiles
	{
		std::function<std::vector<RE::TESForm*>()> forms;
		std::uint32_t generation{};
		std::vector<std::vector<std::string>> files;

		const std::vector<std::vector<std::string>>& Get()
		{
			const std::uint32_t current = NifProbe::Generation();
			if (current != generation) {
				files.clear();
				if (current) {
					for (const RE::TESForm* item : forms())
						files.push_back(NifProbe::XmlPaths(item->GetFormID()));
				}
				generation = current;
			}
			return files;
		}
	};

	/** @brief Colours a list by how its items' physics files stand once a scan has found them; a_skip leading entries (such as "None") have no item. */
	std::function<std::vector<int>()> HealthColours(std::shared_ptr<ScannedFiles> a_files, std::size_t a_skip)
	{
		struct Cache
		{
			std::uint32_t generation{};
			std::uint32_t revision{};
			std::vector<int> values;
		};
		return [scanned = std::move(a_files), a_skip, cache = std::make_shared<Cache>()] {
			const std::uint32_t generation = NifProbe::Generation();
			if (!generation)
				return std::vector<int>{};
			const std::uint32_t revision = Instance().HealthRevision();
			if (cache->generation == generation && cache->revision == revision)
				return cache->values;
			const std::vector<SmpPhysics::Health> health = Instance().ItemHealths(scanned->Get());
			cache->values.assign(a_skip, 0);
			for (const SmpPhysics::Health state : health)
				cache->values.push_back(static_cast<int>(state));
			cache->generation = generation;
			cache->revision = revision;
			return cache->values;
		};
	}

	/** @brief Each item's physics bone count for the bone sorts; empty before a scan. a_skip leading entries have no item. */
	std::function<std::vector<int>()> ItemBones(std::shared_ptr<ScannedFiles> a_files, std::size_t a_skip)
	{
		struct Cache
		{
			std::uint32_t generation{};
			std::vector<int> values;
		};
		return [scanned = std::move(a_files), a_skip, cache = std::make_shared<Cache>()] {
			const std::uint32_t generation = NifProbe::Generation();
			if (!generation)
				return std::vector<int>{};
			if (cache->generation != generation) {
				cache->values.assign(a_skip, 0);
				for (const int bones : Instance().ItemBoneCounts(scanned->Get()))
					cache->values.push_back(bones);
				cache->generation = generation;
			}
			return cache->values;
		};
	}

	/** @brief Each item's physics file paths, joined, for a list's filter to match; empty before a scan. a_skip leading entries have no item. */
	std::function<std::vector<std::string>()> ItemFiles(std::shared_ptr<ScannedFiles> a_files, std::size_t a_skip)
	{
		struct Cache
		{
			std::uint32_t generation{};
			std::vector<std::string> values;
		};
		return [scanned = std::move(a_files), a_skip, cache = std::make_shared<Cache>()] {
			const std::uint32_t generation = NifProbe::Generation();
			if (!generation)
				return std::vector<std::string>{};
			if (cache->generation != generation) {
				cache->values.assign(a_skip, std::string{});
				for (const std::vector<std::string>& paths : scanned->Get()) {
					std::string joined;
					for (const std::string& path : paths)
						joined += path + '\n';
					cache->values.push_back(std::move(joined));
				}
				cache->generation = generation;
			}
			return cache->values;
		};
	}

	/** @brief Each item's plugin file name, for a list's filter to match before or after a scan; a_skip leading entries have no item. */
	std::function<std::vector<std::string>()> ItemPlugins(std::function<std::vector<RE::TESForm*>()> a_forms, std::size_t a_skip)
	{
		struct Cache
		{
			std::vector<RE::TESForm*> forms;
			std::vector<std::string> values;
		};
		return [forms = std::move(a_forms), a_skip, cache = std::make_shared<Cache>()] {
			const std::vector<RE::TESForm*> items = forms();
			const bool same = cache->forms.size() == items.size() && std::equal(items.begin(), items.end(), cache->forms.begin());
			if (!same) {
				cache->forms = items;
				cache->values.assign(a_skip, std::string{});
				for (const RE::TESForm* item : items) {
					const RE::TESFile* file = item ? item->GetFile(0) : nullptr;
					cache->values.push_back(file ? std::string(file->GetFilename()) : std::string{});
				}
			}
			return cache->values;
		};
	}

	/** @brief The report for the item a list has selected, refreshed at most once a second; empty before a scan or when it has no physics. a_skip leading entries have no item. */
	std::function<std::string()> SelectedItemReport(std::function<std::vector<RE::TESForm*>()> a_forms, const int* a_index, int a_skip)
	{
		struct Cache
		{
			int index = -2;
			std::uint32_t generation{};
			std::chrono::steady_clock::time_point at{};
			std::string text;
		};
		return [forms = std::move(a_forms), a_index, a_skip, cache = std::make_shared<Cache>()] {
			const std::uint32_t generation = NifProbe::Generation();
			const int index = *a_index - a_skip;
			if (!generation || index < 0)
				return std::string();
			const auto now = std::chrono::steady_clock::now();
			if (cache->index == index && cache->generation == generation && now - cache->at < std::chrono::seconds(1))
				return cache->text;
			const std::vector<RE::TESForm*> items = forms();
			cache->text = static_cast<std::size_t>(index) < items.size() ? Instance().ItemReportText(items[static_cast<std::size_t>(index)]->GetFormID()) : std::string();
			cache->index = index;
			cache->generation = generation;
			cache->at = now;
			return cache->text;
		};
	}

	/** @brief The hover tip of a list of items: each item's plugin, author and form, then its physics files, their health and size, and what the last claim kept, refreshed at most once a second per item. */
	std::function<std::string(int)> ItemTip(std::function<std::vector<RE::TESForm*>()> a_forms, int a_skip)
	{
		struct Cache
		{
			int index = -2;
			std::uint32_t generation{};
			std::chrono::steady_clock::time_point at{};
			std::string text;
		};
		return [forms = std::move(a_forms), a_skip, cache = std::make_shared<Cache>()](int a_index) {
			const int index = a_index - a_skip;
			const std::uint32_t generation = NifProbe::Generation();
			if (index < 0)
				return std::string();
			const auto now = std::chrono::steady_clock::now();
			if (cache->index == index && cache->generation == generation && now - cache->at < std::chrono::seconds(1))
				return cache->text;
			const std::vector<RE::TESForm*> items = forms();
			cache->text = static_cast<std::size_t>(index) < items.size() && items[static_cast<std::size_t>(index)] ?
			                  Instance().ItemTipText(items[static_cast<std::size_t>(index)]->GetFormID()) :
			                  std::string();
			cache->index = index;
			cache->generation = generation;
			cache->at = now;
			return cache->text;
		};
	}

	/** @brief Shows a list closest to the hair target's hair first, with each item's distance after its name. */
	Row WithHairMatch(Row a_row)
	{
		a_row.sorts.push_back({ "Closest to this character's hair", [] { return Instance().HairTargetState(true).order; }, [] { return Instance().HairTargetState(true).badges; } });
		return a_row;
	}

	/** @brief Marks the wigs the last scan found no hair-tinted shader in, since the hair colour box cannot recolour those. */
	Row WithTintFlag(Row a_row)
	{
		a_row.itemsFn = [names = std::move(a_row.itemsFn)] {
			std::vector<std::string> items = names();
			const std::vector<RE::TESObjectARMO*>& forms = SmpPhysics::CrowdWigs::WigForms();
			for (std::size_t index = 0; index < items.size() && index < forms.size(); ++index) {
				if (forms[index] && NifProbe::TakesHairTint(forms[index]->GetFormID()) == false)
					items[index] += " (fixed colour)";
			}
			return items;
		};
		return a_row;
	}

	/**
	 * @brief A kind of wearable item the pickers list: its names and forms, and what the crowd wears now.
	 * @details Indexes are the list's, which has skip leading entries (a "None") before the first form. Devbench reaches the same lists through
	 *          testCrowdArmors, testCrowdCloaks and testCrowdWigs; wearing goes through CrowdWearCommand, the commands devbench sends.
	 */
	struct ItemKind
	{
		std::function<std::vector<std::string>()> names;
		std::function<std::vector<RE::TESForm*>()> forms;
		std::function<int()> worn;
		int skip{};
		SmpPhysics::TargetItem item{};     ///< What Put on and Take off act on.
		const char* noun{};                ///< Names one of this kind in the buttons.
		std::function<Row(Row)> decorate;  ///< Adds what only this kind's list has, when set.
	};

	const ItemKind& ArmorKind()
	{
		static const ItemKind kind{
			[] { return TestBench::TestCrowd::ArmorNames(); },
			[] { return AsForms(TestBench::TestCrowd::ArmorForms()); },
			[] { return TestBench::GetCrowd().WornArmorIndex(); },
			0,
			SmpPhysics::TargetItem::Armor,
			"armor"
		};
		return kind;
	}

	const ItemKind& CloakKind()
	{
		static const ItemKind kind{
			[] { return WithFirst("None", TestBench::TestCrowd::CloakNames()); },
			[] { return AsForms(TestBench::TestCrowd::CloakForms()); },
			[] { return TestBench::GetCrowd().WornCloakIndex() + 1; },
			1,
			SmpPhysics::TargetItem::Cloak,
			"cloak"
		};
		return kind;
	}

	const ItemKind& WigKind()
	{
		static const ItemKind kind{
			[] { return SmpPhysics::CrowdWigs::WigNames(); },
			[] { return AsForms(SmpPhysics::CrowdWigs::WigForms()); },
			[] { return Instance().WornWigIndex(); },
			0,
			SmpPhysics::TargetItem::Wig,
			"wig",
			[](Row a_row) { return WithTintFlag(WithHairMatch(std::move(a_row))); }
		};
		return kind;
	}

	const ItemKind& HairPartKind()
	{
		static const ItemKind kind{
			[] { return SmpPhysics::CrowdHairParts::Names(); },
			[] { return AsForms(SmpPhysics::CrowdHairParts::Parts()); },
			[] { return Instance().HairPartIndex(); },
			0,
			SmpPhysics::TargetItem::HairPart,
			"hairstyle"
		};
		return kind;
	}

	/** @brief What the test characters wear: armor, cloak and wig by name, for the readout and for copying a combination. */
	std::string WornCombo()
	{
		const auto part = [](const ItemKind& a_kind) {
			const int worn = a_kind.worn();
			const std::vector<std::string> names = a_kind.names();
			return worn >= 0 && worn < static_cast<int>(names.size()) ? names[static_cast<std::size_t>(worn)] : std::string("none");
		};
		return std::format("Test characters wear: {} / {} / {}", part(ArmorKind()), part(CloakKind()), part(WigKind()));
	}

	/** @brief A button that copies WornCombo, so a combination can be written down or sent. */
	Row CopyCombo()
	{
		Row copy = Button("Copy outfit", "Copies the armor, cloak and wig the test characters wear.", [] {}, true);
		copy.clipboardFn = WornCombo;
		return copy;
	}

	/** @brief A button that copies the selected item's full report for its mod author. */
	Row ItemCopy(const char* a_label, std::function<std::vector<RE::TESForm*>()> a_forms, const int* a_index, int a_skip)
	{
		Row copy = Button(a_label, "Copies the item's name, plugin, physics files and what is wrong with each, to send to its mod author. Needs Check physics files first.", [] {});
		copy.clipboardFn = SelectedItemReport(std::move(a_forms), a_index, a_skip);
		return copy;
	}

	Row WithHealth(Row a_row, std::function<std::vector<RE::TESForm*>()> a_forms, std::size_t a_skip)
	{
		const auto scanned = std::make_shared<ScannedFiles>(ScannedFiles{ std::move(a_forms), 0, {} });
		a_row.itemFilesFn = ItemFiles(scanned, a_skip);
		a_row.itemPluginsFn = ItemPlugins(scanned->forms, a_skip);
		a_row.progressFn = [] { return NifProbe::Running() ? NifProbe::Progress() : std::pair<std::size_t, std::size_t>{}; };
		a_row.itemStatusFn = HealthColours(scanned, a_skip);
		a_row.itemBonesFn = ItemBones(scanned, a_skip);
		a_row.itemTipFn = ItemTip(scanned->forms, static_cast<int>(a_skip));
		a_row.onShowFiltered = [] {
			if (!NifProbe::Generation() && !NifProbe::Running())
				NifProbe::Start();
		};
		return a_row;
	}

	/** @brief A coloured list of one kind of item; picking selects it. */
	Row ItemList(const ItemKind& a_kind, const char* a_label, const char* a_tooltip, int* a_index)
	{
		Row list = WithHealth(Browse(a_label, a_tooltip, a_index, a_kind.names, {}, {}), a_kind.forms, static_cast<std::size_t>(a_kind.skip));
		return a_kind.decorate ? a_kind.decorate(std::move(list)) : list;
	}

	/** @brief A colour box that applies its pick at once: a name from the hair colours, Wig default to leave a worn wig as made, or Character default to give it the character's own colour. */
	Row HairColourRow(int* a_index, const char* a_tooltip, std::function<void(const std::string&)> a_apply)
	{
		return Pick(
			"Hair colour", a_tooltip, a_index, [] {
				std::vector<std::string> names{ "Wig default", "Character default" };
				for (const SmpPhysics::HairColorChoice& color : SmpPhysics::TestCrowdHairColors())
					names.emplace_back(color.name);
				return names; },
			[a_index, apply = std::move(a_apply)] {
				const auto& colors = SmpPhysics::TestCrowdHairColors();
				const bool picked = *a_index > 1 && *a_index <= static_cast<int>(colors.size()) + 1;
				apply(picked ? std::string(colors[static_cast<std::size_t>(*a_index - 2)].name) : *a_index == 1 ? std::string(SmpPhysics::kCharacterColor) :
																												  std::string{});
			});
	}

	int targetHairColor = 0;

	/** @brief Whom the item lists dress: the target, which is the player until another is picked, every test character, or nobody. */
	int crowdScope = static_cast<int>(SmpPhysics::ApplyTo::Target);
	int whoEntry = 0;

	/** @brief The target's line; hovering it shows which hair was matched and what the target wears on its head. */
	Row TargetLine()
	{
		Row row = Text([] {
			const SmpPhysics::HairTargetView view = Instance().HairTargetState();
			return view.status.empty() ? view.text : std::format("{}  ({}: {} of {})", view.text, view.status, view.progress.first, view.progress.second);
		});
		row.tooltipFn = [cache = std::make_shared<std::pair<std::chrono::steady_clock::time_point, std::string>>()] {
			const auto now = std::chrono::steady_clock::now();
			if (now - cache->first < std::chrono::seconds(1))
				return cache->second;
			const SmpPhysics::HairTargetView view = Instance().HairTargetState();
			std::string text = view.detail;
			if (const std::string files = view.matchedModel.empty() ? std::string() : Instance().FilesStatsText(NifProbe::XmlPathsOfModel(view.matchedModel)); !files.empty())
				text += "\nPhysics of that mesh:\n" + files;
			*cache = { now, std::move(text) };
			return cache->second;
		};
		return row;
	}

	/** @brief The scope a_scope holds; null is the target. */
	SmpPhysics::ApplyTo ScopeOf(const int* a_scope)
	{
		return SmpPhysics::ApplyToOf(a_scope ? std::optional<int>(*a_scope) : std::nullopt);
	}

	/** @brief What the test character controls edit; the buttons turn it into the same commands devbench sends. */
	struct CrowdChoices
	{
		int count = static_cast<int>(TestBench::kDefaultTestCrowd);
		bool anyAdultWoman = true;
		bool randomOrder = false;
		bool stripped = false;
		bool includePlayer = false;
		bool animateOnSpawn = false;
		bool loopAnimation = false;
		int idle = 0;
		int hairColor = 0;
	} crowdChoices;

	/** @brief Puts a_index of a_item's list (past any "None") on every test character, or takes the item off, with the command devbench sends. */
	void RunCrowdWear(SmpPhysics::TargetItem a_item, bool a_takeOff, int a_index)
	{
		const SmpPhysics::CrowdWearCall call = SmpPhysics::CrowdWearCommand(a_item, a_takeOff, a_index);
		json args = json::object();
		if (call.index)
			args["index"] = *call.index;
		if (call.enabled)
			args["enabled"] = *call.enabled;
		RunCrowdCommand(std::string(call.command).c_str(), args);
		if (a_takeOff && a_item == SmpPhysics::TargetItem::Armor)
			crowdChoices.stripped = false;
	}

	/** @brief Puts the item at a_index of a_kind's list on, or takes a_kind off, for the test characters when a_crowd holds and for the target alone when not. */
	void ApplyWear(const ItemKind& a_kind, bool a_takeOff, int a_index, bool a_crowd)
	{
		if (a_crowd)
			RunCrowdWear(a_kind.item, a_takeOff, a_index);
		else if (a_takeOff)
			Instance().RestoreTarget(a_kind.item);
		else
			Instance().WearOnTarget(a_kind.item, a_index);
	}

	/** @brief Buttons that put the picked item on the target alone or on the test characters, as a_scope says, and take it off. */
	std::vector<Row> WearRows(const ItemKind& a_kind, const int* a_index, const int* a_scope)
	{
		const auto picked = [&a_kind, a_index] { return *a_index - a_kind.skip >= 0; };
		const auto onCrowd = [a_scope] { return ScopeOf(a_scope) == SmpPhysics::ApplyTo::Crowd; };
		const auto dresses = [a_scope] { return ScopeOf(a_scope) != SmpPhysics::ApplyTo::Nobody; };
		const bool hair = a_kind.item == SmpPhysics::TargetItem::HairPart;
		const std::string putTip = hair ? std::string("Gives the picked hairstyle to whoever is chosen under Who, and to every character made from the same base.") : std::format("Puts the picked {} on whoever is chosen under Who. An item stays in a character's inventory in your save until you take it off.", a_kind.noun);
		const std::string takeTip = hair ? std::string("Puts back the hair they had before.") : std::format("Takes the {} off whoever is chosen under Who and puts back what they wore; a wig shows their own hair again.", a_kind.noun);
		Row wear = Button("Put on", putTip.c_str(),
			[&a_kind, a_index, onCrowd] { ApplyWear(a_kind, false, *a_index - a_kind.skip, onCrowd()); });
		wear.enabled = [picked, dresses] { return picked() && dresses(); };
		Row take = Button("Take off", takeTip.c_str(), [&a_kind, onCrowd] { ApplyWear(a_kind, true, 0, onCrowd()); }, true);
		take.enabled = dresses;
		return { std::move(wear), std::move(take) };
	}

	/** @brief One kind of item in a picker: its list, a button to copy the picked item's report and the wear buttons, shown while a_shown holds. */
	std::vector<Row> KindRows(const ItemKind& a_kind, const char* a_label, const char* a_copyLabel, const char* a_tooltip, int* a_index, const int* a_scope, std::function<bool()> a_shown)
	{
		std::vector<Row> wear = WearRows(a_kind, a_index, a_scope);
		Row list = ItemList(a_kind, a_label, a_tooltip, a_index);
		list.hideLabel = true;
		list.note = "Click selects an item, a double-click puts it on. Previous and Next put each item on as you step through.";
		list.onActivated = [enabled = wear.front().enabled, wearNow = wear.front().onChanged] {
			if (enabled())
				wearNow();
		};
		std::vector<Row> rows{ std::move(list), ItemCopy(a_copyLabel, a_kind.forms, a_index, a_kind.skip) };
		rows.insert(rows.end(), std::make_move_iterator(wear.begin()), std::make_move_iterator(wear.end()));
		for (Row& row : rows)
			row.shown = [own = std::move(row.shown), a_shown] { return a_shown() && (!own || own()); };
		return rows;
	}

	std::vector<Row> Join(std::vector<Row> a_first, std::vector<Row> a_second)
	{
		a_first.insert(a_first.end(), std::make_move_iterator(a_second.begin()), std::make_move_iterator(a_second.end()));
		return a_first;
	}

	std::uint64_t ClaimLineId(const SmpPhysicsFeature::ClaimRow& a_row)
	{
		return a_row.token ? a_row.token : std::hash<std::string>{}(std::format("{:08X}{}", a_row.actorFormID, a_row.file));
	}

	SettingsUi::Model model;
	SettingsUi::Model claimsModel;
	SettingsUi::Model reportModel;
	SettingsUi::Model developerModel;

	/** @brief What the item pickers on the Developer page have selected: the kind shown and each kind's picked entry. */
	struct PickerChoices
	{
		int kind = 0;
		int armor = -1;
		int cloak = 0;
		int wig = -1;
		int hairPart = -1;
	} pickerChoices;

	/** @brief Who is dressed, in one box: you, anyone nearby, every test character or nobody. */
	Row WhoRow()
	{
		const auto drawn = std::make_shared<SmpPhysics::HairTargetView>();
		Row who = Pick(
			"Who", "You, unless you pick someone else. A character selected with prid in the console is taken automatically.", &whoEntry, [drawn] {
				*drawn = Instance().HairTargetState();
				if (drawn->choices.empty())
					drawn->choices = SmpPhysics::TargetChoices({}, {});
				return SmpPhysics::WhoLabels(drawn->choices, TestBench::GetCrowd().Count()); },
			[drawn] {
				const SmpPhysics::WhoPick pick = SmpPhysics::WhoAt(whoEntry, drawn->choices.size());
				crowdScope = static_cast<int>(pick.scope);
				if (!pick.choice)
					return;
				const SmpPhysics::TargetChoice& choice = drawn->choices[*pick.choice];
				if (choice.automatic)
					Instance().UnpinHairTarget();
				else
					Instance().PinHairTargetActor(choice.formID);
			});
		who.liveItems = true;
		who.selectedFn = [drawn] { return static_cast<int>(SmpPhysics::WhoIndex(ScopeOf(&crowdScope), drawn->choice, drawn->choices.size())); };
		return who;
	}

	/** @brief Armors, cloaks and wigs in one list, the kind picked from a box; each kind keeps its own pick. a_scope, when set, says who Put on and Take off reach. */
	std::vector<Row> ItemPicker(const int* a_scope = nullptr)
	{
		const auto showing = [](int a_kind) { return [a_kind] { return pickerChoices.kind == a_kind; }; };
		std::vector<Row> rows{ Pick("What", "Which kind of item the list below shows. Each kind keeps its own pick.", &pickerChoices.kind, [] { return std::vector<std::string>{ "Armors", "Cloaks", "Wigs", "Hairstyles" }; }) };
		const auto add = [&rows](std::vector<Row> a_more) { rows = Join(std::move(rows), std::move(a_more)); };
		add(KindRows(ArmorKind(), "Armors", "Copy report", "Every playable body armor. Click one to see its physics and copy a report for its mod author.", &pickerChoices.armor, a_scope, showing(0)));
		add(KindRows(CloakKind(), "Cloaks", "Copy report", "Every cloak and cape. Click one to see its physics and copy a report for its mod author.", &pickerChoices.cloak, a_scope, showing(1)));
		add(KindRows(WigKind(), "Wigs", "Copy report", "Every wig, the hair-slot armors hair mods add. Click one to see its physics and copy a report for its mod author.", &pickerChoices.wig, a_scope, showing(2)));
		add(KindRows(HairPartKind(), "Hairstyles", "Copy report", "Every hairstyle (hair head part) a character can be given. Click one to see its physics and copy a report for its mod author. Putting one on changes every character made from the same base; a worn wig hides it.", &pickerChoices.hairPart, a_scope, showing(3)));
		Row colour = HairColourRow(&targetHairColor, "Sets the target's hair colour at once; a worn wig takes it. Every character made from the same base changes too. Wig default leaves a wig as made; Character default gives it the character's own colour.", [](const std::string& a_color) { Instance().ApplyTargetHairColor(a_color); });
		colour.shown = [showing = showing(2), a_scope] { return showing() && ScopeOf(a_scope) == SmpPhysics::ApplyTo::Target; };
		rows.push_back(std::move(colour));
		Row crowdColour = HairColourRow(&crowdChoices.hairColor, "Sets the hair colour of every base the crowd is made from, and refreshes the characters standing. Character default puts their own back.", [](const std::string& a_color) { Instance().ApplyCrowdHairColor(a_color); });
		crowdColour.shown = [showing = showing(2), a_scope] { return showing() && ScopeOf(a_scope) == SmpPhysics::ApplyTo::Crowd; };
		rows.push_back(std::move(crowdColour));
		if (a_scope) {
			Row hint = Text([] { return std::string("Pick someone under Who to use Put on and Take off."); });
			hint.shown = [a_scope] { return ScopeOf(a_scope) == SmpPhysics::ApplyTo::Nobody; };
			rows.push_back(std::move(hint));
		}
		return rows;
	}

	/** @brief The crowd's switch for dressing the player with it. */
	Row IncludePlayerCheck()
	{
		return Check("Dress me like the test characters", "What you do to all test characters also applies to you; off, your own outfit is put back and what was added to your inventory is removed.", &crowdChoices.includePlayer, [] { RunCrowdCommand("setTestCrowdIncludePlayer", { { "enabled", crowdChoices.includePlayer } }); });
	}

	SettingsUi::StatusLine CurrentStatus()
	{
		const auto status = Instance().GetUiStatus();
		const auto shaders = Util::GetShaderPrewarmStatus();
		return SettingsUi::DescribeStatus({ status.linked, status.linkStatus, Instance().settings.Enabled, status.claimCount, shaders.running, shaders.done, shaders.total });
	}

	void ReclaimSimulated()
	{
		Instance().ReevaluateClaimedActors();
	}

	void ApplyCloth()
	{
		Instance().ApplyClothSettings();
		ReclaimSimulated();
	}

	void ReclaimEveryone()
	{
		Instance().ReevaluateAllActors();
	}

	/** @brief Applies a switch that decides what the GPU takes: going on reaches everyone, as a character with nothing on the GPU is not among the claimed ones. */
	std::function<void()> ReclaimFor(const bool* a_switch)
	{
		return [a_switch] {
			if (*a_switch)
				ReclaimEveryone();
			else
				ReclaimSimulated();
		};
	}

	std::vector<Row> MainRows()
	{
		auto& settings = Instance().settings;
		return {
			WithNote(Check("Use GPU physics", "Simulates hair, clothing and armor physics on the graphics card in place of hdtSMP64, which does it on the CPU.", &settings.Enabled, ReclaimFor(&settings.Enabled)),
				"Off: hdtSMP64 simulates everything on the CPU."),
			Check("Hair and wigs", "Simulates hair, wigs and other head parts on the GPU.", &settings.ClaimHeadParts, ReclaimFor(&settings.ClaimHeadParts)),
			Check("Armor and clothing", "Simulates armor, clothing and capes that have physics on the GPU.", &settings.ClaimArmor, ReclaimFor(&settings.ClaimArmor)),
			Check("React to nearby bodies and hands", "Other characters, your VR hands and held weapons or objects push hair and cloth. Objects lying around or thrown push capes.", &settings.BodyContacts),
			GrabRow(&settings.GrabStrands),
			VrOnly(WithNote(Slide("Hand vibration", "How strongly a controller vibrates when its hand takes, pulls or strokes hair, clothing or a banner.", &settings.HapticStrength, 0.0f, SmpPhysicsLimits::kMaxHapticStrength, "%.1f"), "0 is off, 1 matches HIGGS. Needs \"React to nearby bodies and hands\".")),
			WithNote(Slide("Wind strength", "How hard the weather's wind pushes hair and cloth outdoors. The scale is not hdtSMP64's.", &settings.WindStrength, 0.0f, SmpPhysicsLimits::kMaxWindStrength, "%.1f"), "0 is no wind, 6 is the default."),
		};
	}

	std::vector<Row> CollisionRows()
	{
		auto& settings = Instance().settings;
		return {
			Section("Collision"),
			WithNote(Check("Collide with the body", "Keeps hair, cloth and armor out of the character's body.", &settings.CollisionEnabled, ReclaimFor(&settings.CollisionEnabled)), "Off: items made with collision shapes go back to hdtSMP64."),
			Check("Rest on the ground", "Hair and capes stop at the ground under a character, following stairs and slopes.", &settings.WorldFloor, ReclaimSimulated),
			Check("Hair stops at walls and furniture", "Walls, furniture and other fixed objects stop hair. Cloth that collides as a surface is not stopped.", &settings.WorldGeometry),
			Check("Capes hang close to the body", "Turns a cape made to hang over armor in toward the body wearing it.", &settings.DrapeCloth, ReclaimSimulated),
			Check("Hair rests on top of capes", "Hair collides with a cape or cloth simulated on the same character.", &settings.ClothCollision),
		};
	}

	std::vector<Row> MovementRows()
	{
		using namespace SmpPhysicsLimits;
		auto& settings = Instance().settings;
		return {
			Section("Movement"),
			Pick("How capes move", "On its bones, a cape moves as stiff strips, as under hdtSMP64. As cloth, the whole mesh folds and hangs.", &settings.ClothMode, VertexClothModeItems, ApplyCloth),
			Note("1.00 is how the mod author made it. A change applies when you let go of the slider."),
			WhenReleased(Slide("Gravity", "How hard gravity pulls hair and cloth.", &settings.GravityScale, kMinScale, kMaxScale, "%.2f"), ReclaimSimulated),
			WhenReleased(Slide("Stiffness", "How strongly hair and cloth spring back to their shape.", &settings.StiffnessScale, kMinScale, kMaxScale, "%.2f"), ReclaimSimulated),
			WhenReleased(Slide("Damping", "How quickly swinging dies out.", &settings.DampingScale, kMinScale, kMaxScale, "%.2f"), ReclaimSimulated),
		};
	}

	std::vector<Row> PerformanceRows()
	{
		using namespace SmpPhysicsLimits;
		auto& settings = Instance().settings;
		return {
			Section("Performance"),
			WithNote(Slide("Simulate within this distance", "Hair and cloth farther from the camera than this hold still.", &settings.SimulationDistance, kMinSimulationDistance, kMaxSimulationDistance, "%.0f"), "In game units; 70 is about 1 metre."),
			WithNote(WhenReleased(SlideInt("Most items on the GPU", "How many physics files the GPU takes over and simulates.", &settings.MaxClaims, kMinClaims, kMaxClaims), ReclaimEveryone), "Any more stay with hdtSMP64 on the CPU."),
			WithNote(Check("Pause items out of view", "Stops simulating items that have been out of view for half a second and are not close to the camera.", &settings.CullOffscreen), "Paused items start again from rest, which can show as a small pop."),
		};
	}

	std::vector<Row> DeadAndInvisibleRows()
	{
		auto& settings = Instance().settings;
		return {
			Section("Dead and invisible characters"),
			Pick("Stop physics on dead characters", "A cape first settles over the body. Same as hdtSMP64 follows its skipDeadActors setting. Never applies to you.", &settings.SkipDeadActors, RuleModeItems, ReclaimSimulated),
			Pick("Stop hair on invisible characters", "Stopped hair is drawn by the game, which hides it. Same as hdtSMP64 follows its hideSMPHairWhenInvisible setting.", &settings.HideInvisibleHair, RuleModeItems, ReclaimSimulated),
		};
	}

	std::vector<Row> DressRows()
	{
		return Join({ NeedsDeveloperMode(Section("Dress a character", true)), WhoRow(), TargetLine() }, ItemPicker(&crowdScope));
	}

	std::vector<Row> TestCharacterRows()
	{
		auto& choices = crowdChoices;
		return {
			NeedsDeveloperMode(Section("Test characters")),
			SlideInt("How many", "How many characters to spawn in rows ahead of you.", &choices.count, 1, static_cast<int>(TestBench::kMaxTestCrowd)),
			Check("Any adult woman", "Picks from every named adult female NPC that is friendly or neutral to you; off, the women who are housecarls or followers (Lydia, Jordis, Iona, Serana, ...) are spawned in turn.", &choices.anyAdultWoman),
			Check("Random order", "Shuffles which characters appear.", &choices.randomOrder),
			Check("Spawn them moving", "Off, test characters spawn frozen.", &choices.animateOnSpawn, [&choices] { TestBench::GetCrowd().SetAnimateOnSpawn(choices.animateOnSpawn); }),
			Button("Spawn", "Spawns the characters, each wearing a different wig.", [&choices] {
				RunCrowdCommand("spawnTestCrowd", { { "count", choices.count }, { "anyAdultWoman", choices.anyAdultWoman }, { "randomOrder", choices.randomOrder } });
			}),
			Button("Remove", "Removes the characters spawned here.", [] { RunCrowdCommand("clearTestCrowd"); }, true),
			Button("Rebuild", "Rebuilds their 3D and redoes what a rebuild undoes.", [] { RunCrowdCommand("refreshTestCrowd"); }, true),
			Text([] { return std::format("{}  ({} standing)", TestBench::GetCrowd().Report(), TestBench::GetCrowd().Count()); }),
			IncludePlayerCheck(),
			Check("Take off armor and weapons", "Takes armor and weapons off all test characters, except the wigs; later ones spawn without them while this is on.", &choices.stripped, [&choices] { RunCrowdCommand("stripTestCrowd", { { "enabled", choices.stripped } }); }),
			Text(WornCombo),
			CopyCombo(),
		};
	}

	std::vector<Row> AnimationRows()
	{
		auto& choices = crowdChoices;
		return {
			NeedsDeveloperMode(Section("Animation of the test characters")),
			Check("Repeat the animation", "Plays the animation again each time it ends.", &choices.loopAnimation, [&choices] { RunCrowdCommand("setTestCrowdLoop", { { "enabled", choices.loopAnimation } }); }),
			Browse("Idle", "The idle animation to play on every test character.", &choices.idle, [] {
				const auto idles = TestBench::IdleCache::Snapshot();
				if (idles.empty())
					return std::vector<std::string>{};
				std::vector<std::string> names{ "Default (Cicero)" };
				for (const TestBench::IdleChoice& idle : idles)
					names.push_back(idle.editorId);
				return names; }, {}, {}),
			Button("Play", "Plays the chosen idle on every test character standing, and on each one spawned later.", [&choices] {
				const auto idles = TestBench::IdleCache::Snapshot();
				const bool picked = choices.idle > 0 && choices.idle <= static_cast<int>(idles.size());
				RunCrowdCommand("playTestCrowdAnimation", { { "idle", picked ? idles[static_cast<std::size_t>(choices.idle - 1)].editorId : std::string{} } }); }),
			Button("Stop and freeze", "Stops the animation.", [] { RunCrowdCommand("playTestCrowdAnimation", { { "idle", "ResetRoot" } }); }, true),
		};
	}

	std::vector<Row> DebugRows()
	{
		auto& settings = Instance().settings;
		return {
			NeedsDeveloperMode(Section("Debug drawing and shaders")),
			VrOnly(Check("Show held hair", "Draws the strands hands hold, those in reach, and the hair hands push.", &settings.ShowGrabDebug)),
			Check("Show cape cloth", "Draws the edges of each cape simulated as cloth and a tick at every pinned point.", &settings.ShowClothDebug),
			Check("Show collision shapes", "Outlines the head, body and armor shapes and other bodies' capsules that hair collides with.", &settings.ShowColliderDebug),
			WithNote(Check("Show simulated bones", "Draws each simulated bone from its parent, coloured by who simulates it.", &settings.ShowJointDebug), "Lime: GPU. Amber: GPU, holding still. Grey: inactive. Purple: hdtSMP64. Orange: stretched or squeezed."),
			Check("Show skeletons", "Draws the skeletons of nearby characters and your hands.", &settings.ShowSkeletonDebug),
			SlideInt("Most characters drawn", "How many characters the drawings above cover, nearest first.", &settings.DebugMaxActors, 1, SmpPhysicsLimits::kMaxDebugActors),
			Button("Reload shaders", "Recompiles the skinning and debug line shaders from the shader folder on the next frame.", [] { Instance().ReloadVisualShaders(); }),
			NeedsDeveloperMode(Section("Rendering")),
			Note("Leave these on unless you are looking into a drawing fault."),
			Check("Draw from the newest GPU result", "Off, meshes follow the simulation a few frames late.", &settings.GpuSkinning),
			Check("Prepare all meshes in one go", "Builds every skinned mesh's matrices once per frame instead of once per draw.", &settings.BatchSkinPalette),
		};
	}

	/** @brief How every wearable item's physics files stand, as one line; empty before a check. */
	std::function<std::string()> CheckResult()
	{
		std::vector<std::function<std::vector<int>()>> states;
		for (const ItemKind* kind : { &ArmorKind(), &CloakKind(), &WigKind(), &HairPartKind() })
			states.push_back(HealthColours(std::make_shared<ScannedFiles>(ScannedFiles{ kind->forms, 0, {} }), 0));
		return [states = std::move(states)] {
			std::vector<int> all;
			for (const auto& kindStates : states) {
				const std::vector<int> found = kindStates();
				all.insert(all.end(), found.begin(), found.end());
			}
			return SettingsUi::HealthTally(all);
		};
	}

	void BuildSettingsPage()
	{
		model.title = "Settings";
		for (auto rows : { MainRows, CollisionRows, MovementRows, PerformanceRows, DeadAndInvisibleRows })
			model.rows = Join(std::move(model.rows), rows());
		model.status = CurrentStatus;
		model.onSave = [] { return PluginSettings::Save(Instance()); };
		model.unsaved = [] { return PluginSettings::HasUnsavedChanges(Instance()); };
		model.onReset = [] { Instance().ResetSettings(); };
	}

	void RememberOnCpu(std::uint64_t a_id, bool a_baseForm)
	{
		auto& feature = Instance();
		for (const auto& row : feature.GetClaimRows()) {
			if (ClaimLineId(row) == a_id) {
				feature.AddOverride(row.actorFormID, row.file, a_baseForm ? SmpPhysicsFeature::OverrideScope::BaseForm : SmpPhysicsFeature::OverrideScope::PhysicsFile);
				PluginSettings::SaveOverrides(feature);
				return;
			}
		}
	}

	std::vector<SettingsUi::ClaimLine> ClaimLines()
	{
		auto& feature = Instance();
		std::vector<SettingsUi::ClaimLine> lines;
		auto rows = feature.GetClaimRows();
		std::ranges::sort(rows, [](const auto& a_left, const auto& a_right) { return std::tie(a_left.actorFormID, a_left.file) < std::tie(a_right.actorFormID, a_right.file); });
		for (const auto& row : rows) {
			const auto* actor = RE::TESForm::LookupByID<RE::Actor>(row.actorFormID);
			const char* name = actor ? actor->GetName() : nullptr;
			lines.push_back({ std::format("{} ({:08X})", name && *name ? name : "Unnamed", row.actorFormID), std::format("{}  {} bones", row.file, row.boneCount), row.enabled ? 1 : 0, ClaimLineId(row), row.state ? row.state : "", feature.CanRememberBaseForm(row.actorFormID) });
		}
		for (const std::string& declined : feature.GetDeclinedLines())
			lines.push_back({ "Not on the GPU", declined, -1 });
		return lines;
	}

	void BuildRunningPage()
	{
		claimsModel.title = "Running now";
		claimsModel.showFooter = false;
		claimsModel.status = CurrentStatus;
		claimsModel.rows = {
			Note("Everything simulated near you. Untick an item to compare it with hdtSMP64 until you close the game."),
			Text([] { return std::format("Measured CPU time: {:.2f} ms per frame, part of the total.", Instance().GetUiStatus().stepMilliseconds); }),
			Button("Restart physics on everyone nearby", "Sets up the physics of every loaded character again.", ReclaimEveryone),
		};
		claimsModel.claims = ClaimLines;
		claimsModel.onRemember = RememberOnCpu;
		claimsModel.rules = [] { return Instance().GetOverrideLines(); };
		claimsModel.onRemoveRule = [](std::size_t a_index) {
			if (Instance().RemoveOverride(a_index))
				PluginSettings::SaveOverrides(Instance());
		};
		claimsModel.onEnabled = [](std::uint64_t a_id, bool a_enabled) {
			for (const auto& row : Instance().GetClaimRows()) {
				if (ClaimLineId(row) == a_id) {
					Instance().SetClaimEnabled(row.actorFormID, row.file, a_enabled);
					return;
				}
			}
		};
	}

	std::vector<SettingsUi::ReportBlock> FileReports()
	{
		std::vector<SettingsUi::ReportBlock> blocks;
		for (auto& [file, text] : Instance().GetRepairReports())
			blocks.push_back({ file, std::move(text) });
		const json audit = NifProbe::XmlAuditResult();
		for (const auto& [key, title] : { std::pair{ "orphans", "Physics files nothing uses" }, std::pair{ "dangling", "Physics files that are missing" } }) {
			const json& list = audit[key];
			if (list.empty())
				continue;
			std::string text = std::string(title) + " (loose files only):\n";
			for (const auto& path : list)
				text += path.get<std::string>() + '\n';
			blocks.push_back({ std::format("{} ({})", title, list.size()), std::move(text) });
		}
		return blocks;
	}

	void BuildFilesPage()
	{
		reportModel.title = "Check physics files";
		reportModel.showFooter = false;
		reportModel.rows = {
			Note("Checks the physics files of every hair, armor and cloak you have installed, without anyone wearing them. Run it again after you change your mods."),
			Button("Check physics files", "", [] { NifProbe::Start(); }),
			Text([result = CheckResult()] {
				const auto [done, total] = NifProbe::Progress();
				if (NifProbe::Running())
					return std::format("Checking: {} of {}", done, total);
				return NifProbe::Generation() ? result() : std::string("Not checked yet."); }),
			Header("Problems found"),
			Note("Copy these for the mod's author. Problems on items worn since the game started are listed without a check."),
		};
		reportModel.reports = FileReports;
	}

	void BuildDeveloperPage()
	{
		developerModel.title = "Developer";
		developerModel.onSave = model.onSave;
		developerModel.unsaved = model.unsaved;
		developerModel.onReset = model.onReset;
		developerModel.rows = {
			WithNote(Check("Developer mode", "Shows the tools for trying items on, test characters and debug drawing.", &globals::state->developerMode, [] {
				if (!globals::state->developerMode) {
					crowdChoices.includePlayer = false;
					RunCrowdCommand("setTestCrowdIncludePlayer", { { "enabled", false } });
				}
			}),
				"Shows tools for mod authors and developers. It is off each time the game starts."),
		};
		for (auto rows : { DressRows, TestCharacterRows, AnimationRows, DebugRows })
			developerModel.rows = Join(std::move(developerModel.rows), rows());
	}
}

void PluginUi::Register()
{
	BuildSettingsPage();
	BuildRunningPage();
	BuildFilesPage();
	BuildDeveloperPage();

	const auto shaderAlerts = [] { return Util::ShaderAlertLines(Util::GetShaderFailures()); };
	for (SettingsUi::Model* page : { &model, &claimsModel, &reportModel, &developerModel })
		page->alerts = shaderAlerts;

	SettingsUi::Register({ &model, &claimsModel, &reportModel, &developerModel });
}
