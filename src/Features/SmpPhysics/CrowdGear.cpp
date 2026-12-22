// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#include "CrowdGear.h"

#include "CrowdHairParts.h"
#include "Globals.h"
#include "Utils/DevBenchUx.h"
#include "Utils/StringUtils.h"
#include "Utils/TestBench/ActorGear.h"
#include "Utils/TestBench/CrowdFilter.h"
#include "Utils/TestBench/Restore.h"
#include "Utils/TestBench/TestCrowdActions.h"
#include "Utils/TestBench/TestCrowdLayout.h"
#include "engine/NifProbe.h"
#include "plugin/Instance.h"
#include "plugin/Settings.h"
#include "smp/XmlAudit.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <fstream>
#include <numbers>
#include <ranges>
#include <set>

namespace SmpPhysics
{
	namespace
	{
		using namespace TestBench;
		using Slot = RE::BGSBipedObjectForm::BipedObjectSlot;

		constexpr const char* kHumanoidKeyword = "ActorTypeNPC";
		constexpr RE::FormID kPlayerBase = 0x7;
		constexpr std::uint32_t kNonPlayable = 1u << 2;
		constexpr std::size_t kWearerPool = 120;  ///< Enough to hold every race and sex several times over.
		constexpr std::size_t kMaxPiecesEach = 4;
		constexpr std::size_t kMaxOutcomes = 5000;
		constexpr std::uintmax_t kMaxRecipeBytes = 4u << 20;
		constexpr auto kMeasureSlice = std::chrono::milliseconds(3);
		constexpr auto kSettleAtLeast = std::chrono::seconds(3);  ///< A rig that blows up does so within its first seconds.
		constexpr auto kSettleAtMost = std::chrono::seconds(10);
		constexpr auto kLongestFrame = std::chrono::milliseconds(200);
		constexpr float kSamePlace = 6000.0f;  ///< Farther than this from where a recipe stood, its characters would not be loaded.
		constexpr float kIdleDrift = 32.0f;

		std::string KeyOf(const RE::TESForm* a_form)
		{
			const auto* file = a_form ? a_form->GetFile(0) : nullptr;
			if (!file || a_form->IsDynamicForm())
				return {};
			return FormatFormKey({ std::string(file->GetFilename()), a_form->GetLocalFormID() });
		}

		/** @brief The form a key names, or null with a_problem saying which part is missing. */
		RE::TESForm* FindForm(const std::string& a_key, std::string& a_problem)
		{
			auto* handler = RE::TESDataHandler::GetSingleton();
			const auto key = ParseFormKey(a_key);
			if (!handler || !key) {
				a_problem = "unreadable form";
				return nullptr;
			}
			if (!handler->LookupModByName(key->plugin)) {
				a_problem = std::format("{} is not installed", key->plugin);
				return nullptr;
			}
			auto* form = handler->LookupForm(key->localId, key->plugin);
			if (!form)
				a_problem = std::format("{} has no such form, or is not active", key->plugin);
			return form;
		}

		std::string NameOf(const RE::TESForm& a_form)
		{
			const char* name = a_form.GetName();
			if (name && *name)
				return name;
			const char* editorId = a_form.GetFormEditorID();
			return editorId && *editorId ? editorId : "unnamed";
		}

		std::uint64_t BodyOf(const RE::TESRace& a_race, bool a_female)
		{
			return (static_cast<std::uint64_t>(a_race.GetFormID()) << 1) | (a_female ? 1u : 0u);
		}

		/** @brief Everyone gear can be tried on: named adult humanoids that are not made from a template, so each always looks the same. */
		std::vector<RE::TESNPC*> Candidates()
		{
			std::vector<RE::TESNPC*> candidates;
			auto* handler = RE::TESDataHandler::GetSingleton();
			if (!handler)
				return candidates;
			for (RE::TESNPC* npc : handler->GetFormArray<RE::TESNPC>()) {
				if (!npc || npc->GetFormID() == kPlayerBase || npc->IsDeleted() || npc->baseTemplateForm || npc->IsDynamicForm() || !npc->race || !npc->race->HasKeywordString(kHumanoidKeyword))
					continue;
				const char* name = npc->GetName();
				const CharacterTraits traits{ npc->race->IsChildRace(), npc->race->GetFormEditorID(), false };
				if (name && *name && PassesFilter(traits, {}))
					candidates.push_back(npc);
			}
			return candidates;
		}

		std::vector<std::string> HairFiles(const RE::BGSHeadPart& a_part)
		{
			std::vector<std::string> files = NifProbe::XmlPaths(a_part.GetFormID());
			for (const RE::BGSHeadPart* extra : a_part.extraParts) {
				if (extra)
					files.append_range(NifProbe::XmlPaths(extra->GetFormID()));
			}
			return files;
		}

		void Normalize(std::vector<std::string>& a_files)
		{
			for (std::string& file : a_files)
				file = NormalizeXmlPath(file);
			std::ranges::sort(a_files);
			a_files.erase(std::ranges::unique(a_files).begin(), a_files.end());
		}

		GearKind KindOf(const RE::TESObjectARMO& a_armor)
		{
			if ((a_armor.formFlags & kNonPlayable) != 0)
				return GearKind::BodyPart;
			if ((a_armor.HasPartOf(Slot::kHair) || a_armor.HasPartOf(Slot::kLongHair)) && !a_armor.HasPartOf(Slot::kHead))
				return GearKind::Wig;
			if (a_armor.HasPartOf(Slot::kBody))
				return GearKind::Armor;
			const bool cloak = std::ranges::any_of(a_armor.armorAddons, [](const RE::TESObjectARMA* a_addon) {
				return a_addon && std::ranges::any_of(a_addon->bipedModels, [](const auto& a_model) { return a_model.GetModel() && IsCloakModelPath(a_model.GetModel()); });
			});
			return cloak ? GearKind::Cloak : GearKind::Accessory;
		}

		bool ArmorFits(const RE::TESObjectARMO& a_armor, RE::TESRace& a_race, bool a_female)
		{
			return std::ranges::any_of(a_armor.armorAddons, [&](const RE::TESObjectARMA* a_addon) {
				const char* model = a_addon && a_addon->IsValidRace(&a_race) ? a_addon->bipedModels[a_female ? RE::SEXES::kFemale : RE::SEXES::kMale].GetModel() : nullptr;
				return model && *model;
			});
		}

		/** @brief Where the player is, as the form a recipe names: the worldspace outdoors, the cell indoors. */
		std::string SpaceOf(const RE::Actor& a_actor)
		{
			if (const auto* world = a_actor.GetWorldspace())
				return KeyOf(world);
			return KeyOf(a_actor.GetParentCell());
		}

		std::filesystem::path RecipeFolder()
		{
			return PluginSettings::OverridesFile().parent_path() / "Crowds";
		}

		bool Matches(const GearPiece& a_piece, const std::string& a_match)
		{
			if (a_match.empty())
				return true;
			const std::string part = Util::ToLowerAscii(a_match);
			const auto holds = [&part](const std::string& a_text) { return Util::ToLowerAscii(a_text).contains(part); };
			return holds(a_piece.name) || holds(a_piece.key) || std::ranges::any_of(a_piece.files, holds);
		}

		void OnGameThread(std::function<void()> a_work)
		{
			if (auto* task = SKSE::GetTaskInterface())
				task->AddTask(std::move(a_work));
		}
	}

	CrowdGear& GetCrowdGear()
	{
		static CrowdGear gear;
		return gear;
	}

	void CrowdGear::SetStatus(std::string a_text)
	{
		const std::scoped_lock lock(mutex);
		status = std::move(a_text);
	}

	std::string CrowdGear::Status() const
	{
		const std::scoped_lock lock(mutex);
		return status;
	}

	bool CrowdGear::Busy() const
	{
		const std::scoped_lock lock(mutex);
		return job != Job::None;
	}

	json CrowdGear::Report() const
	{
		const std::scoped_lock lock(mutex);
		json rows = json::array();
		for (const Outcome& outcome : outcomes) {
			rows.push_back({ { "form", outcome.key }, { "name", outcome.name }, { "kind", outcome.kind }, { "result", outcome.result }, { "variants", outcome.variants } });
			if (!outcome.detail.empty())
				rows.back()["detail"] = outcome.detail;
		}
		return { { "busy", job != Job::None }, { "status", status }, { "totals", totals }, { "pieces", std::move(rows) } };
	}

	void CrowdGear::AddOutcome(Outcome a_outcome)
	{
		if (a_outcome.result != "claimed")
			logger::info("[Test Crowd] {} {} ({}) is {}{}{}", a_outcome.kind, a_outcome.name, a_outcome.key, a_outcome.result, a_outcome.detail.empty() ? "" : ": ", a_outcome.detail);
		const std::scoped_lock lock(mutex);
		++totals[a_outcome.result];
		if (outcomes.size() < kMaxOutcomes)
			outcomes.push_back(std::move(a_outcome));
	}

	void CrowdGear::Begin(Job a_job, GearChoice a_choice)
	{
		{
			const std::scoped_lock lock(mutex);
			job = a_job;
			outcomes.clear();
			totals.clear();
			status = "Reading the installed physics gear.";
		}
		step = Step::Scan;
		choice = std::move(a_choice);
		choice.characters = std::clamp<std::size_t>(choice.characters, 1, kMaxTestCrowd);
		pieces.clear();
		measured = 0;
		left.clear();
		triedAgain.clear();
		worn.clear();
		batches = 0;
		judgedPieces = 0;
		if (NifProbe::Generation() == 0 && !NifProbe::Running())
			NifProbe::Start();
	}

	void CrowdGear::Finish(std::string a_status)
	{
		logger::info("[Test Crowd] {}", a_status);
		TestBench::GetCrowd().SetReport(a_status);
		const std::scoped_lock lock(mutex);
		job = Job::None;
		status = std::move(a_status);
	}

	void CrowdGear::SpawnSample(GearChoice a_choice)
	{
		OnGameThread([this, choice = std::move(a_choice)] { Begin(Job::Sample, choice); });
	}

	void CrowdGear::StartSweep(GearChoice a_choice)
	{
		OnGameThread([this, choice = std::move(a_choice)] { Begin(Job::Sweep, choice); });
	}

	void CrowdGear::Stop()
	{
		OnGameThread([this] {
			if (job != Job::None)
				Finish(std::format("Stopped after {} batches and {} pieces.", batches, judgedPieces));
		});
	}

	void CrowdGear::Forget()
	{
		hairBases.clear();
		worn.clear();
		if (job != Job::None)
			Finish("Stopped, because the test crowd was removed.");
	}

	void CrowdGear::LoadRecipe(std::string a_name, bool a_aheadOfPlayer)
	{
		OnGameThread([this, name = RecipeFileName(a_name), a_aheadOfPlayer] {
			const std::filesystem::path file = RecipeFolder() / (name + ".json");
			std::error_code failed;
			const auto size = std::filesystem::file_size(file, failed);
			if (name.empty() || failed || size > kMaxRecipeBytes) {
				SetStatus(std::format("There is no crowd recipe named '{}'.", name));
				return;
			}
			std::string text(static_cast<std::size_t>(size), '\0');
			std::ifstream stream(file, std::ios::binary);
			stream.read(text.data(), static_cast<std::streamsize>(size));
			std::string problem;
			auto read = DecodeRecipe(text, problem);
			if (!read) {
				SetStatus(std::format("The crowd recipe '{}' cannot be read: {}.", name, problem));
				return;
			}
			Begin(Job::Recipe, {});
			recipe = std::move(*read);
			aheadOfPlayer = a_aheadOfPlayer;
		});
	}

	void CrowdGear::SaveRecipe(std::string a_name)
	{
		OnGameThread([this, name = RecipeFileName(a_name)] {
			const CrowdRecipe captured = Capture(name);
			if (name.empty() || captured.characters.empty()) {
				SetStatus(name.empty() ? "A crowd recipe needs a name." : "No test characters stand, so there is nothing to save.");
				return;
			}
			std::error_code failed;
			std::filesystem::create_directories(RecipeFolder(), failed);
			std::ofstream stream(RecipeFolder() / (name + ".json"), std::ios::binary | std::ios::trunc);
			stream << EncodeRecipe(captured) << '\n';
			stream.close();
			SetStatus(stream ? std::format("Saved {} characters as '{}'.", captured.characters.size(), name) : std::format("'{}' could not be written.", name));
		});
	}

	std::vector<std::string> CrowdGear::RecipeNames()
	{
		std::vector<std::string> names;
		std::error_code failed;
		for (std::filesystem::directory_iterator entry(RecipeFolder(), failed), end; !failed && entry != end; entry.increment(failed)) {
			if (entry->path().extension() == ".json")
				names.push_back(Util::PathUtf8(entry->path().stem()));
		}
		std::ranges::sort(names);
		return names;
	}

	TestBench::CrowdRecipe CrowdGear::Capture(std::string a_name) const
	{
		CrowdRecipe captured;
		captured.name = std::move(a_name);
		const TestCrowd& crowd = GetCrowd();
		captured.seed = crowd.WasPlaced() ? recipe.seed : 0;
		const auto* player = globals::game::player;
		if (!player)
			return captured;
		// The place a crowd was put down from is kept, so saving a loaded crowd again gives the same recipe.
		const bool samePlace = crowd.WasPlaced() && recipe.space == SpaceOf(*player);
		captured.space = SpaceOf(*player);
		captured.heading = samePlace ? recipe.heading : player->GetAngleZ();
		captured.position = samePlace ? recipe.position : std::array{ player->GetPositionX(), player->GetPositionY(), player->GetPositionZ() };
		captured.idle = crowd.Animated() ? crowd.Animation() : std::string{};
		captured.loop = crowd.Loops();
		for (const RE::ObjectRefHandle& handle : crowd.Standing()) {
			const auto reference = handle.get();
			auto* actor = reference ? reference->As<RE::Actor>() : nullptr;
			auto* base = actor ? actor->GetActorBase() : nullptr;
			if (!base)
				continue;
			RecipeCharacter character;
			character.base = KeyOf(base);
			if (character.base.empty())
				continue;
			character.race = KeyOf(base->race);
			character.female = base->IsFemale();
			const RE::NiPoint3 position = actor->GetPosition();
			const auto offset = ToHeading({ captured.position[0], captured.position[1] }, captured.heading, { position.x, position.y });
			character.right = offset[0];
			character.forward = offset[1];
			character.up = position.z - captured.position[2];
			character.turn = WrapAngle(actor->GetAngleZ() - captured.heading);
			if (GetRestorer().HasGivenHeadParts(base->GetFormID()))
				character.hair = KeyOf(base->GetCurrentHeadPartByType(RE::BGSHeadPart::HeadPartType::kHair));
			if (GetRestorer().HasGivenHairColor(base->GetFormID()) && base->headRelatedData)
				character.hairColor = KeyOf(base->headRelatedData->hairColor);
			const auto known = placedAs.find(actor->GetFormID());
			const RecipeCharacter* from = crowd.WasPlaced() && known != placedAs.end() ? &recipe.characters[known->second] : nullptr;
			std::vector<RecipeGear> gear;
			for (const WornItem& item : ReadGear(*actor).worn) {
				std::string key = KeyOf(RE::TESForm::LookupByID(item.item));
				if (key.empty())
					continue;
				RecipeGear row{ std::move(key), item.leftHand };
				// Other mods put items of their own on a character by script; those are not part of a crowd placed here.
				if (!from || std::ranges::contains(from->gear, row) || GetRestorer().HasGivenItem(actor->GetFormID(), item.item))
					gear.push_back(std::move(row));
			}
			std::ranges::sort(gear, {}, [](const RecipeGear& a_gear) { return std::tie(a_gear.form, a_gear.leftHand); });
			if (from) {
				// The order gear goes on in decides what pushes what off, so it is kept.
				for (const RecipeGear& row : from->gear) {
					if (const auto kept = std::ranges::find(gear, row); kept != gear.end()) {
						character.gear.push_back(row);
						gear.erase(kept);
					}
				}
				// An idle moves a character a little; only one that was moved on purpose gets a new place.
				if (std::hypot(character.right - from->right, character.forward - from->forward) < kIdleDrift) {
					character.right = from->right;
					character.forward = from->forward;
					character.turn = from->turn;
					character.up = from->up ? from->up : character.up;
				}
			}
			character.gear.insert(character.gear.end(), gear.begin(), gear.end());
			captured.characters.push_back(std::move(character));
		}
		return captured;
	}

	void CrowdGear::Survey()
	{
		auto* handler = RE::TESDataHandler::GetSingleton();
		if (!handler)
			return;
		std::vector<RE::TESNPC*> candidates;
		std::vector<CoverItem> items;
		for (RE::TESNPC* npc : Candidates()) {
			const std::string key = KeyOf(npc);
			if (key.empty())
				continue;
			const std::uint64_t body = BodyOf(*npc->race, npc->IsFemale());
			bodies.try_emplace(body, npc->race, npc->IsFemale());
			items.push_back({ key, { "body:" + KeyOf(npc->race) + (npc->IsFemale() ? "f" : "m"), "plugin:" + key.substr(0, key.find('|')) } });
			candidates.push_back(npc);
		}
		wearers.clear();
		for (const std::size_t index : CoverOrder(items, choice.seed, kWearerPool))
			wearers.push_back({ items[index].key, BodyOf(*candidates[index]->race, candidates[index]->IsFemale()) });

		std::vector<GearPiece> found;
		const auto add = [&](const RE::TESForm& a_form, GearKind a_kind, std::uint32_t a_slots, std::vector<std::string> a_files, const auto& a_fits) {
			if (a_files.empty() || !choice.kinds[static_cast<std::size_t>(a_kind)])
				return;
			GearPiece piece{ KeyOf(&a_form), NameOf(a_form), a_kind, a_slots, std::move(a_files), 0, {}, 1 };
			Normalize(piece.files);
			if (piece.key.empty() || !Matches(piece, choice.match))
				return;
			for (const auto& [body, traits] : bodies) {
				if (a_fits(*traits.first, traits.second))
					piece.bodies.push_back(body);
			}
			found.push_back(std::move(piece));
		};
		for (const RE::TESObjectARMO* armor : handler->GetFormArray<RE::TESObjectARMO>()) {
			if (armor && !armor->formEnchanting)
				add(*armor, KindOf(*armor), static_cast<std::uint32_t>(armor->GetSlotMask().underlying()), NifProbe::XmlPaths(armor->GetFormID()), [armor](RE::TESRace& a_race, bool a_female) { return ArmorFits(*armor, a_race, a_female); });
		}
		// Anything worn on the head hides the hair, so hair takes those slots.
		constexpr auto kHairSlots = static_cast<std::uint32_t>(Slot::kHead) | static_cast<std::uint32_t>(Slot::kHair) | static_cast<std::uint32_t>(Slot::kLongHair);
		for (RE::BGSHeadPart* part : handler->GetFormArray<RE::BGSHeadPart>()) {
			if (part && part->type == RE::BGSHeadPart::HeadPartType::kHair && !part->IsExtraPart())
				add(*part, GearKind::Hair, kHairSlots, HairFiles(*part), [part](const RE::TESRace& a_race, bool a_female) { return CrowdHairParts::Suits(*part, &a_race, a_female); });
		}
		pieces = MergeVariants(std::move(found));
	}

	bool CrowdGear::MeasureSome()
	{
		const auto until = Clock::now() + kMeasureSlice;
		while (measured < pieces.size() && Clock::now() < until) {
			pieces[measured].bones = static_cast<std::size_t>(std::max(Instance().ItemBoneCounts({ pieces[measured].files }).front(), 0));
			++measured;
		}
		return measured == pieces.size();
	}

	void CrowdGear::PlanFirst()
	{
		for (const std::size_t index : SampleOrder(pieces, choice.seed)) {
			if (FitsAnyone(pieces[index], wearers))
				left.push_back(index);
			else if (job == Job::Sweep)
				AddOutcome({ pieces[index].key, pieces[index].name, std::string(GearKindName(pieces[index].kind)), "not tried", "no character it fits", pieces[index].variants });
		}
		if (job == Job::Sweep && choice.limit > 0 && left.size() > choice.limit)
			left.resize(choice.limit);
	}

	std::optional<TestBench::CrowdRecipe> CrowdGear::NextBatch()
	{
		if (left.empty() || (job == Job::Sample && batches > 0))
			return std::nullopt;
		CrowdPlan plan = PlanCrowd(pieces, left, wearers, choice.characters, kMaxPiecesEach);
		left = std::move(plan.left);
		const auto* player = globals::game::player;
		if (!player || plan.characters.empty())
			return std::nullopt;
		CrowdRecipe batch;
		batch.seed = choice.seed;
		batch.space = SpaceOf(*player);
		batch.position = { player->GetPositionX(), player->GetPositionY(), player->GetPositionZ() };
		batch.heading = player->GetAngleZ();
		if (choice.animate) {
			batch.idle = GetCrowd().Animation();
			batch.loop = true;
		}
		for (const PlannedCharacter& planned : plan.characters) {
			const Wearer& wearer = wearers[planned.wearer];
			const auto& [race, female] = bodies.at(wearer.body);
			const TestCrowdSlot slot = TestCrowdSlotFor(batch.characters.size());
			RecipeCharacter character;
			character.base = wearer.key;
			character.race = KeyOf(race);
			character.female = female;
			character.right = slot.right;
			character.forward = slot.forward;
			character.turn = std::numbers::pi_v<float>;
			for (const std::size_t index : planned.pieces) {
				if (pieces[index].kind == GearKind::Hair)
					character.hair = pieces[index].key;
				else
					character.gear.push_back({ pieces[index].key, false });
			}
			batch.characters.push_back(std::move(character));
		}
		return batch;
	}

	void CrowdGear::DressActor(RE::FormID a_actor, RecipeCharacter a_look)
	{
		OnGameThread([this, a_actor, look = std::move(a_look)] {
			auto* actor = RE::TESForm::LookupByID<RE::Actor>(a_actor);
			auto* base = actor ? actor->GetActorBase() : nullptr;
			if (!base || !actor->Is3DLoaded()) {
				SetStatus(std::format("{:08X} is not a character standing here.", a_actor));
				return;
			}
			std::string problems;
			for (const RecipeGear& gear : look.gear) {
				std::string problem;
				auto* form = FindForm(gear.form, problem);
				if (auto* object = form ? form->As<RE::TESBoundObject>() : nullptr)
					GetCrowd().Give(*actor, *object);
				else
					problems += std::format(" {}: {}.", gear.form, form ? "it cannot be worn" : problem);
			}
			if (GiveHair(*base, look))
				actor->DoReset3D(true);
			SetStatus(std::format("Dressed {} ({:08X}).{}", actor->GetDisplayFullName(), a_actor, problems));
		});
	}

	bool CrowdGear::GiveHair(RE::TESNPC& a_base, const RecipeCharacter& a_character)
	{
		bool given = false;
		std::string problem;
		if (!a_character.hair.empty()) {
			auto* form = FindForm(a_character.hair, problem);
			auto* part = form ? form->As<RE::BGSHeadPart>() : nullptr;
			if (part && CrowdHairParts::Suits(*part, a_base.race, a_base.IsFemale())) {
				GetRestorer().GiveHeadPart(a_base, *part);
				given = true;
			} else {
				AddOutcome({ a_character.hair, form ? NameOf(*form) : "", "hair", "missing", form ? "it does not suit the character" : problem, 1 });
			}
		}
		if (!a_character.hairColor.empty()) {
			auto* form = FindForm(a_character.hairColor, problem);
			if (auto* color = form ? form->As<RE::BGSColorForm>() : nullptr) {
				GetRestorer().GiveHairColor(a_base, *color);
				given = true;
			} else {
				AddOutcome({ a_character.hairColor, "", "hair colour", "missing", problem, 1 });
			}
		}
		return given;
	}

	void CrowdGear::TakeHairBack()
	{
		for (const RE::FormID id : hairBases) {
			if (auto* base = RE::TESForm::LookupByID<RE::TESNPC>(id)) {
				(void)GetRestorer().RestoreHeadParts(*base);
				(void)GetRestorer().RestoreHairColor(*base);
			}
		}
		hairBases.clear();
	}

	void CrowdGear::Place(const CrowdRecipe& a_recipe, bool a_whereItStood)
	{
		TakeHairBack();
		worn.clear();
		const auto* player = globals::game::player;
		if (!player)
			return;
		CrowdRecipe from = a_recipe;
		if (!a_whereItStood) {
			from.space = SpaceOf(*player);
			from.position = { player->GetPositionX(), player->GetPositionY(), player->GetPositionZ() };
			from.heading = player->GetAngleZ();
		}
		std::vector<TestCrowd::Placement> placements;
		std::vector<std::size_t> indices;         // Of each placement in the recipe; a character whose base is missing has none.
		std::map<RE::FormID, std::string> looks;  // Hair and colour live on the base, so the first character of each decides.
		for (const RecipeCharacter& character : from.characters) {
			std::string problem;
			auto* form = FindForm(character.base, problem);
			auto* base = form ? form->As<RE::TESNPC>() : nullptr;
			if (!base) {
				AddOutcome({ character.base, "", "character", "missing", form ? "it is not a character" : problem, 1 });
				continue;
			}
			if ((!character.race.empty() && KeyOf(base->race) != character.race) || base->IsFemale() != character.female)
				AddOutcome({ character.base, NameOf(*base), "character", "different", "another mod changed its race or sex", 1 });
			const auto [look, first] = looks.try_emplace(base->GetFormID(), character.hair + character.hairColor);
			if (!first && look->second != character.hair + character.hairColor)
				AddOutcome({ character.hair, NameOf(*base), "hair", "missing", "another character of the recipe shares its hair", 1 });
			if (first && GiveHair(*base, character))
				hairBases.push_back(base->GetFormID());
			if (first && !character.hair.empty() && GetRestorer().HasGivenHeadParts(base->GetFormID())) {
				if (auto* part = base->GetCurrentHeadPartByType(RE::BGSHeadPart::HeadPartType::kHair)) {
					auto files = HairFiles(*part);
					Normalize(files);
					worn.push_back({ character.hair, NameOf(*part), "hair", std::move(files), placements.size(), 0, 1 });
				}
			}
			TestCrowd::Placement placement;
			placement.base = base;
			const auto spot = FromHeading({ from.position[0], from.position[1] }, from.heading, character.right, character.forward);
			placement.toGround = !a_whereItStood || !character.up;
			placement.position = { spot[0], spot[1], from.position[2] + (placement.toGround ? 0.0f : *character.up) };
			placement.heading = from.heading + character.turn;
			for (const RecipeGear& gear : character.gear) {
				auto* item = FindForm(gear.form, problem);
				const auto* object = item ? item->As<RE::TESBoundObject>() : nullptr;
				if (!object) {
					AddOutcome({ gear.form, "", "gear", "missing", item ? "it cannot be worn" : problem, 1 });
					continue;
				}
				placement.gear.push_back({ object->GetFormID(), gear.leftHand, {} });
				if (const auto* armor = object->As<RE::TESObjectARMO>()) {
					auto files = NifProbe::XmlPaths(armor->GetFormID());
					Normalize(files);
					worn.push_back({ gear.form, NameOf(*armor), std::string(GearKindName(KindOf(*armor))), std::move(files), placements.size(), 0, 1 });
				}
			}
			placements.push_back(std::move(placement));
			indices.push_back(static_cast<std::size_t>(&character - from.characters.data()));
		}
		recipe = std::move(from);
		const std::vector<RE::FormID> actors = GetCrowd().Place(placements, recipe.idle, recipe.loop);
		placedAs.clear();
		for (std::size_t placement = 0; placement < actors.size(); ++placement) {
			if (actors[placement])
				placedAs[actors[placement]] = indices[placement];
		}
		for (Worn& item : worn) {
			item.actor = actors[item.character];
			const auto piece = std::ranges::find(pieces, item.key, &GearPiece::key);
			if (piece != pieces.end())
				item.variants = piece->variants;
		}
		if (!recipe.idle.empty() && !GetCrowd().Animated())
			AddOutcome({ recipe.idle, "", "idle", "missing", "no installed mod has this animation", 1 });
		++batches;
		waited = {};
		lastTick = Clock::now();
	}

	bool CrowdGear::Judge(bool a_last)
	{
		std::map<RE::FormID, std::map<std::string, bool>> claimed;  // Per actor and file: whether the claim holds together.
		const json solved = Instance().SolverBonesJson(json::object());
		for (const json& claim : solved["claims"]) {
			const bool sound = std::ranges::none_of(claim["bones"], [](const json& a_bone) { return !a_bone.value("finite", true) || a_bone.value("exceedsReach", false); });
			const auto [file, added] = claimed[claim["actorFormID"].get<RE::FormID>()].try_emplace(NormalizeXmlPath(claim["file"].get<std::string>()), sound);
			file->second = file->second && sound;
		}
		std::map<std::string, std::string> declined;
		const json state = a_last ? Instance().BuildStatusJson() : json{ { "declined", json::array() } };
		for (const json& entry : state["declined"])
			declined[NormalizeXmlPath(entry["file"].get<std::string>())] = entry["reason"].get<std::string>();

		std::vector<Outcome> judged;
		for (const Worn& item : worn) {
			auto* actor = item.actor ? RE::TESForm::LookupByID<RE::Actor>(item.actor) : nullptr;
			Outcome outcome{ item.key, item.name, item.kind, "claimed", {}, item.variants };
			std::size_t claimedFiles = 0;
			for (const std::string& file : item.files) {
				const auto rows = actor ? claimed.find(actor->GetFormID()) : claimed.end();
				const auto claim = rows != claimed.end() ? rows->second.find(file) : std::map<std::string, bool>::iterator{};
				if (rows == claimed.end() || claim == rows->second.end())
					continue;
				++claimedFiles;
				if (!claim->second) {
					outcome.result = "unhealthy";
					outcome.detail = file + ": its bones left their reach";
				}
			}
			if (item.files.empty()) {
				outcome.result = "no physics";
			} else if (claimedFiles == 0) {
				if (!a_last)
					return false;
				const auto reason = std::ranges::find_if(item.files, [&declined](const std::string& a_file) { return declined.contains(a_file); });
				const auto key = ParseFormKey(item.key);
				auto* handler = RE::TESDataHandler::GetSingleton();
				const RE::FormID form = key ? handler->LookupFormID(key->localId, key->plugin) : 0;
				const bool hair = item.kind == "hair";
				if (!actor || !actor->Is3DLoaded()) {
					outcome.result = "not tried";
					outcome.detail = "the character did not load";
				} else if (!hair && std::ranges::none_of(ReadGear(*actor).worn, [form](const WornItem& a_worn) { return a_worn.item == form; })) {
					outcome.result = "not worn";
					outcome.detail = "the game would not put it on, or something else pushed it off";
				} else if (reason != item.files.end() && declined[*reason] == SmpPhysicsFeature::kClaimLimitReason) {
					// The crowd was too large, which says nothing about the piece.
					const auto piece = std::ranges::find(pieces, item.key, &GearPiece::key);
					if (job == Job::Sweep && piece != pieces.end() && triedAgain.insert(item.key).second) {
						left.push_back(static_cast<std::size_t>(piece - pieces.begin()));
						continue;
					}
					outcome.result = "not tried";
					outcome.detail = declined[*reason];
				} else if (reason != item.files.end()) {
					outcome.result = "declined";
					outcome.detail = *reason + ": " + declined[*reason];
				} else {
					outcome.result = "not offered";
					outcome.detail = "hdtSMP64 did not offer " + item.files.front();
				}
			} else if (outcome.result == "claimed" && Instance().ItemHealths({ item.files }).front() == Health::Broken) {
				outcome.result = "unhealthy";
				outcome.detail = "one of its physics files is broken";
			}
			judged.push_back(std::move(outcome));
		}
		judgedPieces += judged.size();
		for (Outcome& outcome : judged)
			AddOutcome(std::move(outcome));
		worn.clear();
		return true;
	}

	void CrowdGear::Tick()
	{
		if (job == Job::None)
			return;
		switch (step) {
		case Step::Scan:
			if (NifProbe::Running())
				return;
			if (NifProbe::Generation() == 0) {
				Finish("The physics scan failed; see the log.");
				return;
			}
			if (job == Job::Recipe) {
				step = Step::Clear;
				return;
			}
			Survey();
			step = Step::Measure;
			return;
		case Step::Measure:
			if (!MeasureSome()) {
				SetStatus(std::format("Reading physics file sets: {} of {}.", measured, pieces.size()));
				return;
			}
			PlanFirst();
			if (left.empty()) {
				Finish("No installed physics gear matches, or no character fits it.");
				return;
			}
			step = Step::Clear;
			return;
		case Step::Clear:
			{
				if (!GetCrowd().MakeRoom())
					return;
				if (job == Job::Recipe) {
					const auto* player = globals::game::player;
					const bool there = player && !aheadOfPlayer && recipe.space == SpaceOf(*player) && std::hypot(recipe.position[0] - player->GetPositionX(), recipe.position[1] - player->GetPositionY()) < kSamePlace;
					Place(recipe, there);
				} else if (const auto batch = NextBatch()) {
					Place(*batch, true);
				} else {
					Finish("There is no player to place a crowd beside.");
					return;
				}
				step = Step::Settle;
				return;
			}
		case Step::Settle:
			{
				// Nothing is offered or claimed while the game is paused or stalls, so only running time counts.
				const auto now = Clock::now();
				if (const auto* ui = RE::UI::GetSingleton(); !ui || ui->numPausesGame == 0)
					waited += std::min<Clock::duration>(now - lastTick, kLongestFrame);
				lastTick = now;
				if (waited < kSettleAtLeast)
					return;
				if (GetCrowd().Count() == 0) {
					Finish("Stopped: no test characters stand.");
					return;
				}
				if (!Judge(waited >= kSettleAtMost))
					return;
				if (job == Job::Sweep) {
					if (const auto batch = NextBatch()) {
						SetStatus(std::format("Sweeping: {} pieces done in {} batches, {} to go.", judgedPieces, batches, left.size() + worn.size()));
						Place(*batch, true);
						return;
					}
					GetCrowd().Clear();
					TakeHairBack();
				}
				std::string summary = job == Job::Sweep  ? std::format("Swept {} pieces in {} batches (seed {})", judgedPieces, batches, choice.seed) :
				                      job == Job::Sample ? std::format("Placed {} characters with {} pieces of the {} installed (seed {})", GetCrowd().Count(), judgedPieces, pieces.size(), choice.seed) :
				                                           std::format("Placed {} of the {} characters of '{}'", GetCrowd().Count(), recipe.characters.size(), recipe.name);
				{
					const std::scoped_lock lock(mutex);
					for (const auto& [result, amount] : totals)
						summary += std::format(", {} {}", amount, result);
				}
				Finish(summary + ".");
				return;
			}
		}
	}

	namespace
	{
		GearChoice ChoiceFrom(const json& a_args, std::size_t a_characters)
		{
			GearChoice choice;
			choice.characters = static_cast<std::size_t>(std::max(a_args.value("count", static_cast<int>(a_characters)), 1));
			choice.seed = a_args.value("seed", choice.seed);
			choice.match = a_args.value("match", std::string{});
			choice.limit = static_cast<std::size_t>(std::max(a_args.value("limit", 0), 0));
			choice.animate = a_args.value("animate", false);
			if (a_args.contains("kinds") && a_args["kinds"].is_array()) {
				for (std::size_t kind = 0; kind < kGearKinds; ++kind)
					choice.kinds[kind] = std::ranges::contains(a_args["kinds"], json(GearKindName(static_cast<GearKind>(kind))));
			}
			return choice;
		}
		constexpr std::size_t kSweepCharacters = 20;
	}

	void RegisterCrowdGearActions()
	{
		TOOL_COMMAND(kOwnerName, "spawnGearCrowd", "Find the installed gear with physics (hair, wigs, cloaks, armor, accessories, body parts) and spawn a crowd wearing a sample that differs as much as possible in physics file, kind, slot, mod, rig size and the races and sexes it fits. The same seed and mods give the same crowd. Args: count (number, 1 to 60, default 10), seed (number, default 1), kinds (optional array of hair, wig, cloak, armor, accessory, bodyPart), match (string, only gear whose name, plugin or physics file contains it), animate (bool, default false; they dance in a loop). Poll crowdGearReport until busy is false; it says what became of each piece.",
			[](const json& a_args) { GetCrowdGear().SpawnSample(ChoiceFrom(a_args, kDefaultTestCrowd)); });
		TOOL_COMMAND(kOwnerName, "sweepGear", "Put every installed piece of gear with physics on a character once, batch by batch, and record whether it was claimed, declined, unhealthy, not offered by hdtSMP64 or not worn. Pieces with the same kind, slots, physics files and fit are tried once and counted as variants. Args: count (characters per batch, default 20), seed (number, default 1), kinds, match, animate as in spawnGearCrowd, limit (number, stop after this many pieces, default all). Poll crowdGearReport; a batch takes 3 to 10 seconds.",
			[](const json& a_args) { GetCrowdGear().StartSweep(ChoiceFrom(a_args, kSweepCharacters)); });
		TOOL_COMMAND(kOwnerName, "stopGear", "Stop the sample, recipe or sweep that is running; a sweep keeps the report of what it covered.",
			[](const json&) { GetCrowdGear().Stop(); });
		TOOL_COMMAND(kOwnerName, "saveCrowdRecipe", "Write the test characters standing now to Data/SKSE/Plugins/GPUSMPPhysicsNG/Crowds/<name>.json: who they are, where they stand, their gear, given hair and colour, and the idle, with forms as plugin and local ID. Args: name (string). Read the outcome from crowdGearReport (status).",
			[](const json& a_args) { GetCrowdGear().SaveRecipe(a_args.value("name", std::string{})); });
		TOOL_COMMAND(kOwnerName, "loadCrowdRecipe", "Replace the test characters by a saved crowd. It stands exactly where it did when the player is near that place, else ahead of the player. What is missing is reported and the rest is built. Args: name (string, an entry of crowdRecipes), aheadOfPlayer (bool, default false; never use the saved place). Poll crowdGearReport until busy is false.",
			[](const json& a_args) { GetCrowdGear().LoadRecipe(a_args.value("name", std::string{}), a_args.value("aheadOfPlayer", false)); });
		TOOL_COMMAND(kOwnerName, "dressActor", "Give one character standing here, a test character or not, gear, a hairstyle or a hair colour on top of what it wears; restoreEverything puts it all back. Every character made from the same base shares the hair. Args: actorFormID (number, default 20 for the player), gear (array), hair (a hair head part), hairColor (a colour form); each form as a form ID number or as plugin|0xLOCALID. Read the outcome from crowdGearReport (status).",
			[](const json& a_args) {
				RecipeCharacter look;
				const auto key = [](const json& a_form) { return a_form.is_number_unsigned() ? KeyOf(RE::TESForm::LookupByID(a_form.get<RE::FormID>())) : a_form.is_string() ? a_form.get<std::string>() :
				                                                                                                                                                               std::string{}; };
				look.hair = key(a_args.value("hair", json()));
				look.hairColor = key(a_args.value("hairColor", json()));
				for (const json& form : a_args.value("gear", json::array()))
					look.gear.push_back({ key(form), false });
				GetCrowdGear().DressActor(a_args.value("actorFormID", 0x14u), std::move(look));
			});
		TOOL_QUERY(kOwnerName, "crowdRecipe", "The test characters standing now as the recipe saveCrowdRecipe would write, so two crowds can be compared without a file.",
			[](const json&) -> json { return json::parse(EncodeRecipe(GetCrowdGear().Capture({}))); });
		TOOL_QUERY(kOwnerName, "crowdGearReport", "What the running or last spawnGearCrowd, loadCrowdRecipe or sweepGear is doing (busy, status), how many pieces had each result (totals) and each piece's result: claimed, declined, unhealthy, not offered, not worn, not tried, no physics or missing, with the reason in detail.",
			[](const json&) -> json { return GetCrowdGear().Report(); });
		TOOL_QUERY(kOwnerName, "crowdRecipes", "The saved crowd recipes, by name.",
			[](const json&) -> json { return CrowdGear::RecipeNames(); });
	}
}
