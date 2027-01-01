#include "Restore.h"

#include "ActorGear.h"
#include "TestCrowd.h"

#include "Globals.h"
#include "Utils/ActorUtils.h"

#include <atomic>
#include <format>
#include <mutex>
#include <set>
#include <span>

namespace TestBench
{
	namespace
	{
		constexpr std::uint32_t kSerializationId = 'GSMP';
		constexpr std::uint32_t kDueRecord = 'UNDO';
		constexpr std::uint32_t kDueVersion = 1;
		constexpr std::uint32_t kMaxDueBytes = 1u << 20;

		std::atomic<std::size_t> activeChanges{ 0 };
		std::mutex reportMutex;
		std::string report = "Nothing has been put back yet.";

		void SetReport(std::string a_text)
		{
			logger::info("[Restore] {}", a_text);
			const std::scoped_lock lock(reportMutex);
			report = std::move(a_text);
		}

		bool FaceInSave(RE::TESNPC& a_base)
		{
			auto* save = RE::BGSSaveLoadGame::GetSingleton();
			return save && save->GetChange(&a_base, RE::TESNPC::ChangeFlags::kFace);
		}

		/** @brief Stops the save from keeping a face the tool gave back, which would hide any later change a mod makes to it. */
		void KeepFaceOutOfSave(RE::TESNPC& a_base, const std::optional<BaseRecord>& a_dropped)
		{
			if (a_dropped && !a_dropped->faceInSave && FaceInSave(a_base))
				a_base.RemoveChange(RE::TESNPC::ChangeFlags::kFace);
		}

		std::vector<RE::FormID> HeadPartsOf(const RE::TESNPC& a_base)
		{
			std::vector<RE::FormID> parts;
			if (a_base.headParts && a_base.numHeadParts > 0) {
				for (const RE::BGSHeadPart* part : std::span(a_base.headParts, static_cast<std::size_t>(a_base.numHeadParts)))
					parts.push_back(part ? part->GetFormID() : 0);
			}
			return parts;
		}

		std::string NameOf(RE::FormID a_form)
		{
			auto* form = RE::TESForm::LookupByID(a_form);
			auto* actor = form ? form->As<RE::Actor>() : nullptr;
			const char* name = actor ? actor->GetDisplayFullName() : form ? form->GetName() :
			                                                                nullptr;
			return name && *name ? std::format("{} ({:08X})", name, a_form) : std::format("{:08X}", a_form);
		}

		/** @brief The entry the game keeps its count of a_base's deaths in, or null before the first. */
		std::uint16_t* DeathCount(const RE::TESNPC& a_base)
		{
			auto* world = RE::TES::GetSingleton();
			if (!world)
				return nullptr;
			for (auto* entry : world->GetRuntimeData2().deadCount) {
				if (entry && entry->first == &a_base)
					return &entry->second;
			}
			return nullptr;
		}

		struct Outcome
		{
			std::size_t actors = 0;
			std::size_t bases = 0;
			std::vector<std::string> missing;  ///< Worn items their owner no longer has.
			std::vector<std::string> due;      ///< Characters that are finished when they load next.

			[[nodiscard]] std::string Describe(std::string_view a_start) const
			{
				std::string text = std::format("{}: {} characters and {} NPC bases are as they were.", a_start, actors, bases);
				const auto list = [&text](std::string_view a_title, const std::vector<std::string>& a_names) {
					if (a_names.empty())
						return;
					text += std::format(" {}: ", a_title);
					for (std::size_t index = 0; index < a_names.size(); ++index)
						text += (index ? ", " : "") + a_names[index];
					text += ".";
				};
				list("Could not be put back on, since the character no longer has it", missing);
				list("Waiting for the character to load", due);
				return text;
			}
		};
	}

	/** @brief The whole-ledger work behind the free functions. Game thread only. */
	struct RestorerAccess
	{
		static ChangeLedger& Ledger() { return GetRestorer().ledger; }
		static void Publish() { GetRestorer().Publish(); }

		static void RestoreActors(Outcome& a_outcome, const std::set<RE::FormID>& a_skip)
		{
			Restorer& restorer = GetRestorer();
			for (const RE::FormID id : Ledger().Actors()) {
				if (a_skip.contains(id))
					continue;
				auto* actor = RE::TESForm::LookupByID<RE::Actor>(id);
				if (actor) {
					for (const RE::FormID item : PlanActorRestore(*Ledger().FindActor(id), ReadGear(*actor)).missing)
						a_outcome.missing.push_back(std::format("{} of {}", NameOf(item), NameOf(id)));
				}
				if (actor && restorer.RestoreGear(*actor)) {
					++a_outcome.actors;
					GetCrowd().RunRestoreHooks(*actor);
				} else {
					Ledger().MarkDue(id);
					a_outcome.due.push_back(NameOf(id));
				}
			}
			Publish();
		}

		/** @return The bases put back, so characters made from them can be redrawn. */
		static std::set<const RE::TESNPC*> RestoreBases(Outcome& a_outcome)
		{
			Restorer& restorer = GetRestorer();
			std::set<const RE::TESNPC*> restored;
			for (RE::TESNPC* base : restorer.ChangedBases()) {
				const bool parts = restorer.RestoreHeadParts(*base);
				const bool color = restorer.RestoreHairColor(*base);
				if (parts || color)
					restored.insert(base);
			}
			a_outcome.bases += restored.size();
			for (const auto& [baseId, count] : Ledger().TakeDeaths()) {
				const auto* base = RE::TESForm::LookupByID<RE::TESNPC>(baseId);
				if (std::uint16_t* deaths = base ? DeathCount(*base) : nullptr)
					*deaths = count;
			}
			Publish();
			return restored;
		}

		static void Redraw(const std::set<const RE::TESNPC*>& a_bases)
		{
			if (a_bases.empty())
				return;
			Util::ForEachLoadedActor([&a_bases](RE::Actor* a_actor) {
				if (a_actor && a_actor->Is3DLoaded() && a_bases.contains(a_actor->GetActorBase()))
					a_actor->DoReset3D(true);
			});
		}
	};

	namespace
	{
		void RestoreEverythingNow()
		{
			Outcome outcome;
			const std::size_t crowd = GetCrowd().Count();
			GetCrowd().RemoveForRestore();
			RestorerAccess::RestoreActors(outcome, {});
			RestorerAccess::Redraw(RestorerAccess::RestoreBases(outcome));
			SetReport(outcome.Describe(std::format("Removed {} test characters", crowd)));
			GetCrowd().SetReport(RestoreReport());
		}

		/** @brief Finishes the restore of a character that was not in memory, or could not change its gear, when it was asked for. */
		struct LoadedSink final : RE::BSTEventSink<RE::TESObjectLoadedEvent>
		{
			RE::BSEventNotifyControl ProcessEvent(const RE::TESObjectLoadedEvent* a_event, RE::BSTEventSource<RE::TESObjectLoadedEvent>*) override
			{
				if (!a_event || !a_event->loaded || activeChanges.load(std::memory_order_relaxed) == 0)
					return RE::BSEventNotifyControl::kContinue;
				if (auto* task = SKSE::GetTaskInterface()) {
					task->AddTask([id = a_event->formID] {
						const ActorRecord* record = RestorerAccess::Ledger().FindActor(id);
						auto* actor = record && record->due ? RE::TESForm::LookupByID<RE::Actor>(id) : nullptr;
						if (actor && GetRestorer().RestoreGear(*actor))
							SetReport(std::format("Put {} back as it was, now that it is loaded.", NameOf(id)));
					});
				}
				return RE::BSEventNotifyControl::kContinue;
			}
		};

		void OnSave(SKSE::SerializationInterface* a_save)
		{
			const std::vector<std::uint8_t> bytes = RestorerAccess::Ledger().EncodeDue();
			if (!bytes.empty() && !a_save->WriteRecord(kDueRecord, kDueVersion, bytes.data(), static_cast<std::uint32_t>(bytes.size())))
				logger::error("[Restore] the characters still to be put back could not be written to the save");
		}

		void OnLoad(SKSE::SerializationInterface* a_save)
		{
			std::uint32_t type = 0;
			std::uint32_t version = 0;
			std::uint32_t length = 0;
			while (a_save->GetNextRecordInfo(type, version, length)) {
				if (type != kDueRecord || version != kDueVersion || length > kMaxDueBytes)
					continue;
				std::vector<std::uint8_t> bytes(length);
				bytes.resize(a_save->ReadRecordData(bytes.data(), length));
				const auto read = RestorerAccess::Ledger().DecodeDue(bytes, [a_save](std::uint32_t a_id) -> std::optional<std::uint32_t> {
					RE::FormID resolved = 0;
					return a_save->ResolveFormID(a_id, resolved) ? std::optional<std::uint32_t>(resolved) : std::nullopt;
				});
				if (!read)
					logger::error("[Restore] the save's list of characters to put back is damaged; what could be read is kept");
				else
					logger::info("[Restore] the save has {} characters still to put back", *read);
			}
			RestorerAccess::Publish();
			if (auto* task = SKSE::GetTaskInterface()) {
				task->AddTask([] {
					Outcome outcome;
					RestorerAccess::RestoreActors(outcome, {});
					if (outcome.actors || !outcome.due.empty())
						SetReport(outcome.Describe("Finished a restore an earlier session left"));
				});
			}
		}

		void OnRevert(SKSE::SerializationInterface*)
		{
			Outcome outcome;
			RestorerAccess::RestoreBases(outcome);
			RestorerAccess::Ledger().Clear();
			RestorerAccess::Publish();
			GetCrowd().ForgetWorld();
		}
	}

	void RestoreEverything()
	{
		if (auto* task = SKSE::GetTaskInterface())
			task->AddTask([] { RestoreEverythingNow(); });
	}

	std::string RestoreReport()
	{
		const std::scoped_lock lock(reportMutex);
		return report;
	}

	std::size_t ActiveChanges()
	{
		return activeChanges.load(std::memory_order_relaxed);
	}

	void InstallSaveCallbacks()
	{
		const auto* serialization = SKSE::GetSerializationInterface();
		if (!serialization)
			return;
		serialization->SetUniqueID(kSerializationId);
		serialization->SetSaveCallback(OnSave);
		serialization->SetLoadCallback(OnLoad);
		serialization->SetRevertCallback(OnRevert);
	}

	void WatchForDueRestores()
	{
		static LoadedSink sink;
		if (auto* events = RE::ScriptEventSourceHolder::GetSingleton())
			events->AddEventSink<RE::TESObjectLoadedEvent>(&sink);
	}

	void BeforeSave()
	{
		GetCrowd().KeepOutOfSave();
		if (ActiveChanges() == 0)
			return;
		std::set<RE::FormID> crowd;
		for (const RE::ObjectRefHandle& handle : GetCrowd().Standing()) {
			if (const auto reference = handle.get())
				crowd.insert(reference->GetFormID());
		}
		Outcome outcome;
		RestorerAccess::RestoreActors(outcome, crowd);
		const auto bases = RestorerAccess::RestoreBases(outcome);
		if (!outcome.actors && !outcome.bases && outcome.due.empty())
			return;
		GetCrowd().StopIncludingPlayer();
		SetReport(outcome.Describe("Put back before the game was saved"));
		if (auto* task = SKSE::GetTaskInterface())
			task->AddTask([bases] { RestorerAccess::Redraw(bases); });
	}

	void BeforeLoad()
	{
		Outcome outcome;
		RestorerAccess::RestoreBases(outcome);
	}

	void Restorer::Publish()
	{
		activeChanges.store(ledger.Size(), std::memory_order_relaxed);
	}

	void Restorer::BeforeGearChange(RE::Actor& a_actor)
	{
		ledger.NoteActor(a_actor.GetFormID(), [&a_actor] { return ReadGear(a_actor).worn; });
		Publish();
	}

	void Restorer::NoteAdded(const RE::Actor& a_actor, const RE::TESBoundObject& a_object)
	{
		ledger.NoteAdded(a_actor.GetFormID(), a_object.GetFormID());
	}

	void Restorer::NotePutOn(const RE::Actor& a_actor, const RE::TESBoundObject& a_object)
	{
		ledger.NotePutOn(a_actor.GetFormID(), a_object.GetFormID());
	}

	bool Restorer::TakeAdded(const RE::Actor& a_actor, const RE::TESBoundObject& a_object)
	{
		return ledger.TakeAdded(a_actor.GetFormID(), a_object.GetFormID());
	}

	bool Restorer::RestoreGear(RE::Actor& a_actor)
	{
		const RE::FormID id = a_actor.GetFormID();
		const ActorRecord* found = ledger.FindActor(id);
		if (!found)
			return true;
		const ActorRecord record = *found;
		const RestorePlan plan = PlanActorRestore(record, ReadGear(a_actor));
		for (const WornItem& worn : plan.takeOff)
			TakeOff(a_actor, worn);
		for (const RE::FormID item : plan.remove) {
			if (auto* object = RE::TESForm::LookupByID<RE::TESBoundObject>(item); object && RemoveOne(a_actor, *object))
				(void)ledger.TakeAdded(id, item);
		}
		for (const WornItem& worn : plan.putOn)
			PutOn(a_actor, worn);
		const RestorePlan left = PlanActorRestore(*ledger.FindActor(id), ReadGear(a_actor));
		const bool done = left.OnlyCopiesDiffer();
		if (done)
			ledger.ForgetActor(id);
		else
			ledger.MarkDue(id);
		Publish();
		return done;
	}

	void Restorer::ForgetIfSettled(RE::Actor& a_actor)
	{
		const ActorRecord* record = ledger.FindActor(a_actor.GetFormID());
		if (record && PlanActorRestore(*record, ReadGear(a_actor)).Settled())
			ledger.ForgetActor(a_actor.GetFormID());
		Publish();
	}

	void Restorer::ForgetActor(RE::FormID a_actor)
	{
		ledger.ForgetActor(a_actor);
		Publish();
	}

	void Restorer::GiveHeadPart(RE::TESNPC& a_base, RE::BGSHeadPart& a_part)
	{
		ledger.NoteHeadParts(a_base.GetFormID(), HeadPartsOf(a_base), FaceInSave(a_base));
		a_base.ChangeHeadPart(&a_part);
		Publish();
	}

	bool Restorer::RestoreHeadParts(RE::TESNPC& a_base)
	{
		const BaseRecord* record = ledger.FindBase(a_base.GetFormID());
		if (!record || !record->headParts)
			return false;
		const std::vector<RE::FormID> own = *record->headParts;
		for (const RE::FormID part : own) {
			auto* form = part ? RE::TESForm::LookupByID<RE::BGSHeadPart>(part) : nullptr;
			if (form && !std::ranges::contains(HeadPartsOf(a_base), part))
				a_base.ChangeHeadPart(form);
		}
		// ChangeHeadPart only ever swaps or appends, so a base that had no hair keeps the part it was given unless the list is cut back.
		if (HeadPartsOf(a_base) != own && a_base.numHeadParts >= static_cast<std::int8_t>(own.size())) {
			for (std::size_t index = 0; index < own.size(); ++index)
				a_base.headParts[index] = own[index] ? RE::TESForm::LookupByID<RE::BGSHeadPart>(own[index]) : nullptr;
			a_base.numHeadParts = static_cast<std::int8_t>(own.size());
		}
		KeepFaceOutOfSave(a_base, ledger.ForgetHeadParts(a_base.GetFormID()));
		Publish();
		return true;
	}

	void Restorer::GiveHairColor(RE::TESNPC& a_base, RE::BGSColorForm& a_color)
	{
		const RE::BGSColorForm* own = a_base.headRelatedData ? a_base.headRelatedData->hairColor : nullptr;
		ledger.NoteHairColor(a_base.GetFormID(), own ? own->GetFormID() : 0, FaceInSave(a_base));
		a_base.SetHairColor(&a_color);
		Publish();
	}

	bool Restorer::RestoreHairColor(RE::TESNPC& a_base)
	{
		const BaseRecord* record = ledger.FindBase(a_base.GetFormID());
		if (!record || !record->hairColor)
			return false;
		if (auto* own = *record->hairColor ? RE::TESForm::LookupByID<RE::BGSColorForm>(*record->hairColor) : nullptr)
			a_base.SetHairColor(own);
		else if (a_base.headRelatedData)
			a_base.headRelatedData->hairColor = nullptr;
		KeepFaceOutOfSave(a_base, ledger.ForgetHairColor(a_base.GetFormID()));
		Publish();
		return true;
	}

	bool Restorer::HasGivenHairColor(RE::FormID a_base) const
	{
		const BaseRecord* record = ledger.FindBase(a_base);
		return record && record->hairColor;
	}

	bool Restorer::HasGivenItem(RE::FormID a_actor, RE::FormID a_item) const
	{
		const ActorRecord* record = ledger.FindActor(a_actor);
		return record && (record->added.contains(a_item) || record->putOn.contains(a_item));
	}

	bool Restorer::HasGivenHeadParts(RE::FormID a_base) const
	{
		const BaseRecord* record = ledger.FindBase(a_base);
		return record && record->headParts;
	}

	std::vector<RE::TESNPC*> Restorer::ChangedBases() const
	{
		std::vector<RE::TESNPC*> changed;
		for (const RE::FormID id : ledger.Bases()) {
			if (auto* base = RE::TESForm::LookupByID<RE::TESNPC>(id))
				changed.push_back(base);
		}
		return changed;
	}

	void Restorer::BeforeKill(RE::TESNPC& a_base)
	{
		const std::uint16_t* deaths = DeathCount(a_base);
		ledger.NoteDeaths(a_base.GetFormID(), deaths ? *deaths : 0);
		Publish();
	}

	json ActorState(RE::FormID a_actor)
	{
		auto* actor = RE::TESForm::LookupByID<RE::Actor>(a_actor);
		auto* base = actor ? actor->GetActorBase() : nullptr;
		if (!base)
			return { { "error", "no such character is in memory" } };
		std::vector<WornItem> gear = ReadGear(*actor).worn;
		std::ranges::sort(gear, {}, [](const WornItem& a_worn) { return std::pair(a_worn.item, a_worn.leftHand); });
		json worn = json::array();
		for (const WornItem& item : gear)
			worn.push_back({ { "item", item.item }, { "name", NameOf(item.item) }, { "leftHand", item.leftHand }, { "health", item.instance.health }, { "enchantment", item.instance.enchantment }, { "uniqueId", item.instance.uniqueId } });
		json counts = json::object();
		for (const auto& [object, count] : actor->GetInventoryCounts()) {
			if (object && count != 0)
				counts[std::format("{:08X}", object->GetFormID())] = count;
		}
		const auto* color = base->headRelatedData ? base->headRelatedData->hairColor : nullptr;
		const std::uint16_t* deaths = DeathCount(*base);
		return { { "name", NameOf(a_actor) }, { "base", base->GetFormID() }, { "counts", std::move(counts) }, { "worn", std::move(worn) }, { "headParts", HeadPartsOf(*base) },
			{ "hairColor", color ? color->GetFormID() : 0 }, { "faceInSave", FaceInSave(*base) }, { "deaths", deaths ? *deaths : 0 } };
	}

	Restorer& GetRestorer()
	{
		static Restorer restorer;
		return restorer;
	}
}
