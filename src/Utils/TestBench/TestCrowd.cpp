#include "TestCrowd.h"

#include "ActorGear.h"
#include "CrowdFilter.h"
#include "CrowdPool.h"
#include "Restore.h"
#include "TestCrowdLayout.h"

#include "Globals.h"
#include "Utils/ActorUtils.h"
#include "Utils/ArmorNames.h"
#include "Utils/MathUtils.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <format>
#include <mutex>
#include <numbers>
#include <optional>
#include <string>
#include <unordered_map>

namespace TestBench
{
	namespace
	{
		/** The women housecarls and followers, spawned when no characters are chosen. Rayya comes with Hearthfire, so she is left out when it is not loaded. */
		std::vector<RE::FormID> DefaultPool()
		{
			auto* handler = RE::TESDataHandler::GetSingleton();
			const auto* rayya = handler ? handler->LookupForm<RE::TESNPC>(kRayyaLocalId, kRayyaPlugin) : nullptr;
			return HousecarlPool(rayya ? rayya->GetFormID() : 0, CollectFemaleFollowers());
		}
		constexpr float kStandHeightOffset = 1.0f;
		constexpr const char* kResetIdle = "ResetRoot";      ///< The idle that returns a character to its neutral stance, which Stop plays before freezing it.
		constexpr std::uint32_t kNonPlayableFlag = 1u << 2;  ///< The record flag of an armor the player cannot wear.
		constexpr float kMaxTurnDegrees = 720.0f;            ///< Largest turn a test command may ask for.
		constexpr float kGroundProbeAbove = 200.0f;          ///< How far above the player's feet the ground ray starts, so a slope that rises ahead is still found.
		constexpr float kGroundProbeBelow = 1500.0f;         ///< How far below the player's feet it reaches, so a drop ahead is still found.
		constexpr int kGroundProbeAttempts = 4;              ///< Characters in a row the ground ray steps past before it gives up.
		constexpr float kGroundProbeSkip = 2.0f;             ///< How far under a character the ray restarts when it meets one.

		/** @brief The height of the ground under a point: the first collision a ray from above meets that is not a character. */
		std::optional<float> GroundHeightAt(RE::Actor& a_player, const RE::NiPoint3& a_around)
		{
			RE::NiPoint3 from{ a_around.x, a_around.y, a_around.z + kGroundProbeAbove };
			const float bottom = a_around.z - kGroundProbeBelow;
			for (int attempt = 0; attempt < kGroundProbeAttempts; ++attempt) {
				const auto hit = Util::FirstOccluder(a_player, from, RE::NiPoint3{ from.x, from.y, bottom });
				if (!hit)
					return std::nullopt;
				const float height = from.z - hit->distance;
				if (hit->reference == 0 || !RE::TESForm::LookupByID<RE::Actor>(hit->reference))
					return height;
				from.z = height - kGroundProbeSkip;
			}
			return std::nullopt;
		}

		/** @brief Plays an idle on a character; PlayIdle only animates while the character's AI runs, so it holds a do-nothing package to stay put. */
		bool PlayIdleOn(RE::Actor& a_actor, RE::TESIdleForm& a_idle)
		{
			a_actor.EnableAI(true);
			a_actor.InitiateDoNothingPackage();
			auto* process = a_actor.GetActorRuntimeData().currentProcess;
			return process && process->PlayIdle(&a_actor, &a_idle, nullptr);
		}

		void Equip(RE::Actor& a_actor, RE::TESBoundObject& a_object)
		{
			RE::ActorEquipManager::GetSingleton()->EquipObject(&a_actor, &a_object, nullptr, 1, nullptr, false, true, false, true);
		}

		void Unequip(RE::Actor& a_actor, RE::TESBoundObject& a_object)
		{
			RE::ActorEquipManager::GetSingleton()->UnequipObject(&a_actor, &a_object, nullptr, 1, nullptr, false, true, false, true);
		}

		/** @brief The playable armors that cover the body, by name, so cycling steps through them in a stable order. */
		const std::vector<RE::TESObjectARMO*>& BodyArmors()
		{
			static std::vector<RE::TESObjectARMO*> armors;
			static std::mutex mutex;
			const std::scoped_lock lock(mutex);
			if (!armors.empty())
				return armors;
			auto* handler = RE::TESDataHandler::GetSingleton();
			if (!handler)
				return armors;
			std::vector<RE::TESObjectARMO*> candidates;
			for (auto* armor : handler->GetFormArray<RE::TESObjectARMO>()) {
				if (!armor || armor->armorAddons.empty() || (armor->formFlags & kNonPlayableFlag) != 0 || !armor->HasPartOf(RE::BGSBipedObjectForm::BipedObjectSlot::kBody))
					continue;
				// An enchanted armor looks like the one it was made from.
				if (armor->formEnchanting != nullptr)
					continue;
				const char* name = armor->GetName();
				if (name && *name)
					candidates.push_back(armor);
			}
			std::sort(candidates.begin(), candidates.end(), [](const RE::TESObjectARMO* a_left, const RE::TESObjectARMO* a_right) {
				const int byName = std::strcmp(a_left->GetName(), a_right->GetName());
				return byName != 0 ? byName < 0 : a_left->GetFormID() < a_right->GetFormID();
			});
			// Armors built from the same addons draw the same, so the first of each is enough.
			std::vector<std::vector<RE::TESObjectARMA*>> seen;
			for (RE::TESObjectARMO* armor : candidates) {
				std::vector<RE::TESObjectARMA*> addons(armor->armorAddons.begin(), armor->armorAddons.end());
				std::sort(addons.begin(), addons.end());
				if (std::find(seen.begin(), seen.end(), addons) != seen.end())
					continue;
				seen.push_back(std::move(addons));
				armors.push_back(armor);
			}
			return armors;
		}

		bool IsCloak(const RE::TESObjectARMO& a_armor)
		{
			return std::any_of(a_armor.armorAddons.begin(), a_armor.armorAddons.end(), [](const RE::TESObjectARMA* a_addon) {
				if (!a_addon)
					return false;
				for (const auto& model : a_addon->bipedModels) {
					const char* path = model.GetModel();
					if (path && IsCloakModelPath(path))
						return true;
				}
				return false;
			});
		}

		/** @brief The cloaks and capes by name, so choosing steps through them in a stable order. */
		const std::vector<RE::TESObjectARMO*>& CloakArmors()
		{
			static std::vector<RE::TESObjectARMO*> cloaks;
			static std::mutex mutex;
			const std::scoped_lock lock(mutex);
			if (!cloaks.empty())
				return cloaks;
			auto* handler = RE::TESDataHandler::GetSingleton();
			if (!handler)
				return cloaks;
			std::vector<RE::TESObjectARMO*> candidates;
			for (auto* armor : handler->GetFormArray<RE::TESObjectARMO>()) {
				if (!armor || armor->armorAddons.empty() || armor->formEnchanting != nullptr || armor->HasPartOf(RE::BGSBipedObjectForm::BipedObjectSlot::kBody) || !IsCloak(*armor))
					continue;
				const char* name = armor->GetName();
				if (name && *name)
					candidates.push_back(armor);
			}
			std::sort(candidates.begin(), candidates.end(), [](const RE::TESObjectARMO* a_left, const RE::TESObjectARMO* a_right) {
				const int byName = std::strcmp(a_left->GetName(), a_right->GetName());
				return byName != 0 ? byName < 0 : a_left->GetFormID() < a_right->GetFormID();
			});
			std::vector<std::vector<RE::TESObjectARMA*>> seen;
			for (RE::TESObjectARMO* armor : candidates) {
				std::vector<RE::TESObjectARMA*> addons(armor->armorAddons.begin(), armor->armorAddons.end());
				std::sort(addons.begin(), addons.end());
				if (std::find(seen.begin(), seen.end(), addons) != seen.end())
					continue;
				seen.push_back(std::move(addons));
				cloaks.push_back(armor);
			}
			return cloaks;
		}
	}

	/** @brief Plays a character's idle again when its animation graph reports the idle ended, while the crowd is set to loop. */
	struct TestCrowd::IdleEndSink : RE::BSTEventSink<RE::BSAnimationGraphEvent>
	{
		explicit IdleEndSink(TestCrowd& a_owner) :
			owner(a_owner) {}

		RE::BSEventNotifyControl ProcessEvent(const RE::BSAnimationGraphEvent* a_event, RE::BSTEventSource<RE::BSAnimationGraphEvent>*) override
		{
			if (!a_event || !a_event->holder || !owner.loopAnimation.load(std::memory_order_relaxed))
				return RE::BSEventNotifyControl::kContinue;
			const char* tag = a_event->tag.c_str();
			if (!tag || !IsIdleEndEvent(tag))
				return RE::BSEventNotifyControl::kContinue;
			if (auto* task = SKSE::GetTaskInterface()) {
				task->AddTask([this, handle = a_event->holder->GetHandle()] {
					auto reference = handle.get();
					auto* actor = reference ? reference->As<RE::Actor>() : nullptr;
					const std::string name = owner.Animation();
					auto* idle = name == kResetIdle ? nullptr : IdleCache::Find(name);
					if (actor && idle && actor->Is3DLoaded() && owner.loopAnimation.load(std::memory_order_relaxed) && PlayIdleOn(*actor, *idle))
						logger::debug("[Test Crowd] test character {:08X} looped {}", actor->GetFormID(), name);
				});
			}
			return RE::BSEventNotifyControl::kContinue;
		}

		TestCrowd& owner;
	};

	TestCrowd::TestCrowd() :
		idleEndSink(std::make_unique<IdleEndSink>(*this)) {}

	TestCrowd::~TestCrowd() = default;

	void TestCrowd::WatchForIdleEnd(RE::Actor& a_actor)
	{
		if (watched.insert(a_actor.GetFormID()).second)
			a_actor.AddAnimationGraphEventSink(idleEndSink.get());
	}

	void TestCrowd::SetLoopAnimation(bool a_loop)
	{
		loopAnimation.store(a_loop, std::memory_order_relaxed);
	}

	void TestCrowd::Spawn(std::size_t a_count, std::vector<std::uint32_t> a_bases)
	{
		const std::size_t requested = std::clamp<std::size_t>(a_count, 1, kMaxTestCrowd);
		if (auto* task = SKSE::GetTaskInterface())
			task->AddTask([this, requested, bases = std::move(a_bases)] { SpawnNow(requested, bases); });
	}

	void TestCrowd::Clear()
	{
		if (auto* task = SKSE::GetTaskInterface())
			task->AddTask([this] { ClearNow(); });
	}

	std::string TestCrowd::Report() const
	{
		const std::scoped_lock lock(mutex);
		return report;
	}

	void TestCrowd::SetReport(std::string a_text)
	{
		const std::scoped_lock lock(mutex);
		report = std::move(a_text);
	}

	std::string TestCrowd::Animation() const
	{
		{
			const std::scoped_lock lock(mutex);
			if (!animation.empty())
				return animation;
		}
		const std::vector<IdleChoice> idles = IdleCache::Snapshot();
		std::vector<std::string> editorIds;
		editorIds.reserve(idles.size());
		for (const IdleChoice& idle : idles)
			editorIds.push_back(idle.editorId);
		const auto pick = PickDefaultIdle(editorIds);
		return pick ? idles[*pick].editorId : std::string{};
	}

	void TestCrowd::PlayAnimation(std::string a_editorId)
	{
		{
			const std::scoped_lock lock(mutex);
			animation = a_editorId;
		}
		if (auto* task = SKSE::GetTaskInterface())
			task->AddTask([this, editorId = std::move(a_editorId)] { PlayAnimationNow(editorId); });
	}

	void TestCrowd::PlayAnimationNow(const std::string& a_editorId)
	{
		const std::string name = a_editorId.empty() ? Animation() : a_editorId;
		RE::TESIdleForm* idle = IdleCache::Find(name);
		if (!idle) {
			SetReport(std::format("No idle animation named '{}' is loaded.", name));
			return;
		}
		const bool stopping = name == kResetIdle;
		std::size_t played = 0;
		for (const RE::ObjectRefHandle& handle : spawned) {
			auto reference = handle.get();
			auto* actor = reference ? reference->As<RE::Actor>() : nullptr;
			if (actor && actor->Is3DLoaded() && PlayIdleOn(*actor, *idle)) {
				WatchForIdleEnd(*actor);
				++played;
				if (stopping)
					actor->EnableAI(false);
			}
		}
		animated.store(!stopping && played > 0, std::memory_order_relaxed);
		SetReport(std::format("Played {} on {} of {} test characters.", name, played, spawned.size()));
	}

	std::vector<RE::ObjectRefHandle> TestCrowd::Standing() const
	{
		const std::scoped_lock lock(mutex);
		return spawned;
	}

	std::vector<TestCrowd::WornSummary> TestCrowd::Worn() const
	{
		std::vector<WornSummary> summaries;
		for (const RE::ObjectRefHandle& handle : Standing()) {
			auto reference = handle.get();
			auto* actor = reference ? reference->As<RE::Actor>() : nullptr;
			if (!actor)
				continue;
			WornSummary summary{ actor->GetFormID(), {}, {} };
			const auto inventory = actor->GetInventory([](RE::TESBoundObject& a_object) { return a_object.Is(RE::FormType::Armor, RE::FormType::Weapon); });
			for (const auto& [object, entry] : inventory) {
				if (!object || !entry.second || !entry.second->IsWorn())
					continue;
				const char* name = object->GetName();
				(KeptByHooks(*object) ? summary.kept : summary.worn).push_back(name && *name ? name : "unnamed");
			}
			summaries.push_back(std::move(summary));
		}
		return summaries;
	}

	void TestCrowd::Turn(int a_index, float a_degrees)
	{
		if (auto* task = SKSE::GetTaskInterface())
			task->AddTask([this, a_index, a_degrees] { TurnNow(a_index, a_degrees); });
	}

	void TestCrowd::TurnNow(int a_index, float a_degrees)
	{
		auto* player = globals::game::player;
		if (!player)
			return;
		const float heading = player->GetAngleZ() + std::numbers::pi_v<float> + Util::ClampFinite(a_degrees, -kMaxTurnDegrees, kMaxTurnDegrees, 0.0f) * (std::numbers::pi_v<float> / 180.0f);
		std::size_t turned = 0;
		for (std::size_t index = 0; index < spawned.size(); ++index) {
			if (a_index >= 0 && static_cast<std::size_t>(a_index) != index)
				continue;
			auto reference = spawned[index].get();
			auto* actor = reference ? reference->As<RE::Actor>() : nullptr;
			if (!actor || !actor->Is3DLoaded())
				continue;
			actor->data.angle.z = heading;
			actor->Update3DPosition(true);
			++turned;
		}
		SetReport(std::format("Turned {} characters to {} degrees from facing the player.", turned, a_degrees));
	}

	std::vector<RE::FormID> TestCrowd::DefaultBases()
	{
		return DefaultPool();
	}

	std::vector<TestCrowd::LifeSummary> TestCrowd::Lives() const
	{
		std::vector<LifeSummary> lives;
		for (const RE::ObjectRefHandle& handle : Standing()) {
			const auto reference = handle.get();
			auto* actor = reference ? reference->As<RE::Actor>() : nullptr;
			if (!actor)
				continue;
			lives.push_back({ actor->GetFormID(), actor->GetDisplayFullName(), actor->IsDead(), actor->IsEssential() || actor->IsProtected(), actor->AsActorState() && actor->AsActorState()->IsBleedingOut() });
		}
		return lives;
	}

	std::vector<RE::FormID> TestCrowd::Bases() const
	{
		return crowdBases.empty() ? DefaultPool() : crowdBases;
	}

	void TestCrowd::AddHooks(CrowdHooks* a_hooks)
	{
		if (a_hooks && std::find(hooks.begin(), hooks.end(), a_hooks) == hooks.end())
			hooks.push_back(a_hooks);
	}

	void TestCrowd::Refresh()
	{
		if (auto* task = SKSE::GetTaskInterface())
			task->AddTask([this] { SetReport(std::format("Refreshed {} characters.", RefreshNow())); });
	}

	std::size_t TestCrowd::RefreshNow()
	{
		std::size_t refreshed = 0;
		for (const RE::ObjectRefHandle& handle : spawned) {
			auto reference = handle.get();
			auto* actor = reference ? reference->As<RE::Actor>() : nullptr;
			if (!actor || !actor->Is3DLoaded())
				continue;
			actor->DoReset3D(true);
			for (CrowdHooks* hook : hooks)
				hook->AfterRefresh(*actor);
			++refreshed;
		}
		return refreshed;
	}

	void TestCrowd::SetStripped(bool a_stripped)
	{
		if (auto* task = SKSE::GetTaskInterface())
			task->AddTask([this, a_stripped] { SetStrippedNow(a_stripped); });
	}

	void TestCrowd::CycleArmor(int a_step)
	{
		if (auto* task = SKSE::GetTaskInterface())
			task->AddTask([this, a_step] { CycleArmorNow(a_step); });
	}

	bool TestCrowd::KeptByHooks(const RE::TESBoundObject& a_object) const
	{
		return std::any_of(hooks.begin(), hooks.end(), [&](const CrowdHooks* a_hook) { return a_hook->KeepWhenStripped(a_object); });
	}

	void TestCrowd::StripActor(RE::Actor& a_actor)
	{
		GetRestorer().BeforeGearChange(a_actor);
		Outfit& outfit = outfits[a_actor.GetFormID()];
		for (const WornItem& worn : ReadGear(a_actor).worn) {
			const auto* object = RE::TESForm::LookupByID<RE::TESBoundObject>(worn.item);
			if (!object || !object->Is(RE::FormType::Armor, RE::FormType::Weapon) || object == cloak || KeptByHooks(*object))
				continue;
			if (std::ranges::find(outfit.taken, worn) == outfit.taken.end())
				outfit.taken.push_back(worn);
			TakeOff(a_actor, worn);
		}
	}

	void TestCrowd::Give(RE::Actor& a_actor, RE::TESBoundObject& a_object)
	{
		GetRestorer().BeforeGearChange(a_actor);
		const auto owned = a_actor.GetInventoryCounts([&a_object](RE::TESBoundObject& a_candidate) { return &a_candidate == &a_object; });
		if (const auto found = owned.find(&a_object); found == owned.end() || found->second <= 0) {
			a_actor.AddObjectToContainer(&a_object, nullptr, 1, nullptr);
			GetRestorer().NoteAdded(a_actor, a_object);
		}
		GetRestorer().NotePutOn(a_actor, a_object);
		Equip(a_actor, a_object);
	}

	void TestCrowd::TakeBack(RE::Actor& a_actor, RE::TESBoundObject& a_object)
	{
		GetRestorer().BeforeGearChange(a_actor);
		Unequip(a_actor, a_object);
		if (GetRestorer().TakeAdded(a_actor, a_object))
			(void)RemoveOne(a_actor, a_object);
	}

	void TestCrowd::RestoreActor(RE::Actor& a_actor)
	{
		const auto found = outfits.find(a_actor.GetFormID());
		if (found == outfits.end())
			return;
		if (found->second.cycled)
			TakeBack(a_actor, *found->second.cycled);
		for (const WornItem& worn : found->second.taken)
			PutOn(a_actor, worn);
		outfits.erase(found);
		GetRestorer().ForgetIfSettled(a_actor);
	}

	std::vector<RE::Actor*> TestCrowd::OutfitTargets()
	{
		std::vector<RE::Actor*> targets;
		for (const RE::ObjectRefHandle& handle : spawned) {
			auto reference = handle.get();
			auto* actor = reference ? reference->As<RE::Actor>() : nullptr;
			if (actor && actor->Is3DLoaded())
				targets.push_back(actor);
		}
		auto* player = globals::game::player;
		if (includePlayer.load(std::memory_order_relaxed) && player && player->Is3DLoaded())
			targets.push_back(player);
		return targets;
	}

	void TestCrowd::SetIncludePlayer(bool a_include)
	{
		if (auto* task = SKSE::GetTaskInterface())
			task->AddTask([this, a_include] { SetIncludePlayerNow(a_include); });
	}

	void TestCrowd::SetIncludePlayerNow(bool a_include)
	{
		auto* player = globals::game::player;
		if (!player || !player->Is3DLoaded()) {
			SetReport("Load a save first: there is no player to dress.");
			return;
		}
		includePlayer.store(a_include, std::memory_order_relaxed);
		if (a_include) {
			GetRestorer().BeforeGearChange(*player);
			const int worn = armorIndex.load(std::memory_order_relaxed);
			if (worn >= 0)
				DressArmorNow(static_cast<std::size_t>(worn));
			else if (stripped.load(std::memory_order_relaxed))
				StripActor(*player);
			DressCloak(*player);
			SetReport("The outfit controls now act on the player too.");
			return;
		}
		GetRestorer().RestoreGear(*player);
		RunRestoreHooks(*player);
		SetReport("The outfit controls leave the player alone again; what they added is removed and the player's own outfit is back on.");
	}

	void TestCrowd::SetStrippedNow(bool a_stripped)
	{
		stripped.store(a_stripped, std::memory_order_relaxed);
		armorIndex.store(-1, std::memory_order_relaxed);
		for (RE::Actor* actor : OutfitTargets()) {
			if (a_stripped)
				StripActor(*actor);
			else
				RestoreActor(*actor);
		}
		SetReport(a_stripped ? "Took armor and weapons off the test characters." : "Put the test characters' outfits back.");
	}

	const std::vector<std::string>& TestCrowd::ArmorNames()
	{
		static std::vector<std::string> names;
		static std::mutex mutex;
		const std::vector<RE::TESObjectARMO*>& armors = BodyArmors();
		const std::scoped_lock lock(mutex);
		if (names.size() != armors.size()) {
			names.clear();
			names = Util::ItemNamesOf(armors);
		}
		return names;
	}

	std::vector<RE::TESObjectARMO*> TestCrowd::ArmorForms()
	{
		return BodyArmors();
	}

	std::vector<RE::TESObjectARMO*> TestCrowd::CloakForms()
	{
		return CloakArmors();
	}

	const std::vector<std::string>& TestCrowd::CloakNames()
	{
		static std::vector<std::string> names;
		static std::mutex mutex;
		const std::vector<RE::TESObjectARMO*>& cloaks = CloakArmors();
		const std::scoped_lock lock(mutex);
		if (names.size() != cloaks.size()) {
			names.clear();
			names = Util::ItemNamesOf(cloaks);
		}
		return names;
	}

	void TestCrowd::SelectCloak(int a_index)
	{
		if (auto* task = SKSE::GetTaskInterface())
			task->AddTask([this, a_index] { SelectCloakNow(a_index); });
	}

	void TestCrowd::DressCloak(RE::Actor& a_actor)
	{
		if (!cloak)
			return;
		Give(a_actor, *cloak);
	}

	void TestCrowd::SelectCloakNow(int a_index)
	{
		const std::vector<RE::TESObjectARMO*>& cloaks = CloakArmors();
		RE::TESObjectARMO* chosen = a_index >= 0 && static_cast<std::size_t>(a_index) < cloaks.size() ? cloaks[static_cast<std::size_t>(a_index)] : nullptr;
		RE::TESObjectARMO* previous = cloak;
		cloak = chosen;
		cloakIndex.store(chosen ? a_index : -1, std::memory_order_relaxed);
		for (RE::Actor* actor : OutfitTargets()) {
			if (previous && previous != chosen)
				TakeBack(*actor, *previous);
			DressCloak(*actor);
		}
		SetReport(chosen ? std::format("Test characters wear the cloak {} ({} of {}).", chosen->GetName(), a_index + 1, cloaks.size()) : (cloaks.empty() ? "No cloak or cape is loaded." : "Took the cloak off the test characters."));
	}

	void TestCrowd::SelectArmor(std::size_t a_index)
	{
		if (auto* task = SKSE::GetTaskInterface())
			task->AddTask([this, a_index] { DressArmorNow(a_index); });
	}

	void TestCrowd::CycleArmorNow(int a_step)
	{
		const auto size = static_cast<int>(BodyArmors().size());
		if (size == 0) {
			SetReport("No playable body armor is loaded to cycle through.");
			return;
		}
		const int worn = armorIndex.load(std::memory_order_relaxed);
		const int from = worn >= 0 ? worn : (a_step > 0 ? -1 : 0);
		DressArmorNow(static_cast<std::size_t>(((from + a_step % size) % size + size) % size));
	}

	bool TestCrowd::DressArmorOn(RE::Actor& a_actor, std::size_t a_index)
	{
		const std::vector<RE::TESObjectARMO*>& armors = BodyArmors();
		if (a_index >= armors.size())
			return false;
		RE::TESObjectARMO* armor = armors[a_index];
		if (const Outfit& outfit = outfits[a_actor.GetFormID()]; outfit.cycled)
			TakeBack(a_actor, *outfit.cycled);
		StripActor(a_actor);
		Give(a_actor, *armor);
		outfits[a_actor.GetFormID()].cycled = armor;
		return true;
	}

	void TestCrowd::TakeOffCloaks(RE::Actor& a_actor)
	{
		const std::vector<RE::TESObjectARMO*>& cloaks = CloakArmors();
		const auto worn = a_actor.GetInventory([&cloaks](RE::TESBoundObject& a_object) {
			const auto* armor = a_object.As<RE::TESObjectARMO>();
			return armor && std::ranges::find(cloaks, armor) != cloaks.end();
		});
		for (const auto& [object, entry] : worn) {
			if (object && entry.second && entry.second->IsWorn())
				TakeBack(a_actor, *object);
		}
		GetRestorer().ForgetIfSettled(a_actor);
	}

	bool TestCrowd::DressCloakOn(RE::Actor& a_actor, std::size_t a_index)
	{
		const std::vector<RE::TESObjectARMO*>& cloaks = CloakArmors();
		if (a_index >= cloaks.size())
			return false;
		TakeOffCloaks(a_actor);
		Give(a_actor, *cloaks[a_index]);
		return true;
	}

	void TestCrowd::DressArmorNow(std::size_t a_index)
	{
		const std::vector<RE::TESObjectARMO*>& armors = BodyArmors();
		if (a_index >= armors.size()) {
			SetReport("No playable body armor is loaded to cycle through.");
			return;
		}
		armorIndex.store(static_cast<int>(a_index), std::memory_order_relaxed);
		RE::TESObjectARMO* armor = armors[a_index];
		for (RE::Actor* actor : OutfitTargets())
			DressArmorOn(*actor, a_index);
		SetReport(std::format("Test characters wear {} ({} of {}).", armor->GetName(), a_index + 1, armors.size()));
	}

	static bool InConversation()
	{
		auto* ui = RE::UI::GetSingleton();
		return ui && ui->IsMenuOpen(RE::DialogueMenu::MENU_NAME);
	}

	void TestCrowd::DisableBatchNow()
	{
		// A few a frame: disabling many at once has the engine's deferred release queue destroy their BipedAnims together.
		constexpr std::size_t kBatch = 4;
		const std::size_t batchSize = std::min(kBatch, pendingDisable.size());
		for (std::size_t index = 0; index < batchSize; ++index) {
			// Disabling is enough: marking an actor deleted while the engine's job threads still update it is unsafe.
			if (auto reference = pendingDisable[index].get()) {
				if (auto* actor = reference->As<RE::Actor>())
					actor->EnableAI(true);
				reference->Disable();
			}
		}
		pendingDisable.erase(pendingDisable.begin(), pendingDisable.begin() + static_cast<std::ptrdiff_t>(batchSize));
		if (!pendingDisable.empty()) {
			if (auto* task = SKSE::GetTaskInterface())
				task->AddTask([this] { DisableBatchNow(); });
			return;
		}
		SetReport(std::format("Removed {} test characters.", clearTotal));
	}

	void TestCrowd::FinishDisableNow()
	{
		while (!pendingDisable.empty())
			DisableBatchNow();
	}

	void TestCrowd::ClearNow()
	{
		if (InConversation()) {
			SetReport("End the conversation first; the game crashes when someone in one is removed.");
			return;
		}
		FinishDisableNow();
		const std::size_t removed = spawned.size();
		clearTotal = removed;
		placed = false;
		pendingDisable = spawned;
		for (const RE::ObjectRefHandle& handle : spawned) {
			if (auto reference = handle.get()) {
				if (auto* actor = reference->As<RE::Actor>())
					actor->RemoveAnimationGraphEventSink(idleEndSink.get());
				GetRestorer().ForgetActor(reference->GetFormID());
			}
		}
		watched.clear();
		{
			const std::scoped_lock lock(mutex);
			spawned.clear();
		}
		outfits.clear();
		armorIndex.store(-1, std::memory_order_relaxed);
		count.store(0, std::memory_order_relaxed);
		SetReport(std::format("Removing {} test characters.", removed));
		DisableBatchNow();
	}

	bool TestCrowd::MakeRoom()
	{
		if (!spawned.empty())
			ClearNow();
		return pendingDisable.empty();
	}

	void TestCrowd::KeepOutOfSave()
	{
		// The reference's own SetDelete, not the actor's, takes it off the save's list, and kTemporary keeps the undelete from
		// listing it again; the flag must come off afterwards, or destroying the actor leaves a dangling form table entry.
		using SetDelete = void(RE::TESObjectREFR*, bool);
		constexpr std::size_t kSetDeleteIndex = 0x23;
		constexpr std::uint32_t kPersistent = 1 << 10;
		static const REL::Relocation<std::uintptr_t> table{ RE::TESObjectREFR::VTABLE[0] };
		auto* setDelete = reinterpret_cast<SetDelete**>(table.address())[kSetDeleteIndex];
		std::erase_if(made, [](const RE::ObjectRefHandle& a_handle) { return !a_handle.get(); });
		for (const RE::ObjectRefHandle& handle : made) {
			const auto reference = handle.get();
			// Killing an actor makes it persistent, and SetDelete leaves persistent references listed.
			const std::uint32_t persistent = reference->formFlags & kPersistent;
			reference->formFlags &= ~kPersistent;
			setDelete(reference.get(), true);
			reference->formFlags |= RE::TESForm::RecordFlags::kTemporary;
			setDelete(reference.get(), false);
			reference->formFlags |= persistent;
		}
		if (made.empty())
			return;
		logger::info("[Test Crowd] Kept {} test characters out of the save", made.size());
		if (auto* task = SKSE::GetTaskInterface()) {
			task->AddTask([kept = made] {
				for (const RE::ObjectRefHandle& handle : kept) {
					const auto reference = handle.get();
					if (!reference)
						continue;
					reference->formFlags &= ~static_cast<std::uint32_t>(RE::TESForm::RecordFlags::kTemporary);
					// Listed again, because loading a save in the same session only destroys the created references on the list.
					reference->AddChange(1);
				}
			});
		}
	}

	std::vector<RE::FormID> TestCrowd::Place(const std::vector<Placement>& a_characters, const std::string& a_idle, bool a_loop)
	{
		auto* player = globals::game::player;
		if (!player || !player->Is3DLoaded()) {
			SetReport("Load a save first: there is no player in the world to place characters beside.");
			return std::vector<RE::FormID>(a_characters.size(), 0);
		}
		{
			const std::scoped_lock lock(mutex);
			if (!a_idle.empty())
				animation = a_idle;
		}
		loopAnimation.store(a_loop, std::memory_order_relaxed);
		RE::TESIdleForm* const idle = a_idle.empty() ? nullptr : IdleCache::Find(a_idle);
		animated.store(idle != nullptr, std::memory_order_relaxed);
		armorIndex.store(-1, std::memory_order_relaxed);
		cloakIndex.store(-1, std::memory_order_relaxed);
		cloak = nullptr;
		outfits.clear();
		crowdBases.clear();

		std::vector<RE::NiPointer<RE::TESObjectREFR>> earlier;
		for (const RE::ObjectRefHandle& handle : spawned) {
			if (auto reference = handle.get())
				earlier.push_back(std::move(reference));
		}
		std::vector<RE::ObjectRefHandle> standing;
		std::vector<RE::FormID> actors;
		for (const Placement& character : a_characters) {
			const auto match = std::ranges::find_if(earlier, [&character](const auto& a_reference) {
				const auto* actor = a_reference->template As<RE::Actor>();
				return actor && actor->GetActorBase() == character.base && actor->Is3DLoaded() && !actor->IsDead() && !actor->IsDisabled();
			});
			RE::NiPointer<RE::TESObjectREFR> reference;
			const bool again = match != earlier.end();
			if (again) {
				reference = *match;
				earlier.erase(match);
			} else {
				reference = player->PlaceObjectAtMe(character.base, false);
			}
			auto* actor = reference ? reference->As<RE::Actor>() : nullptr;
			actors.push_back(actor ? actor->GetFormID() : 0);
			if (!actor)
				continue;
			if (again) {
				GetRestorer().ForgetActor(actor->GetFormID());
				for (CrowdHooks* hook : hooks)
					hook->Restore(*actor);
			} else {
				made.push_back(actor->GetHandle());
			}
			// It keeps nothing of its own, so its AI has no outfit to change back into.
			for (const auto& [object, amount] : actor->GetInventoryCounts()) {
				if (object && amount > 0)
					actor->RemoveItem(object, amount, RE::ITEM_REMOVE_REASON::kRemove, nullptr, nullptr);
			}
			if (again)
				actor->DoReset3D(true);
			for (const WornItem& item : character.gear) {
				if (auto* object = RE::TESForm::LookupByID<RE::TESBoundObject>(item.item)) {
					actor->AddObjectToContainer(object, nullptr, 1, nullptr);
					PutOn(*actor, item);
				}
			}
			const std::optional<float> ground = character.toGround ? GroundHeightAt(*player, character.position) : std::nullopt;
			actor->SetPosition(RE::NiPoint3{ character.position.x, character.position.y, ground ? *ground + kStandHeightOffset : character.position.z }, true);
			actor->data.angle.z = character.heading;
			actor->Update3DPosition(true);
			if (idle && PlayIdleOn(*actor, *idle))
				WatchForIdleEnd(*actor);
			else if (!idle)
				actor->EnableAI(false);
			for (CrowdHooks* hook : hooks)
				hook->AfterGear(*actor);
			standing.push_back(actor->GetHandle());
			if (std::ranges::find(crowdBases, character.base->GetFormID()) == crowdBases.end())
				crowdBases.push_back(character.base->GetFormID());
		}
		for (const auto& reference : earlier) {
			GetRestorer().ForgetActor(reference->GetFormID());
			pendingDisable.push_back(reference->GetHandle());
		}
		{
			const std::scoped_lock lock(mutex);
			spawned = std::move(standing);
		}
		placed = true;
		count.store(spawned.size(), std::memory_order_relaxed);
		clearTotal = pendingDisable.size();
		if (!pendingDisable.empty())
			DisableBatchNow();
		return actors;
	}

	void TestCrowd::ForgetChoices()
	{
		includePlayer.store(false, std::memory_order_relaxed);
		stripped.store(false, std::memory_order_relaxed);
		armorIndex.store(-1, std::memory_order_relaxed);
		cloakIndex.store(-1, std::memory_order_relaxed);
		cloak = nullptr;
		outfits.clear();
		for (CrowdHooks* hook : hooks)
			hook->Forget();
	}

	void TestCrowd::RemoveForRestore()
	{
		ClearNow();
		ForgetChoices();
	}

	void TestCrowd::RunRestoreHooks(RE::Actor& a_actor)
	{
		outfits.erase(a_actor.GetFormID());
		for (CrowdHooks* hook : hooks)
			hook->Restore(a_actor);
	}

	void TestCrowd::ForgetWorld()
	{
		{
			const std::scoped_lock lock(mutex);
			spawned.clear();
		}
		count.store(0, std::memory_order_relaxed);
		watched.clear();
		pendingDisable.clear();
		made.clear();
		placed = false;
		ForgetChoices();
		for (CrowdHooks* hook : hooks)
			hook->ForgetWorld();
	}

	void TestCrowd::SpawnNow(std::size_t a_count, const std::vector<std::uint32_t>& a_bases)
	{
		if (InConversation()) {
			SetReport("End the conversation first; the game crashes when someone in one is replaced.");
			return;
		}
		if (placed)
			ClearNow();
		placed = false;
		FinishDisableNow();
		auto* player = globals::game::player;
		if (!player || !player->Is3DLoaded()) {
			SetReport("Load a save first: there is no player in the world to spawn beside.");
			return;
		}
		const std::vector<std::uint32_t> pool = a_bases.empty() ? DefaultPool() : a_bases;
		std::vector<RE::TESNPC*> baseForSlot;
		for (std::size_t index = 0; index < a_count; ++index) {
			const std::uint32_t baseId = BaseForSlot(index, pool, kSkyrimHousecarlBases.front());
			auto* npc = RE::TESForm::LookupByID<RE::TESNPC>(baseId);
			if (!npc) {
				SetReport(std::format("{:08X} is not a character base, so nobody was spawned.", baseId));
				return;
			}
			baseForSlot.push_back(npc);
		}
		crowdBases.clear();
		for (RE::TESNPC* npc : baseForSlot) {
			if (std::find(crowdBases.begin(), crowdBases.end(), npc->GetFormID()) == crowdBases.end())
				crowdBases.push_back(npc->GetFormID());
		}

		RE::TESIdleForm* const idle = animateOnSpawn.load(std::memory_order_relaxed) ? IdleCache::Find(Animation()) : nullptr;
		animated.store(idle != nullptr, std::memory_order_relaxed);
		for (CrowdHooks* hook : hooks)
			hook->BeforeSpawn(a_count);

		const float heading = player->GetAngleZ();
		const RE::NiPoint3 origin = player->GetPosition();
		const float forwardX = std::sin(heading);
		const float forwardY = std::cos(heading);
		const float rightX = forwardY;
		const float rightY = -forwardX;

		// Characters from an earlier spawn stand again in their new slots with their new looks; only the ones beyond the new
		// count are disabled, because recreating actors while the engine's job threads update them is unsafe.
		std::vector<RE::ObjectRefHandle> standing;
		for (std::size_t index = 0; index < a_count; ++index) {
			RE::NiPointer<RE::TESObjectREFR> reference;
			if (index < spawned.size())
				reference = spawned[index].get();
			auto* actor = reference ? reference->As<RE::Actor>() : nullptr;
			if (actor && actor->GetActorBase() != baseForSlot[index]) {
				GetRestorer().ForgetActor(actor->GetFormID());
				actor->Disable();
				actor = nullptr;
			}
			if (!actor || !actor->Is3DLoaded() || actor->IsDisabled()) {
				reference = player->PlaceObjectAtMe(baseForSlot[index], false);
				actor = reference ? reference->As<RE::Actor>() : nullptr;
				if (actor)
					made.push_back(actor->GetHandle());
			}
			if (!actor)
				continue;
			for (CrowdHooks* hook : hooks)
				hook->Dress(*actor, index);
			if (stripped.load(std::memory_order_relaxed))
				StripActor(*actor);
			DressCloak(*actor);
			const TestCrowdSlot slot = TestCrowdSlotFor(index);
			const RE::NiPoint3 spot{ origin.x + forwardX * slot.forward + rightX * slot.right, origin.y + forwardY * slot.forward + rightY * slot.right, origin.z };
			const std::optional<float> ground = GroundHeightAt(*player, spot);
			actor->SetPosition(RE::NiPoint3{ spot.x, spot.y, (ground ? *ground : spot.z) + kStandHeightOffset }, true);
			actor->data.angle.z = heading + std::numbers::pi_v<float>;
			actor->Update3DPosition(true);
			if (idle && PlayIdleOn(*actor, *idle))
				WatchForIdleEnd(*actor);
			else if (!idle)
				actor->EnableAI(false);
			standing.push_back(actor->GetHandle());
		}
		for (std::size_t index = a_count; index < spawned.size(); ++index) {
			if (auto reference = spawned[index].get()) {
				GetRestorer().ForgetActor(reference->GetFormID());
				reference->Disable();
			}
		}
		{
			const std::scoped_lock lock(mutex);
			spawned = std::move(standing);
		}
		count.store(spawned.size(), std::memory_order_relaxed);
		std::string description = std::format("Spawned {} test characters.", spawned.size());
		for (const CrowdHooks* hook : hooks) {
			if (const std::string extra = hook->DescribeSpawn(); !extra.empty())
				description += " " + extra;
		}
		SetReport(std::move(description));
	}

	TestCrowd& GetCrowd()
	{
		static TestCrowd crowd;
		return crowd;
	}
}
