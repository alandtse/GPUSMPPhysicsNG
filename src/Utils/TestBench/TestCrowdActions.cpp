// Devbench commands and queries that spawn, dress, turn and animate test characters in front of the player.
// The crowd is feature-neutral; features add their own touches through TestBench::CrowdHooks.

#include "Utils/TestBench/TestCrowdActions.h"

#include "Utils/DevBenchUx.h"
#include "Utils/StringUtils.h"
#include "Utils/TestBench/CrowdPool.h"
#include "Utils/TestBench/IdleCache.h"
#include "Utils/TestBench/ItemRows.h"
#include "Utils/TestBench/Restore.h"
#include "Utils/TestBench/TestCrowd.h"
#include "Utils/TestBench/TestCrowdLayout.h"
#include "smp/CrowdWearCall.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <random>
#include <string>

using json = nlohmann::json;

namespace
{
	json TestCrowdJson(const TestBench::TestCrowd& a_crowd)
	{
		json result;
		result["count"] = a_crowd.Count();
		result["report"] = a_crowd.Report();
		return result;
	}
}

void TestBench::RegisterUxActions()
{
	TOOL_COMMAND(kOwnerName, "spawnTestCrowd", "Spawn characters in rows ahead of the player, standing still and dressed by whatever features hook into the crowd (GPU SMP Physics gives each a wig), reusing the characters of an earlier spawn. Args: count (number, 1 to 60, default 10), bases (optional array of NPC base form IDs, as numbers or 0x strings, taken in turn so the crowd mixes characters; default one generic female character; a character left from an earlier spawn is reused only when its base matches), anyAdultWoman (bool, default false; picks from every named female NPC of a humanoid race the game loaded that is friendly or neutral to the player (never a bandit or other enemy) instead of bases), randomOrder (bool, default false; shuffles the picks), excludeChildren and excludeElderly (bool; leave out child races and elderly races, default true with anyAdultWoman and false otherwise), excludeUnkillable (bool, default false; leaves out essential and protected characters, which survive decapitateTestCrowd, and picks from the default characters when no bases are given). The pick and what the filter left out are logged as [Test Crowd] Character pool. Read what happened with testCrowdReport.",
		[](const json& a_args) {
			TestBench::SpawnChoice choice;
			choice.count = static_cast<std::size_t>(std::clamp(a_args.value("count", static_cast<int>(TestBench::kDefaultTestCrowd)), 1, static_cast<int>(TestBench::kMaxTestCrowd)));
			choice.anyAdultWoman = a_args.value("anyAdultWoman", false);
			choice.randomOrder = a_args.value("randomOrder", false);
			choice.seed = std::random_device{}();
			choice.filter.excludeChildren = a_args.value("excludeChildren", choice.anyAdultWoman);
			choice.filter.excludeElderly = a_args.value("excludeElderly", choice.anyAdultWoman);
			choice.filter.excludeUnkillable = a_args.value("excludeUnkillable", false);
			if (a_args.contains("bases") && a_args["bases"].is_array()) {
				for (const json& base : a_args["bases"]) {
					if (base.is_number_unsigned())
						choice.candidates.push_back(base.get<std::uint32_t>());
					else if (base.is_string()) {
						try {
							choice.candidates.push_back(static_cast<std::uint32_t>(std::stoul(base.get<std::string>(), nullptr, 0)));
						} catch (const std::exception&) {
							continue;
						}
					}
				}
			}
			if (!choice.anyAdultWoman && choice.candidates.empty() && !choice.filter.excludeUnkillable)
				TestBench::GetCrowd().Spawn(choice.count, {});
			else
				TestBench::SpawnCrowd(std::move(choice));
		});
	TOOL_COMMAND(kOwnerName, "refreshTestCrowd", "Rebuild the 3D of every test character standing now, then let the feature hooks redo what a rebuild undoes (GPU SMP Physics hides baked hair under wigs again); use it after changing a base record, for example its hair colour. Read the outcome from testCrowdReport.",
		[](const json&) { TestBench::GetCrowd().Refresh(); });
	TOOL_COMMAND(kOwnerName, "turnTestCrowd", "Turn test characters to face the player rotated by some degrees, so a camera that stays put shows them from the front (0), the side (90 or 270) or the back (180). Args: index (number, which character in spawn order, default all), degrees (number, default 0). Read the outcome from testCrowdReport.",
		[](const json& a_args) { TestBench::GetCrowd().Turn(a_args.value("index", -1), a_args.value("degrees", 0.0f)); });
	TOOL_COMMAND(kOwnerName, SmpPhysics::CrowdWearCommands::kStrip, "Take armor and weapons off the test characters standing now, except what a feature hook keeps (wigs, for GPU SMP Physics), so armor can be compared against bare bodies; later spawns start stripped while it is on. Args: enabled (bool, default true; false puts their outfits back).",
		[](const json& a_args) { TestBench::GetCrowd().SetStripped(a_args.value("enabled", true)); });
	TOOL_COMMAND(kOwnerName, "decapitateTestCrowd", "Kill and behead the test characters standing now with the game's own decapitation, to check what a feature does with a severed head. Args: index (number, which character, default -1 for all). Read the outcome from testCrowdReport.",
		[](const json& a_args) {
			const int index = a_args.value("index", -1);
			if (auto* task = SKSE::GetTaskInterface()) {
				task->AddTask([index] {
					int beheaded = 0;
					int died = 0;
					const auto standing = TestBench::GetCrowd().Standing();
					for (std::size_t slot = 0; slot < standing.size(); ++slot) {
						if (index >= 0 && static_cast<std::size_t>(index) != slot)
							continue;
						const auto reference = standing[slot].get();
						auto* actor = reference ? reference->As<RE::Actor>() : nullptr;
						if (!actor || !actor->Is3DLoaded())
							continue;
						actor->EnableAI(true);
						if (auto* base = actor->GetActorBase())
							TestBench::GetRestorer().BeforeKill(*base);
						actor->KillImpl(nullptr, 0.0f, true, true);
						const bool done = actor->Decapitate();
						logger::info("[Test Crowd] {} ({:08X}) killed, beheaded: {}", actor->GetDisplayFullName(), actor->GetFormID(), done);
						beheaded += done ? 1 : 0;
						died += actor->IsDead() ? 1 : 0;
					}
					TestBench::GetCrowd().SetReport(std::format("Beheaded {} of {} test characters; {} died.", beheaded, standing.size(), died));
				});
			}
		});
	TOOL_COMMAND(kOwnerName, "setTestCrowdIncludePlayer", "Make stripTestCrowd, cycleTestCrowdArmor and setTestCrowdCloak act on the player as well as the spawned characters, so a worn outfit can be checked on the player's own body. Turning it on dresses the player in what the crowd wears now; off puts the player's own outfit back and takes the cloak off. Args: enabled (bool, default true).",
		[](const json& a_args) { TestBench::GetCrowd().SetIncludePlayer(a_args.value("enabled", true)); });
	TOOL_COMMAND(kOwnerName, "cycleTestCrowdArmor", "Dress every test character in the next or previous playable body armor, with weapons and other gear off and what hooks keep left on, to compare armor types. Args: step (number, default 1; -1 goes back). Read the armor worn from testCrowdReport.",
		[](const json& a_args) { TestBench::GetCrowd().CycleArmor(a_args.value("step", 1)); });
	TOOL_COMMAND(kOwnerName, SmpPhysics::CrowdWearCommands::kArmor, "Dress every test character in one playable body armor, so a run can use a chosen outfit. Args: name (string, case-insensitive part of an entry of testCrowdArmors; the first match is worn) or index (number, an entry of testCrowdArmors).",
		[](const json& a_args) {
			const int index = TestBench::ItemIndexFromArgs(a_args, TestBench::TestCrowd::ArmorNames());
			if (index >= 0)
				TestBench::GetCrowd().SelectArmor(static_cast<std::size_t>(index));
		});
	TOOL_COMMAND(kOwnerName, SmpPhysics::CrowdWearCommands::kCloak, "Put a cloak or cape on every test character standing now, and on each one spawned later; it is a layer of its own that stays on through stripping and armor changes. Args: name (string, case-insensitive part of an entry of testCrowdCloaks; the first match is worn), index (number, an entry of testCrowdCloaks), or neither / index -1 to take the cloak off. Read the outcome from testCrowdReport.",
		[](const json& a_args) { TestBench::GetCrowd().SelectCloak(TestBench::ItemIndexFromArgs(a_args, TestBench::TestCrowd::CloakNames())); });
	TOOL_QUERY(kOwnerName, "testCrowdCloaks", "List the cloaks and capes the test crowd can wear, with their index for setTestCrowdCloak, and which one it wears now (worn is -1 for none). Args: filter (string, case-insensitive part of the name, default none), limit (number, default 100).",
		[](const json& a_args) -> json {
			json result;
			result["worn"] = TestBench::GetCrowd().WornCloakIndex();
			result["cloaks"] = TestBench::ItemRows(TestBench::TestCrowd::CloakNames(), TestBench::TestCrowd::CloakForms(), a_args);
			return result;
		});
	TOOL_QUERY(kOwnerName, "testCrowdArmors", "List the playable body armors the test crowd can wear, with their index for setTestCrowdArmor, and which one it wears now (worn is -1 for none). Args: filter (string, case-insensitive part of the name, default none), limit (number, default 100).",
		[](const json& a_args) -> json {
			json result;
			result["worn"] = TestBench::GetCrowd().WornArmorIndex();
			result["armors"] = TestBench::ItemRows(TestBench::TestCrowd::ArmorNames(), TestBench::TestCrowd::ArmorForms(), a_args);
			return result;
		});
	TOOL_COMMAND(kOwnerName, "playTestCrowdAnimation", "Play an idle animation on every test character standing now, and on each one spawned later, to test a feature on moving characters; the default is a Cicero idle. Args: idle (string, an editor ID from testCrowdAnimations; ResetRoot stops; empty plays the default). Read how many played from testCrowdReport.",
		[](const json& a_args) { TestBench::GetCrowd().PlayAnimation(a_args.value("idle", std::string{})); });
	TOOL_COMMAND(kOwnerName, "setTestCrowdLoop", "Make the test characters play their idle again whenever it ends, so a dance repeats indefinitely, or stop doing so. Args: enabled (bool, default true).",
		[](const json& a_args) { TestBench::GetCrowd().SetLoopAnimation(a_args.value("enabled", true)); });
	TOOL_QUERY(kOwnerName, "testCrowdAnimations", "List the game's idle animations by editor ID with the event that plays each; paired animations are left out. Args: filter (string, case-insensitive part of the editor ID, default none), limit (number, default 100).",
		[](const json& a_args) -> json {
			const std::string filter = Util::ToLowerAscii(a_args.value("filter", std::string{}));
			const std::size_t limit = static_cast<std::size_t>(std::max(a_args.value("limit", TestBench::kDefaultListLimit), 1));
			json rows = json::array();
			for (const TestBench::IdleChoice& idle : TestBench::IdleCache::Snapshot()) {
				if (rows.size() >= limit)
					break;
				if (filter.empty() || Util::ToLowerAscii(idle.editorId).find(filter) != std::string::npos)
					rows.push_back({ { "editorId", idle.editorId }, { "event", idle.event } });
			}
			return rows;
		});
	TOOL_COMMAND(kOwnerName, "clearTestCrowd", "Remove the characters spawnTestCrowd made.",
		[](const json&) { TestBench::GetCrowd().Clear(); });
	TOOL_COMMAND(kOwnerName, "restoreEverything", "Remove the test characters and put everything else the test tools changed back as it was before the first change: items added to or taken off the player and other characters, the hairstyle and hair colour of NPC bases, and the deaths decapitateTestCrowd counted. Items a character already owned are never removed. Safe to repeat. Saving the game does the same by itself, except that the test characters stay, since they are never written to a save. Read the outcome from restoreStatus.",
		[](const json&) { TestBench::RestoreEverything(); });
	TOOL_QUERY(kOwnerName, "restoreStatus", "What the last restore put back and could not (report), and how many characters and NPC bases are changed now, test characters included (active).",
		[](const json&) -> json { return json({ { "active", TestBench::ActiveChanges() }, { "report", TestBench::RestoreReport() } }); });
	TOOL_QUERY(kOwnerName, "actorState", "Everything about a character the test tools can change and a save would keep: items with their counts, worn gear with the hand, temper, enchantment and unique ID of each copy, the head parts and hair colour of its base and how many deaths of that base the game has counted. Compare it before and after to check a restore. Args: actorFormID (number, default 20 for the player).",
		[](const json& a_args) -> json { return TestBench::ActorState(a_args.value("actorFormID", 0x14u)); });
	TOOL_QUERY(kOwnerName, "testCrowdOutfit", "What each test character wears now: its form ID, worn (the names of worn armor and weapons) and kept (worn items a feature hook keeps on through stripping, such as wigs). Use it to check that stripping left only the kept items and that armor cycling dressed everyone.",
		[](const json&) -> json {
			json rows = json::array();
			for (const auto& summary : TestBench::GetCrowd().Worn())
				rows.push_back({ { "actorFormID", summary.actor }, { "worn", summary.worn }, { "kept", summary.kept } });
			return rows;
		});
	TOOL_QUERY(kOwnerName, "testCrowdLives", "Whether each test character is dead, unkillable (essential or protected) or bleeding out, with its name and form ID. An unkillable character survives decapitateTestCrowd headless, which the game itself never does.",
		[](const json&) -> json {
			json rows = json::array();
			for (const auto& life : TestBench::GetCrowd().Lives())
				rows.push_back({ { "actorFormID", life.actor }, { "name", life.name }, { "dead", life.dead }, { "unkillable", life.unkillable }, { "bleedingOut", life.bleedingOut } });
			return rows;
		});
	TOOL_QUERY(kOwnerName, "testCrowdReport", "How many test characters stand now and what the last spawn or removal did.",
		[](const json&) -> json { return TestCrowdJson(TestBench::GetCrowd()); });
}
