#include "Features/SmpPhysics.h"
#include "Features/SmpPhysics/ClaimHandBack.h"
#include "Features/SmpPhysics/ClaimPriority.h"
#include "Features/SmpPhysics/CrowdGear.h"
#include "Features/SmpPhysics/FloorQuery.h"
#include "Features/SmpPhysics/WorldGather.h"
#include "engine/CardSkinBuild.h"
#include "engine/HairLook.h"
#include "engine/LiveSceneNodes.h"
#include "engine/NifProbe.h"

#include "Features/Wind/Wind.h"
#include "Features/Wind/WindShelterQuery.h"
#include "Globals.h"
#include "GpuPassTimer.h"
#include "Utils/ActorUtils.h"
#include "Utils/BodyCapsules.h"
#include "Utils/D3D.h"
#include "Utils/DevBenchUx.h"
#include "Utils/Forms.h"
#include "Utils/Game.h"
#include "Utils/Haptics.h"
#include "Utils/HavokObjects.h"
#include "Utils/HavokStepTimer.h"
#include "Utils/HiggsInterface.h"
#include "Utils/MathUtils.h"
#include "Utils/StringUtils.h"
#include "Utils/SystemText.h"
#include "Utils/TestBench/ItemRows.h"
#include "Utils/TestBench/TestCrowd.h"
#include "d3d/ContextLock.h"
#include "d3d/TracyGpu.h"
#include "engine/ActivateGate.h"
#include "engine/ReadyWeaponGate.h"
#include "plugin/Settings.h"
#include "smp/CardVertices.h"
#include "smp/ClaimPolicy.h"
#include "smp/GpuViews.h"
#include "smp/HairPartModel.h"
#include "smp/HdtBuildGate.h"
#include "smp/PathKey.h"
#include "smp/SceneParent.h"
#include "smp/VersionResource.h"
#include "smp/ViewGrab.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <format>
#include <functional>
#include <new>
#include <numbers>
#include <set>
#include <string>
#include <unordered_set>
#include <utility>

NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE_WITH_DEFAULT(
	SmpPhysicsFeature::Settings,
	Enabled,
	ClaimHeadParts,
	ClaimArmor,
	CollisionEnabled,
	SimulationDistance,
	MaxClaims,
	MaxSimulatedClaims,
	CullOffscreen,
	GravityScale,
	WindStrength,
	RigidContacts,
	StiffnessScale,
	DampingScale,
	GpuSkinning,
	BodyContacts,
	ClothCollision,
	SkipDeadActors,
	HideInvisibleHair,
	WorldFloor,
	WorldGeometry,
	DrapeCloth,
	ClothMode,
	GrabStrands,
	HapticStrength,
	ShowGrabDebug,
	ShowClothDebug,
	ShowColliderDebug,
	ShowJointDebug,
	DebugMaxActors,
	ShowSkeletonDebug,
	BatchSkinPalette,
	FlushAfterSubmit,
	TriangleContacts)

using namespace SmpPhysicsLimits;

namespace
{
	/** @brief The kind of item the "item" argument names; a wig when it names none. */
	SmpPhysics::TargetItem TargetItemFromArgs(const json& a_args)
	{
		const std::string item = a_args.value("item", std::string("wig"));
		return item == "armor" ? SmpPhysics::TargetItem::Armor : item == "cloak" ? SmpPhysics::TargetItem::Cloak :
		                                                     item == "hair"      ? SmpPhysics::TargetItem::HairPart :
		                                                                           SmpPhysics::TargetItem::Wig;
	}

	std::vector<std::string> TargetItemNames(SmpPhysics::TargetItem a_item)
	{
		switch (a_item) {
		case SmpPhysics::TargetItem::Armor:
			return TestBench::TestCrowd::ArmorNames();
		case SmpPhysics::TargetItem::Cloak:
			return TestBench::TestCrowd::CloakNames();
		case SmpPhysics::TargetItem::HairPart:
			return SmpPhysics::CrowdHairParts::Names();
		default:
			return SmpPhysics::CrowdWigs::WigNames();
		}
	}

	/** @brief What a character wears on its head, as the hairTarget query lists it. */
	json HairWearing(std::uint32_t a_formID)
	{
		const SmpPhysics::HairTargetDetail detail = SmpPhysics::HairWearingOf(a_formID ? RE::TESForm::LookupByID<RE::Actor>(a_formID) : RE::PlayerCharacter::GetSingleton());
		json list = json::array();
		if (!detail.hairPart.empty())
			list.push_back({ { "kind", "hairPart" }, { "name", detail.hairPart }, { "model", detail.hairPartModel }, { "extraParts", detail.extraParts } });
		for (const SmpPhysics::WornPiece& piece : detail.worn)
			list.push_back({ { "kind", "armor" }, { "name", piece.name }, { "hairSlot", piece.hairSlot }, { "headSlot", piece.headSlot } });
		return list;
	}

	json HairTargetJson(const SmpPhysics::HairTargetView& a_view)
	{
		json result{ { "formId", a_view.formID }, { "text", a_view.text }, { "status", a_view.status }, { "hasConsole", a_view.hasConsole }, { "hasCrosshair", a_view.hasCrosshair }, { "pinned", a_view.pinned },
			{ "ranked", a_view.progress.second } };
		result["choices"] = json::array();
		for (const SmpPhysics::TargetChoice& choice : a_view.choices)
			result["choices"].push_back({ { "label", choice.label }, { "formId", choice.formID }, { "automatic", choice.automatic } });
		result["choice"] = a_view.choice;
		if (!a_view.order.empty())
			result["closest"] = SmpPhysics::CrowdWigs::WigNames()[static_cast<std::size_t>(a_view.order.front())];
		result["wearing"] = HairWearing(a_view.formID);
		result["detail"] = a_view.detail;
		return result;
	}

	/** @brief What NifProbe::Find has for a_file, with each match's index in the test crowd's armor and cloak lists. */
	json FindPhysicsFile(const std::string& a_file)
	{
		const auto indexOf = [](const std::vector<RE::TESObjectARMO*>& a_forms, RE::FormID a_id) {
			const auto found = std::ranges::find_if(a_forms, [a_id](const RE::TESObjectARMO* a_form) { return a_form && a_form->GetFormID() == a_id; });
			return found == a_forms.end() ? -1 : static_cast<int>(found - a_forms.begin());
		};
		const std::vector<RE::TESObjectARMO*> armors = TestBench::TestCrowd::ArmorForms();
		const std::vector<RE::TESObjectARMO*> cloaks = TestBench::TestCrowd::CloakForms();
		json rows = json::array();
		for (const NifProbe::Match& match : NifProbe::Find(a_file)) {
			json row{ { "name", match.name }, { "formId", match.formID }, { "model", match.model }, { "files", match.files } };
			row["armorIndex"] = indexOf(armors, match.formID);
			row["cloakIndex"] = indexOf(cloaks, match.formID);
			rows.push_back(std::move(row));
		}
		return { { "scanned", NifProbe::Generation() != 0 }, { "matches", std::move(rows) } };
	}

	constexpr std::uint32_t kMaxPhysicsFileBytes = 4u * 1024u * 1024u;
	/** @brief Seconds between reads of the weather, as in hdtSMP64. */
	constexpr float kWindTick = 0.5f;
	constexpr float kWindExposureEasing = 0.05f;
	constexpr float kWindExposureSnap = 0.01f;  ///< The exposure jumps to its target once this near it, so the easing ends.
	constexpr float kDegreesPerRadian = 180.0f / std::numbers::pi_v<float>;
	constexpr float kDefaultHandPinOffset = 15.0f;  ///< Game units along the hand's x axis a test pin sits from the hand.
	constexpr float kMaxHandPinOffset = 100.0f;
	constexpr float kProbeHandSpeed = 60.0f;  ///< Game units per second a test hold carries cloth to its target.
	constexpr double kMicrosecondsPerMillisecond = 1000.0;
	constexpr float kHeadHeightFallback = 100.0f;  ///< Height above the feet used for wind tests when a skeleton has no head node.
	constexpr int kDefaultRecordFrames = 300;
	constexpr int kMaxRecordFrames = 3000;
	constexpr std::array<float, 4> kDefaultProbeElevations{ 0.0f, 6.0f, 14.0f, 25.0f };
	constexpr std::size_t kMaxProbeElevations = 16;
	constexpr float kMaxProbeElevation = 90.0f;
	constexpr float kMaxProbeAzimuth = 360.0f;
	constexpr float kDefaultProbeReach = 3000.0f;
	constexpr float kMinProbeReach = 10.0f;
	constexpr float kMaxProbeReach = 20000.0f;
	/** @brief Hair points tested against the wearer's own body, and the offsets that spread the claims' shelter tests across a tick. */
	constexpr std::size_t kWindShelterSamples = 8;
	constexpr std::uint64_t kWindProbeSlots = 8;
	/** @brief Worldspaces hdtSMP64 treats as interiors even though they have a worldspace. */
	constexpr std::array<std::uint32_t, 20> kNotExteriorWorlds{ 0x69857u, 0x1EE62u, 0x20DCBu, 0x1FAE2u, 0x34240u,
		0x50015u, 0x2C965u, 0x29AB7u, 0x4F838u, 0x3A9D6u, 0x243DEu, 0xC97EBu, 0xC350Du, 0x1CDD3u, 0x1CDD9u,
		0x21EDBu, 0x1E49Du, 0x2B101u, 0x2A9D8u, 0x20BFEu };
	/** Translation jump above which the kinematic root is moved by teleport, so the solver is reset instead of dragged after it. */
	constexpr float kTeleportDistance = 150.0f;
	/** Turn of the skeleton in one frame, in radians, that restarts the solver the same way: dragged through it the joints flip past their range and settle inside the body. */
	constexpr float kTeleportTurn = 1.0f;
	/** A bone's reach from its kinematic root is its rest strand length times this plus kBoneReachMargin; the solverBones query reports a pose past it. */
	constexpr float kBoneReachSlack = 2.0f;
	constexpr float kBoneReachMargin = 5.0f;
	/** @brief Consecutive frames a claim's actor may be missing before the claim is dropped. */
	constexpr std::uint32_t kStaleClaimFrames = 180;
	constexpr float kOffscreenKeepDistance = 500.0f;       ///< Hair this close to the camera is always simulated, as hdtSMP64's minCullingDistance does.
	constexpr float kOffscreenMargin = 600.0f;             ///< A claim farther outside the view than this counts as out of view.
	constexpr float kOffscreenResumeMargin = 300.0f;       ///< A culled claim resumes within this of the view; at or above kOffscreenMargin it would resume and re-cull in turn.
	constexpr float kHairScreenRadius = 80.0f;             ///< The reach of a claim's hair from its first kinematic bone, in game units, when none of its bones can be measured.
	constexpr float kBodyContactRange = 1000.0f;           ///< Bodies and hands farther than this from the camera are not tracked for hair.
	constexpr float kBodyContactReach = 8.0f;              ///< How far past a claim's hair a body capsule still matters, in game units.
	constexpr float kReleasedHandClearance = 1.0f;         ///< How far a hand that let go must be from the hair it held before it pushes it again, in game units.
	constexpr std::uint32_t kReleasedHandMaxFrames = 600;  ///< The longest a hand that let go is kept from pushing the hair, so a hand that stays in the hair does not hold it for good.
	constexpr std::uint32_t kHdtQueryCapacity = 512;       ///< Most hdtSMP64 strand segments read near one palm per frame.
	constexpr std::size_t kViewSide = 1;                   ///< The hand whose state the view of flat Skyrim uses.
	constexpr float kPlacedViewDistance = 80.0f;           ///< How far off placeCrowdHairAtHand puts the hair in flat Skyrim.
	constexpr float kGrabNearClaimMargin = 10.0f;          ///< How far past a claim's hair bound a hand may be and still have its strands tested for a grab.
	constexpr RE::FormID kPlayerFormID = 0x14;
	constexpr float kSurfaceGridCell = 8.0f;                   ///< Cell size of the grid the collider overlay uses to find the surface nearest a hair sphere, in game units; at least the farthest a sphere looks.
	constexpr std::uint32_t kActorlessClaimKey = 0x80000000u;  ///< Marks the overlay's stand-in actor key for a claim that has no actor.
	constexpr std::size_t kSphereRingMax = 150;                ///< The most rings the collider overlay draws per claim for hair spheres resting on a surface.
	constexpr float kSphereTouchTolerance = 0.3f;              ///< A hair sphere this close to a surface, past its radius and the surface margin, counts as resting on it in the collider overlay, in game units.
	constexpr float kSphereReportGap = 2.0f;                   ///< Hair spheres with more clear space than this to the nearest surface are left out of the collider overlay, in game units.
	constexpr float kDebugDetailDistance = 400.0f;             ///< Claims farther than this draw no collision mesh edges or sphere rings, in game units.
	constexpr float kParallelAxisEpsilon = 1.0e-3f;            ///< A cross product shorter than this means the two directions are parallel.
	constexpr float kDebugMaxDistance = 1500.0f;               ///< Claims and actors farther from the camera than this are left out of the debug overlays, in game units.
	constexpr int kSkeletonMaxDepth = 32;                      ///< Deepest node nesting the skeleton overlay follows.
	constexpr float kSkeletonMinLength = 0.01f;                ///< Skeleton nodes closer than this to their parent draw no line, in game units.
	constexpr float kJointLengthTolerance = 0.1f;              ///< How far a joint's length may drift from rest, as a fraction, before the joint overlay flags it.
	constexpr float kJointMinimumRestLength = 0.1f;            ///< Joints shorter than this at rest are not judged for stretch, in game units.
	constexpr float kJointCrossSize = 0.6f;                    ///< Half-length of the cross the joint overlay draws at a bone origin, in game units.
	constexpr float kSurfaceDebugReach = 3.5f;                 ///< How close to a hair bone a collision-mesh vertex must be for the collider overlay to draw its edges, in game units.
	constexpr std::size_t kSurfaceDebugMaxLines = 2000;        ///< The most collision-mesh edges the collider overlay draws per claim.
	constexpr std::size_t kClothDebugMaxSegments = 4000;       ///< The most vertex-cloth edges and pin ticks the debug overlay appends in total.
	constexpr float kDebugDuplicateDistance = 0.5f;            ///< Two capsule ends this close count as one capsule in the collider overlay, in game units.
	constexpr float kDebugInfluenceMargin = 2.0f;              ///< How far outside a hand capsule a hair segment still counts as pushed by it in the grab overlay, in game units.
	constexpr float kTipSegmentExtension = 0.5f;               ///< How far past a tip bone's origin its strand reaches, as a share of the segment that arrives at it.
	constexpr float kHairBoundMargin = 6.0f;                   ///< Added to the farthest bone from the hair's centre, so the strands around the bones are inside the gather sphere.
	constexpr std::int64_t kMaxGridCellsPerTriangle = 4096;    ///< A stretched triangle spanning more cells than this is left out of the debug grid.
	constexpr int kCellKeyBits = 21;                           ///< Bits one axis of a surface-grid cell takes in its packed 64-bit key.
	constexpr std::int64_t kCellKeyMask = (std::int64_t{ 1 } << kCellKeyBits) - 1;
	constexpr float kMinProbeRadius = 0.1f;
	constexpr float kMinSegmentLengthSquared = 1.0e-8f;  ///< Below this a hand segment is a point.
	constexpr float kMaxHairBoundRadius = 300.0f;        ///< Largest gather sphere a claim may ask for, so a runaway rig cannot gather the whole cell.
	constexpr std::uint32_t kOffscreenCullFrames = 30;   ///< Consecutive frames out of view before a claim stops being simulated.
	constexpr std::uint32_t kRegistrationsPerFrame = 1;  ///< Claims registered with the GPU solver per frame; each registration rebuilds solver buffers.

	/** @brief The wearer's head position, or a point above the feet where the skeleton has no head node. */
	RE::NiPoint3 HeadOrigin(RE::Actor& a_actor)
	{
		const auto* head = a_actor.GetNodeByName(SmpPhysics::kHeadBoneName);
		return head ? head->world.translate : a_actor.GetPosition() + RE::NiPoint3{ 0.0f, 0.0f, kHeadHeightFallback };
	}
	constexpr float kMinFrameDelta = 0.0f;
	constexpr float kMaxFrameDelta = 0.1f;
	constexpr int kRequiredInterfaceMajor = 2;
	constexpr int kRequiredInterfaceMinor = 2;
	constexpr int kGripInterfaceMinor = 3;  ///< The interface minor that adds getGripService; earlier 2.3.0 builds have another layout, so the link time is checked too.
	constexpr std::size_t kMaxDeclinedFiles = 64;
	constexpr std::size_t kMaxDeclinedRows = 20;
	thread_local std::string pendingDeclineReason;  ///< What RecordDecline last noted during the claim on this thread.
	constexpr const char* kStartupSender = "hdtsmp64";
	constexpr std::uint32_t kStartupMessageType = static_cast<std::uint32_t>(hdt::PluginInterface::MSG_STARTUP);
	using SmpPhysics::kLogPrefix;

	/** @brief Appends every skin instance below a_model that is skinned to at least one of a_bones. */
	void CollectClaimedSkins(RE::NiAVObject* a_model, const std::vector<RE::NiPointer<RE::NiAVObject>>& a_bones,
		std::vector<RE::NiPointer<RE::NiSkinInstance>>& a_out, std::vector<RE::NiPointer<RE::NiAVObject>>& a_geometries)
	{
		const std::function<void(RE::NiAVObject*)> visit = [&](RE::NiAVObject* a_node) {
			if (!a_node)
				return;
			if (auto* geometry = a_node->AsGeometry()) {
				RE::NiSkinInstance* skin = geometry->GetGeometryRuntimeData().skinInstance.get();
				if (skin && skin->skinData && skin->bones) {
					const std::uint32_t count = skin->skinData->GetBoneCount();
					bool usesRigBone = false;
					for (std::uint32_t index = 0; index < count && !usesRigBone; ++index) {
						usesRigBone = std::any_of(a_bones.begin(), a_bones.end(),
							[bone = skin->bones[index]](const RE::NiPointer<RE::NiAVObject>& a_rigBone) { return a_rigBone.get() == bone; });
					}
					if (usesRigBone) {
						a_out.emplace_back(skin);
						a_geometries.emplace_back(geometry);
					}
				}
			}
			if (auto* node = a_node->AsNode()) {
				for (auto& child : node->GetChildren())
					visit(child.get());
			}
		};
		visit(a_model);
	}

	SmpPhysics::ParseResult ReadPhysicsFile(const std::string& a_path)
	{
		SmpPhysics::ParseResult result;

		RE::BSResourceNiBinaryStream stream(a_path);
		if (!stream.good()) {
			result.reason = std::string(SmpPhysics::kMissingFileReason);
			return result;
		}

		const std::uint32_t size = stream.stream ? stream.stream->totalSize : 0;
		if (size == 0) {
			result.reason = "the physics file is empty";
			return result;
		}
		if (size > kMaxPhysicsFileBytes) {
			result.reason = std::format("the physics file is larger than {} bytes", kMaxPhysicsFileBytes);
			return result;
		}

		std::string text(size, '\0');
		if (!stream.read(text.data(), size)) {
			result.reason = "the physics file could not be read in full";
			return result;
		}
		return SmpPhysics::ParseSmpXml(text);
	}

	SmpPhysics::HdtBuild ReadHdtBuild()
	{
		constexpr WORD kVersionResourceType = 16;  // RT_VERSION
		SmpPhysics::HdtBuild build;
		const HMODULE module = GetModuleHandleW(L"hdtSMP64.dll");
		if (!module)
			return build;
		const auto* base = reinterpret_cast<const std::uint8_t*>(module);
		const auto* dos = reinterpret_cast<const IMAGE_DOS_HEADER*>(base);
		const auto* nt = reinterpret_cast<const IMAGE_NT_HEADERS*>(base + dos->e_lfanew);
		build.timestamp = nt->FileHeader.TimeDateStamp;
		const HRSRC resource = FindResourceW(module, MAKEINTRESOURCEW(VS_VERSION_INFO), MAKEINTRESOURCEW(kVersionResourceType));
		const HGLOBAL loaded = resource ? LoadResource(module, resource) : nullptr;
		const DWORD size = resource ? SizeofResource(module, resource) : 0;
		const auto* data = loaded ? static_cast<const std::uint8_t*>(LockResource(loaded)) : nullptr;
		if (const auto version = data ? SmpPhysics::FindFileVersion({ data, size }) : std::nullopt) {
			build.major = version->major;
			build.minor = version->minor;
			build.patch = version->patch;
			build.known = true;
		}
		return build;
	}

	json SurfacePrepJson(const SmpPhysics::GpuSolver::SurfacePrepInfo& a_info)
	{
		return { { "active", a_info.active }, { "surfaces", a_info.surfaces }, { "vertices", a_info.vertices },
			{ "triangles", a_info.triangles }, { "nodes", a_info.nodes }, { "refitLevels", a_info.refitLevels } };
	}
}

void SmpPhysicsFeature::DataLoaded()
{
	TestBench::GetCrowd().AddHooks(&crowdWigs);
	TestBench::GetCrowd().AddHooks(&crowdHairParts);
	TestBench::GetCrowd().AddHooks(&SmpPhysics::GetCrowdGear());
	SmpPhysics::ReadyWeaponGate::Install();
	SmpPhysics::ActivateGate::Install();
}

void SmpPhysicsFeature::OnPluginMessage(const SKSE::MessagingInterface::Message* a_message)
{
	if (a_message->type != kStartupMessageType || !a_message->data || !a_message->sender || _stricmp(a_message->sender, kStartupSender) != 0)
		return;

	auto* smpInterface = static_cast<hdt::PluginInterface*>(a_message->data);

	bool accepted = false;
	std::string status;
	{
		const std::scoped_lock lock(stateMutex);
		if (seenInterface == smpInterface)
			return;
		seenInterface = smpInterface;

		const auto smpVersion = smpInterface->getVersionInfo().interfaceVersion;
		interfaceVersion = smpVersion;
		const auto buildRejection = SmpPhysics::RejectHdtBuild(ReadHdtBuild());
		if (buildRejection) {
			linkStatus = std::format("hdtSMP64 {}; not taking over meshes, hdtSMP64 simulates them", *buildRejection);
		} else if (smpVersion.major != kRequiredInterfaceMajor || smpVersion.minor < kRequiredInterfaceMinor) {
			linkStatus = std::format("hdtSMP64 plugin interface {}.{}.{} is older than the required {}.{}.0",
				smpVersion.major, smpVersion.minor, smpVersion.patch, kRequiredInterfaceMajor, kRequiredInterfaceMinor);
		} else {
			linkStatus = std::format("linked to hdtSMP64 plugin interface {}.{}.{}", smpVersion.major, smpVersion.minor, smpVersion.patch);
			accepted = true;
		}
		status = linkStatus;
	}

	if (!accepted) {
		logger::warn("{} {}", kLogPrefix, status);
		return;
	}

	// Registered outside stateMutex: these calls take hdtSMP64's own lock, while claim() below is
	// invoked under that lock and takes stateMutex, so holding both here would invert the order.
	if (interfaceVersion.minor >= kGripInterfaceMinor && SmpPhysics::HdtBuildHasGripService(ReadHdtBuild()))
		gripService = smpInterface->getGripService();
	if (!gripService && globals::game::isVR)
		logger::info("{} this hdtSMP64 build has no grip service this plugin can use, so hands cannot hold what hdtSMP64 simulates", kLogPrefix);
	smpInterface->addMeshOwner(&meshOwner, hdt::MeshOwnerInfo{ "GPUSMPPhysicsNG", 0 });
	smpInterface->addFrameListener(&frameListener);
	smpInterface->addFrameSyncListener(&frameSyncListener);
	smpInterface->addShutdownListener(&shutdownListener);
	if (auto* crosshairSource = SKSE::GetCrosshairRefEventSource())
		crosshairSource->AddEventSink(&crosshairListener);
	if (auto* events = RE::ScriptEventSourceHolder::GetSingleton()) {
		events->AddEventSink<RE::TESEquipEvent>(&bodyChangeListener);
		events->AddEventSink<RE::TESObjectLoadedEvent>(&bodyChangeListener);
	}
	{
		const std::scoped_lock lock(stateMutex);
		linkedInterface = smpInterface;
	}
	linked.store(true, std::memory_order_release);
	logger::info("{} {}", kLogPrefix, status);
	ApplyHdtSolverConfig();
}

void SmpPhysicsFeature::LoadSettings(json& a_json)
{
	settings = a_json;
	settings.SimulationDistance = Util::ClampFinite(settings.SimulationDistance, kMinSimulationDistance, kMaxSimulationDistance, Settings{}.SimulationDistance);
	settings.MaxClaims = std::clamp(settings.MaxClaims, kMinClaims, kMaxClaims);
	settings.MaxSimulatedClaims = std::clamp(settings.MaxSimulatedClaims, kMinClaims, kMaxClaims);
	settings.GravityScale = Util::ClampFinite(settings.GravityScale, kMinScale, kMaxScale, Settings{}.GravityScale);
	settings.WindStrength = Util::ClampFinite(settings.WindStrength, 0.0f, kMaxWindStrength, Settings{}.WindStrength);
	settings.HapticStrength = Util::ClampFinite(settings.HapticStrength, 0.0f, kMaxHapticStrength, Settings{}.HapticStrength);
	settings.StiffnessScale = Util::ClampFinite(settings.StiffnessScale, kMinScale, kMaxScale, Settings{}.StiffnessScale);
	settings.DampingScale = Util::ClampFinite(settings.DampingScale, kMinScale, kMaxScale, Settings{}.DampingScale);
	settings.DebugMaxActors = std::clamp(settings.DebugMaxActors, 1, SmpPhysicsLimits::kMaxDebugActors);
	settings.ClothMode = std::clamp(settings.ClothMode, 0, 2);
	ApplyClothSettings();
}

void SmpPhysicsFeature::ApplyClothSettings()
{
	const std::scoped_lock lock(stateMutex);
	clothClaims.SetMode(SmpPhysics::ClothModeFromSetting(settings.ClothMode));
}

void SmpPhysicsFeature::SaveSettings(json& a_json)
{
	a_json = settings;
}

/** @brief World pose of named nodes below the 3D of an actor or another reference, so the motion of a bone can be compared whoever simulates it. */
static json NodeWorldJson(const json& a_args)
{
	const auto* reference = RE::TESForm::LookupByID<RE::TESObjectREFR>(a_args.value("actorFormID", 0u));
	RE::NiAVObject* root = reference ? reference->Get3D() : nullptr;
	if (!root)
		return { { "error", "the reference has no 3D loaded" } };
	const std::string match = Util::ToLowerAscii(a_args.value("contains", std::string{}));
	json rows = json::array();
	std::function<void(RE::NiAVObject*)> visit = [&](RE::NiAVObject* a_node) {
		if (!a_node)
			return;
		if (!match.empty() && Util::ToLowerAscii(a_node->name.c_str()).find(match) != std::string::npos) {
			const RE::NiTransform& world = a_node->world;
			json rotation = json::array();
			for (int row = 0; row < 3; ++row)
				rotation.push_back({ world.rotate.entry[row][0], world.rotate.entry[row][1], world.rotate.entry[row][2] });
			rows.push_back({ { "name", a_node->name.c_str() }, { "position", { world.translate.x, world.translate.y, world.translate.z } }, { "rotation", rotation } });
		}
		if (auto* node = a_node->AsNode()) {
			for (auto& child : node->GetChildren())
				visit(child.get());
		}
	};
	visit(root);
	return { { "nodes", rows } };
}

void SmpPhysicsFeature::ReloadVisualShaders()
{
	Util::ClearShaderFailures();
	gpuSkinning.InvalidateShader();
	debugLines.InvalidateShaders();
}

void SmpPhysicsFeature::ReloadSolverShaders()
{
	const std::scoped_lock lock(stateMutex);
	Util::ClearShaderFailures();
	gpuSolver.InvalidateShaders();
	clothClaims.InvalidateShaders();
}

void SmpPhysicsFeature::SimulateGpuFailure()
{
	const std::scoped_lock lock(stateMutex);
	gpuSolver.SimulateFailure();
}

void SmpPhysicsFeature::RegisterUxActions()
{
	FEATURE_QUERY("settings", "The plugin's settings as Settings.json holds them, with the values in force now.",
		[](const Feature* a_self, const json&) -> json { return static_cast<const SmpPhysicsFeature*>(a_self)->settings; });
	FEATURE_COMMAND("setSettings", "Change settings for this session without saving them. Args: any keys of the settings query, for example Enabled, ClaimArmor or WindStrength, and developerMode (bool) for the debug overlay; values are clamped as on load. A change to Enabled, ClaimHeadParts, ClaimArmor, CollisionEnabled or ClothMode makes hdtSMP64 offer every actor's meshes again.",
		[](Feature* a_self, const json& a_args) {
			auto* self = static_cast<SmpPhysicsFeature*>(a_self);
			const auto before = self->settings;
			json merged = self->settings;
			merged.update(a_args, true);
			if (a_args.contains("developerMode") && a_args["developerMode"].is_boolean()) {
				globals::state->developerMode = a_args["developerMode"].get<bool>();
				if (!globals::state->developerMode)
					TestBench::GetCrowd().SetIncludePlayer(false);
			}
			self->LoadSettings(merged);
			if (before.Enabled != self->settings.Enabled || before.ClaimHeadParts != self->settings.ClaimHeadParts || before.ClaimArmor != self->settings.ClaimArmor || before.CollisionEnabled != self->settings.CollisionEnabled || before.ClothMode != self->settings.ClothMode)
				self->ReevaluateAllActors();
		});
	FEATURE_QUERY("nodeWorld", "World position and rotation (three rows) of named nodes below an actor's 3D, whether hdtSMP64 or this feature simulates them, so a bone's motion can be compared between the two. Args: actorFormID (number; another reference, such as a banner, works as well), contains (string, case-insensitive part of the node name; SMP renames a cloak's bones per armor, so \"CB 01 6\" matches where an exact name does not).",
		[](const Feature*, const json& a_args) -> json { return NodeWorldJson(a_args); });
	FEATURE_QUERY("status", "Report the hdtSMP64 link source, whether the GPU solver is available and how many claims it holds, the live claims with their bone and collision counts, step cost, wind exposure and whether the GPU solver took them, the weather wind they are pushed by, and the physics files this feature declined. In VR it also reports the strand grip (grip grab: HIGGS, per hand whether the grip is squeezed, strands or the cloth between them in reach and held, how far that is from the hand, and whether HIGGS is kept from the hand; haptics: how many vibrations of each kind the controllers were given, the HIGGS settings they follow, null for one it does not answer, and per hand what it touches and its last vibration; whether the player's weapon is drawn) and the debug line counts of the strand renderer.",
		[](const Feature* a_self, const json&) -> json { return static_cast<const SmpPhysicsFeature*>(a_self)->BuildStatusJson(); });
	FEATURE_COMMAND("gpuPassTiming", "Measure the GPU time of every SmpPhysics pass with timestamp queries, for comparing builds. Args: enabled (bool, default true), reset (bool, clear the totals first). Read the result with gpuPassStats.",
		[](Feature*, const json& a_args) {
			if (a_args.value("reset", false))
				GpuPassTimer::Reset();
			GpuPassTimer::SetEnabled(a_args.value("enabled", true));
		});
	FEATURE_QUERY("gpuPassStats", "Average GPU milliseconds and calls per frame of each pass since gpuPassTiming last reset, with the number of frames measured. Nested passes (ContactPasses holds ContactCull, ContactSpheres and ContactReduce) are counted in both.",
		[](const Feature*, const json&) -> json {
			const GpuPassTimer::Stats stats = GpuPassTimer::GetStats();
			json passes = json::array();
			for (const GpuPassTimer::PassStat& pass : stats.passes)
				passes.push_back({ { "name", pass.name }, { "msPerFrame", pass.millisecondsPerFrame }, { "callsPerFrame", pass.callsPerFrame } });
			return json({ { "enabled", stats.enabled }, { "frames", stats.frames }, { "passes", passes } });
		});
	FEATURE_COMMAND("havokStepTiming", "Measure the CPU time of the engine's Havok world step (bhkWorld vfunc 50), which this plugin does not replace, to judge whether it is worth optimising. The first call hooks the step for the rest of the session. Args: enabled (bool, default true), reset (bool, clear the totals first; do it after a load, whose steps would otherwise count). Read the result with havokStepStats.",
		[](Feature*, const json& a_args) {
			if (a_args.value("reset", false))
				HavokStepTimer::Reset();
			HavokStepTimer::SetEnabled(a_args.value("enabled", true));
		});
	FEATURE_QUERY("havokStepStats", "CPU milliseconds of the Havok world step since havokStepTiming last reset: per call and per frame that stepped (mean, p50, p95, p99, max), calls per stepped frame, the Windows thread IDs that stepped with their call counts, the thread that presents frames, and the load-time warm-start steps left out. The time includes the wait for the world write lock and the step listeners.",
		[](const Feature*, const json&) -> json {
			const HavokStepTimer::Stats stats = HavokStepTimer::GetStats();
			json threads = json::object();
			for (const auto& [thread, calls] : stats.callsByThread)
				threads[std::to_string(thread)] = calls;
			return json({ { "enabled", stats.enabled }, { "hooked", stats.hooked }, { "calls", stats.steps.calls }, { "frames", stats.steps.frames }, { "steppedFrames", stats.steps.steppedFrames },
				{ "msPerCall", stats.steps.millisecondsPerCall }, { "maxCallMs", stats.steps.maxCallMilliseconds },
				{ "msPerSteppedFrame", stats.steps.millisecondsPerSteppedFrame }, { "callsPerSteppedFrame", stats.steps.callsPerSteppedFrame },
				{ "p50FrameMs", stats.steps.p50FrameMilliseconds }, { "p95FrameMs", stats.steps.p95FrameMilliseconds }, { "p99FrameMs", stats.steps.p99FrameMilliseconds }, { "maxFrameMs", stats.steps.maxFrameMilliseconds },
				{ "warmStartCalls", stats.warmStartCalls }, { "callsByThread", threads }, { "frameThread", stats.frameThread } });
		});
	FEATURE_QUERY("solverBones", "Read, per claim, the pose the GPU solver last returned for each simulated bone in its kinematic root's frame: finite flag, local position, distance from the root, the reach limit that distance is checked against, and exceedsReach. A claim whose pose passes its reach is restarted; divergenceRestarts counts how often. Use it to see why hair is stretched. Args: actorFormID (number, optional; all claims when absent).",
		[](const Feature* a_self, const json& a_args) -> json { return static_cast<const SmpPhysicsFeature*>(a_self)->SolverBonesJson(a_args); });
	FEATURE_COMMAND("windProbe", "Queue rays from an actor's head and read their hits with windProbeResult, to see what the wind shelter test would meet. Args: actorFormID (number), elevations (array of degrees above the horizontal, negative aims down, default the shelter set), azimuth (degrees, world heading of the rays, default toward the wind), reach (units, default 3000). The rays run on the next frame.",
		[](Feature* a_self, const json& a_args) { static_cast<SmpPhysicsFeature*>(a_self)->QueueWindProbe(a_args); });
	FEATURE_QUERY("windProbeResult", "The hits of the last windProbe: per ray its elevation, how far it travelled (negative when clear), and the reference, form type and name it hit (reference 0 is terrain or other unowned geometry), or pending until it has run.",
		[](const Feature* a_self, const json&) -> json { return static_cast<const SmpPhysicsFeature*>(a_self)->WindProbeResult(); });
	FEATURE_COMMAND("worldPool", "Queue a gather of the fixed world's collision triangles around an actor, for measuring the world pool with worldPoolResult. Args: actorFormID (number, default the player), radius (units, default 300, clamped to 50..1500). The gather runs on the next frame.",
		[](Feature* a_self, const json& a_args) { static_cast<SmpPhysicsFeature*>(a_self)->QueueWorldPool(a_args); });
	FEATURE_QUERY("worldPoolResult", "The last worldPool gather: bodies and triangles gathered, whether the pool was truncated, the unsupported shape types, the microseconds spent under the world lock and building the pool, how many decoded points fell outside their shape's bounds, or pending until it has run.",
		[](const Feature* a_self, const json&) -> json { return static_cast<const SmpPhysicsFeature*>(a_self)->WorldPoolResult(); });
	FEATURE_QUERY("sampleBones", "Read the pose of every node of an actor whose name starts with a prefix, in the frame of a reference node (default the head), so SMP-driven and claimed hair can be compared. Args: actorFormID (number), prefix (string), reference (string, optional).",
		[](const Feature*, const json& a_args) -> json { return SampleBonesJson(a_args); });
	FEATURE_COMMAND("reloadShaders", "Drop the compiled skinning and debug line shaders so they recompile from Data/Shaders on the next frame, for iterating on them without restarting the game.",
		[](Feature* a_self, const json&) { static_cast<SmpPhysicsFeature*>(a_self)->ReloadVisualShaders(); });
	FEATURE_COMMAND("reloadSolverShaders", "Drop the solver's compute shaders so they recompile from Data/Shaders on the next step, for comparing two versions of a kernel in one session.",
		[](Feature* a_self, const json&) { static_cast<SmpPhysicsFeature*>(a_self)->ReloadSolverShaders(); });
	FEATURE_COMMAND("simulateGpuFailure", "Fail the GPU solver as an unrecoverable buffer or device error would, so every claim goes back to hdtSMP64 on the next frame. The solver stays unavailable until the game restarts.",
		[](Feature* a_self, const json&) { static_cast<SmpPhysicsFeature*>(a_self)->SimulateGpuFailure(); });
	FEATURE_COMMAND("recordBones", "Capture, once per frame right after hair is stepped, the head-frame pose of an actor's nodes whose names start with a prefix. Args: actorFormID (number), prefix (string), frames (number, default 300), world (bool, also record each node's world position and rotation matrix, for the tuning bench), extraNodes (array of exact node names to record as well, e.g. the head), joints (bool, also record each simulated joint's angles, Euler XYZ in radians in the joint frame the solver limits, of the claim whose physics file contains jointFilter, a string, default the first claim of the actor).",
		[](Feature* a_self, const json& a_args) { static_cast<SmpPhysicsFeature*>(a_self)->StartBoneRecording(a_args); });
	FEATURE_COMMAND("patchProbe", "Start (or with stop true, end) measuring once per frame how far an actor's skin shape (skinMesh, default 3BA) lies in front of its cloth shape (clothMesh, default dress), over the vertices whose dominant bone name contains one of bones (default Butt, Pelvis) and the cloth faces within near units (default 8) of them at start. Skinned from the nodes' current world transforms after the solver wrote its pose back. Args: actorFormID, skinMesh, clothMesh, bones (array), near, reach (default 6), threshold (default 0.05), stride (default 1: measure every Nth skin vertex, so the probe costs less per frame). Read the rows with patchProbeRows.",
		[](Feature* a_self, const json& a_args) { static_cast<SmpPhysicsFeature*>(a_self)->StartPatchProbe(a_args); });
	FEATURE_QUERY("patchProbeRows", "The frames measured by patchProbe as rows [presented frame, skin points measured, points in front of the cloth, greatest distance in front, index of that point], oldest first, plus the probe's setup.",
		[](const Feature* a_self, const json&) -> json { return static_cast<const SmpPhysicsFeature*>(a_self)->PatchProbeRowsJson(); });
	FEATURE_QUERY("recordedBones", "Return the frames captured by recordBones: active flag, node names, and per frame the time, head world position and node head-frame positions; with joints, jointInfo (the claim's file, each joint's child and parent bone and its lower and upper limits) and per frame the joint angles in the same order.",
		[](const Feature* a_self, const json&) -> json { return static_cast<const SmpPhysicsFeature*>(a_self)->RecordedBonesJson(); });
	FEATURE_COMMAND("probeBodyContact", "Hang a test capsule below a claimed actor's first kinematic hair bone, as if another body stood there, so hair contact with other bodies can be checked without arranging two actors. Args: actorFormID (number), enabled (bool, default true), offset ([x, y, z] game units from the bone, default zero), length (number, how far the capsule reaches straight down, default 40), radius (number, default 6). The claim status lists the capsules in use under externalCapsules.",
		[](Feature* a_self, const json& a_args) { static_cast<SmpPhysicsFeature*>(a_self)->SetBodyContactProbe(a_args); });
	FEATURE_COMMAND("setTestCrowdHairColor", "Set the hair colour on every base the test crowd (see spawnTestCrowd) is made from, which overrides their natural colour, and refresh the characters standing now, so every wig can be checked in each colour; later spawns wear it too. Args: color (string, a name from testCrowdHairColors, or a hair colour form ID as a number or 0x string). Read the outcome from testCrowdReport.",
		[](Feature* a_self, const json& a_args) {
			const json& color = a_args.contains("color") ? a_args["color"] : json();
			std::string text = color.is_number_integer() ? std::to_string(color.get<std::uint64_t>()) : color.is_string() ? color.get<std::string>() :
			                                                                                                                std::string{};
			if (auto* task = SKSE::GetTaskInterface()) {
				task->AddTask([self = static_cast<SmpPhysicsFeature*>(a_self), text = std::move(text)] {
					self->crowdWigs.SetHairColorNow(TestBench::GetCrowd(), text);
				});
			}
		});
	FEATURE_QUERY("testCrowdHairColors", "The vanilla hair colours setTestCrowdHairColor knows by name, darkest first, with each colour's form ID.",
		[](const Feature*, const json&) -> json {
			json rows = json::array();
			for (const SmpPhysics::HairColorChoice& color : SmpPhysics::TestCrowdHairColors())
				rows.push_back({ { "name", std::string(color.name) }, { "formId", color.formId } });
			return rows;
		});
	FEATURE_COMMAND(SmpPhysics::CrowdWearCommands::kWig, "Put a wig on every test character standing now, and on the player while stripTestCrowd's includePlayer is on. Args: name (string, case-insensitive part of an entry of testCrowdWigs; the first match is worn) or index (number, an entry of testCrowdWigs). Read the outcome from testCrowdReport.",
		[](Feature* a_self, const json& a_args) {
			static_cast<SmpPhysicsFeature*>(a_self)->WearWig(TestBench::ItemIndexFromArgs(a_args, SmpPhysics::CrowdWigs::WigNames()));
		});
	FEATURE_COMMAND(SmpPhysics::CrowdWearCommands::kHairPart, "Give the hairstyle (a hair head part) to every base the test crowd is made from that it suits, which changes every character made from those bases, and refresh the characters standing. Args: name (string, case-insensitive part of an entry of testCrowdHairParts) or index (number, an entry of testCrowdHairParts). Read the outcome from testCrowdReport.",
		[](Feature* a_self, const json& a_args) {
			const int index = TestBench::ItemIndexFromArgs(a_args, SmpPhysics::CrowdHairParts::Names());
			if (auto* task = SKSE::GetTaskInterface())
				task->AddTask([self = static_cast<SmpPhysicsFeature*>(a_self), index] { self->crowdHairParts.SetNow(TestBench::GetCrowd(), index); });
		});
	FEATURE_COMMAND(SmpPhysics::CrowdWearCommands::kRestoreHairParts, "Put back the hairstyle every base had before setTestCrowdHairPart changed it, and refresh the characters standing. Read the outcome from testCrowdReport.",
		[](Feature* a_self, const json&) {
			if (auto* task = SKSE::GetTaskInterface())
				task->AddTask([self = static_cast<SmpPhysicsFeature*>(a_self)] { self->crowdHairParts.RestoreNow(TestBench::GetCrowd()); });
		});
	FEATURE_QUERY("testCrowdHairParts", "List the hairstyles (hair head parts) the test crowd can be given, with their index for setTestCrowdHairPart, and which one was given last (given is -1 for none). Args: filter (string, case-insensitive part of the name, default none), limit (number, default 100).",
		[](const Feature* a_self, const json& a_args) -> json {
			json result;
			result["given"] = static_cast<const SmpPhysicsFeature*>(a_self)->crowdHairParts.WornIndex();
			result["parts"] = TestBench::ItemRows(SmpPhysics::CrowdHairParts::Names(), SmpPhysics::CrowdHairParts::Parts(), a_args);
			return result;
		});
	FEATURE_COMMAND(SmpPhysics::CrowdWearCommands::kTakeOffWig, "Take the wig off every test character standing now, and on the player while stripTestCrowd's includePlayer is on, so their own hair shows again; later spawns wear their own too. Read the outcome from testCrowdReport.",
		[](Feature* a_self, const json&) { static_cast<SmpPhysicsFeature*>(a_self)->TakeOffCrowdWigs(); });
	FEATURE_QUERY("testCrowdWigs", "List the wigs the test crowd can wear, with their index for setTestCrowdWig, and which one was worn last (worn is -1 for none). Args: filter (string, case-insensitive part of the name, default none), limit (number, default 100).",
		[](const Feature* a_self, const json& a_args) -> json {
			json result;
			result["worn"] = static_cast<const SmpPhysicsFeature*>(a_self)->crowdWigs.WornIndex();
			result["wigs"] = TestBench::ItemRows(SmpPhysics::CrowdWigs::WigNames(), SmpPhysics::CrowdWigs::WigForms(), a_args);
			return result;
		});
	FEATURE_COMMAND("restoreTestCrowdHairColors", "Put back the natural hair colour of every base setTestCrowdHairColor changed, so each test character can be compared with its own colour again, and refresh the characters standing now. Read the outcome from testCrowdReport.",
		[](Feature* a_self, const json&) {
			if (auto* task = SKSE::GetTaskInterface()) {
				task->AddTask([self = static_cast<SmpPhysicsFeature*>(a_self)] {
					self->crowdWigs.RestoreNaturalColorsNow(TestBench::GetCrowd());
				});
			}
		});
	FEATURE_QUERY("testCrowdBakedHair", "Report, per standing test character, each hair head-part node of its base: the editor ID, whether the actor's 3D has that node, and whether the node is hidden. Use it to check that baked hair is hidden under the wigs; a head part without an editor ID is listed as (unnamed).",
		[](const Feature*, const json&) -> json {
			json rows = json::array();
			for (const RE::ObjectRefHandle& handle : TestBench::GetCrowd().Standing()) {
				auto reference = handle.get();
				auto* actor = reference ? reference->As<RE::Actor>() : nullptr;
				if (!actor)
					continue;
				json nodes = json::array();
				for (const SmpPhysics::BakedHairNode& node : SmpPhysics::BakedHairNodes(*actor))
					nodes.push_back({ { "editorId", node.editorId }, { "found", node.found }, { "hidden", node.hidden } });
				const char* name = actor->GetName();
				rows.push_back({ { "actorFormID", actor->GetFormID() }, { "name", name && *name ? name : "unnamed" }, { "nodes", std::move(nodes) } });
			}
			return rows;
		});
	FEATURE_QUERY("poseCheck", "Per claim, how far the simulated hair bones are from where the animation alone would put them (the bone's rest pose carried by its tree's current root): maxSolvedFromRest and meanSolvedFromRest in game units, zero while the hair hangs at rest, maxSolvedFromSag and meanSolvedFromSag, the same against where the claim predicted the rest would settle under gravity (see collisionAudit's retargetSagMaxMove), and maxSolvedFromNode, how far the solver pose is from the engine node, which is the animation pose until the solver writes back. Args: actorFormID (number, only that actor's claims).",
		[](const Feature* a_self, const json& a_args) -> json { return static_cast<const SmpPhysicsFeature*>(a_self)->PoseCheckJson(a_args); });
	FEATURE_COMMAND("placeCrowdHairAtHand", "Move a test character so one strand of its claimed hair lies in the middle of the cast HIGGS makes from a player hand's palm along the palm normal, so a grip squeezed on that hand (for example through an injected OpenVR controller state) has hair to take. Needs the VR hand nodes. Args: hand (\"left\" or \"right\", default right), index (which test character, default 0), away (number, game units to hold the hair off the cast axis, sideways, default 0). Read the outcome from testCrowdReport.",
		[](Feature* a_self, const json& a_args) { static_cast<SmpPhysicsFeature*>(a_self)->PlaceCrowdHairAtHand(a_args); });
	FEATURE_QUERY("skinProbe", "Report a skinned mesh's NiSkinInstance (matrix counts, frame id, the engine's CPU copies of the bone matrices) next to the matrices the skinning shader would build from the bones' world transforms and skinToBone, for the first few bones. Args: actorFormID (number), mesh (string), bones (number, default 3).",
		[](const Feature*, const json& a_args) -> json { return SmpPhysicsFeature::SkinProbeJson(a_args); });
	FEATURE_COMMAND("holdStrand", "Hold one strand of a claimed actor's hair toward a fixed world point, as a closed hand would, so the pin can be checked on the CPU and GPU solvers without a headset. Args: actorFormID (number), token (number, the claim to hold when the actor has several), count (number of chains to hold, default 1), bone (rig bone index to hold first; otherwise the dynamic bones farthest from the bone their chain hangs from, one per chain), offset (array of three numbers, world units from that bone's current position, or from the nearest cloth of a cape that a clothStatus query has sampled, default 15 along +X), enabled (bool, false releases). Read heldStrands in the status query.",
		[](Feature* a_self, const json& a_args) { static_cast<SmpPhysicsFeature*>(a_self)->SetStrandProbe(a_args); });
	FEATURE_QUERY("claimTally", "How many meshes hdtSMP64 offered this feature since the last claimTallyReset, by mesh kind (attempts, accepts, declines), how many distinct (actor, file) pairs ended taken or declined, and the decline reasons ranked by the pairs they hold back, each with its first full text, its split by kind and a few example files, plus every physics file's own counts. Quoted names and numbers in a reason are folded together so one cause is one row; pairs are counted by their latest outcome, so a retry does not inflate them.",
		[](const Feature* a_self, const json&) -> json { return static_cast<const SmpPhysicsFeature*>(a_self)->ClaimTallyJson(); });
	FEATURE_COMMAND("setCollisionOverride", "Debugging switch: stop one piece of a rig colliding with a surface or with the body proxies, then run reevaluatePlayer (or reevaluate) to rebuild the claims with it. Args: piece (string, a triangle shape's name such as Skirtpart1, whose bones' spheres are affected), target (string, a surface's name, or \"colliders\" for every body proxy), off (bool, default true; false restores the pair). The active switches are listed under collisionOverrides in status.",
		[](Feature* a_self, const json& a_args) { static_cast<SmpPhysicsFeature*>(a_self)->SetCollisionOverride(a_args.value("piece", std::string{}), a_args.value("target", std::string{}), a_args.value("off", true)); });
	FEATURE_COMMAND("setClothShape", "Add or remove a mesh name from the vertex-cloth overrides, with args shape (string) and enabled (bool, default true).",
		[](Feature* a_self, const json& a_args) { static_cast<SmpPhysicsFeature*>(a_self)->SetClothShape(a_args.value("shape", std::string{}), a_args.value("enabled", true)); });
	FEATURE_COMMAND("setClothDraw", "Draw vertex cloth from its simulated particles or from the bone cloth, with arg enabled (bool, default true); the simulation keeps running either way.",
		[](Feature* a_self, const json& a_args) { static_cast<SmpPhysicsFeature*>(a_self)->SetClothDraw(a_args.value("enabled", true)); });
	FEATURE_COMMAND("clearClothShapes", "Remove every vertex-cloth shape override so only the cloth meshes the physics XML names run cloth.",
		[](Feature* a_self, const json&) { static_cast<SmpPhysicsFeature*>(a_self)->ClearClothShapes(); });
	FEATURE_QUERY("clothStatus", "Report the vertex-cloth mode, solver availability, shape overrides, and each cloth instance's counts, bounds, top speed and health.",
		[](const Feature* a_self, const json&) -> json { return const_cast<SmpPhysicsFeature*>(static_cast<const SmpPhysicsFeature*>(a_self))->ClothStatusJson(); });
	FEATURE_COMMAND("clearCollisionOverrides", "Remove every setCollisionOverride switch; run reevaluatePlayer afterwards.",
		[](Feature* a_self, const json&) { static_cast<SmpPhysicsFeature*>(a_self)->SetCollisionOverride({}, {}, false); });
	FEATURE_QUERY("crowdWigTints", "For each test character, or the actor named by actorFormID, the hair-tinted shaders on its 3D and the colour each holds now, so a wig that ignores the hair colour can be told from one that took it.",
		[](const Feature* a_self, const json& a_args) -> json { return static_cast<const SmpPhysicsFeature*>(a_self)->CrowdWigTints(a_args.value("actorFormID", 0u)); });
	FEATURE_COMMAND("nifPhysicsProbe", "Prototype: read the leading bytes of every body armor's and cloak's models on a worker thread and look for hdtSMP64's physics extra data, to time a scan that does not dress anyone. Read the outcome from nifPhysicsProbeResult.",
		[](Feature*, const json&) { NifProbe::Start(); });
	FEATURE_QUERY("nifPhysicsProbeResult", "The nifPhysicsProbe outcome: running, armors done of total, models read and missing, bytes read, elapsed milliseconds and milliseconds per model, and the models whose header names the physics extra data with the xml paths it holds.",
		[](const Feature*, const json&) -> json { return NifProbe::Result(); });
	FEATURE_QUERY("xmlAudit", "After nifPhysicsProbe has finished: the loose physics xml files that no model or defaultBBPs.xml entry names (orphans) and the names with no loose file (dangling; a file packed in an archive shows here too).",
		[](const Feature*, const json&) -> json { return NifProbe::XmlAuditResult(); });
	FEATURE_QUERY("findPhysicsFile", "After nifPhysicsProbe has finished: the armors, cloaks, wigs and head parts whose models name a physics file containing the text. Args: file (string, part of the path in any case with either slash). Each match has its name, form ID, model, matching files and its index in testCrowdArmors and testCrowdCloaks (-1 when it is not in that list).",
		[](const Feature*, const json& a_args) -> json { return FindPhysicsFile(a_args.value("file", std::string{})); });
	FEATURE_COMMAND("hairLookRank", "Prototype: rank the hair-slot armors by how closely their shape matches one hair. Args: actorFormID (number, an NPC whose own hair is the target) or model (string, a path under Meshes) or name (string, part of a hair-slot armor's name); sex (0 male, 1 female), filter (string, part of a candidate's name), physicsOnly (bool, default true once nifPhysicsProbe has run), budgetMs (number, default 3000), top (number, default 10). Shapes are loaded once and kept, so repeat while hairLookResult says pending. Read the outcome from hairLookResult.",
		[](Feature* a_self, const json& a_args) {
			json args = a_args;
			if (!args.contains("actorFormID") && !args.contains("model") && !args.contains("name") && !args.contains("headPart")) {
				const std::uint32_t target = static_cast<SmpPhysicsFeature*>(a_self)->HairTargetState().formID;
				args["actorFormID"] = target ? target : kPlayerFormID;
			}
			if (args.contains("actorFormID") && !args.contains("wigFormID")) {
				if (auto* actor = RE::TESForm::LookupByID<RE::Actor>(args["actorFormID"].get<std::uint32_t>()))
					args["wigFormID"] = static_cast<SmpPhysicsFeature*>(a_self)->crowdWigs.NaturalWig(*actor);
			}
			HairLook::Rank(args);
		});
	FEATURE_QUERY("hairTarget", "The character whose hair is matched and swapped: formId (0 for the player), text, status while the wigs are being ranked, which sources exist (hasConsole for a prid selection, hasCrosshair) whether one is pinned, and wearing: its hair head part with the mesh that stands for it and each worn armor in a hair or head slot; detail and physics: the hover text.",
		[](const Feature* a_self, const json&) -> json {
			auto* self = const_cast<SmpPhysicsFeature*>(static_cast<const SmpPhysicsFeature*>(a_self));
			const SmpPhysics::HairTargetView view = self->HairTargetState(true);
			json result = HairTargetJson(view);
			result["physics"] = view.matchedModel.empty() ? std::string() : self->FilesStatsText(NifProbe::XmlPathsOfModel(view.matchedModel));
			return result;
		});
	FEATURE_COMMAND("setHairTarget", "Choose whose hair is matched and swapped. Args: source (string: player, console for the reference selected with prid, crosshair for the character last looked at, or auto to let the console selection set it again, else the player) or actorFormID (number, one character; wins over source).",
		[](Feature* a_self, const json& a_args) {
			auto* self = static_cast<SmpPhysicsFeature*>(a_self);
			if (a_args.contains("actorFormID")) {
				const auto formID = a_args["actorFormID"].get<std::uint32_t>();
				auto* actor = RE::TESForm::LookupByID<RE::Actor>(formID);
				if (actor)
					self->PinHairTargetActor(actor->IsPlayerRef() ? 0 : formID);
				else
					logger::warn("{} setHairTarget: {:08X} is not a character", kLogPrefix, formID);
				return;
			}
			const std::string source = a_args.value("source", std::string{ "auto" });
			if (source == "auto")
				self->UnpinHairTarget();
			else if (source == "player")
				self->PinHairTarget(SmpPhysics::HairTargetSource::Player);
			else if (source == "console")
				self->PinHairTarget(SmpPhysics::HairTargetSource::Console);
			else if (source == "crosshair")
				self->PinHairTarget(SmpPhysics::HairTargetSource::Crosshair);
		});
	FEATURE_COMMAND("wearOnTarget", "Put an armor, cloak or wig on the target alone. Args: item (string: armor, cloak or wig; default wig), name (string, case-insensitive part of an entry of that kind's list, testCrowdArmors, testCrowdCloaks or testCrowdWigs; the first match is worn) or index (number, an entry of that list).",
		[](Feature* a_self, const json& a_args) {
			const SmpPhysics::TargetItem item = TargetItemFromArgs(a_args);
			static_cast<SmpPhysicsFeature*>(a_self)->WearOnTarget(item, TestBench::ItemIndexFromArgs(a_args, TargetItemNames(item)));
		});
	FEATURE_COMMAND("setTargetHairColor", "Set the hair target's hair colour; a worn wig takes it, and every character made from the same base changes too. Args: color (string: a name from testCrowdHairColors or a colour form ID; empty puts its own back).",
		[](Feature* a_self, const json& a_args) { static_cast<SmpPhysicsFeature*>(a_self)->ApplyTargetHairColor(a_args.value("color", std::string{})); });
	FEATURE_COMMAND("restoreTarget", "Take an armor, cloak or wig off the target and put back what it wore; a wig shows its own hair again. Args: item (string: armor, cloak or wig; default wig).",
		[](Feature* a_self, const json& a_args) { static_cast<SmpPhysicsFeature*>(a_self)->RestoreTarget(TargetItemFromArgs(a_args)); });
	FEATURE_QUERY("hairLookResult", "The outcome of the last hairLookRank: the target's shape, then the closest hairs with their chamfer distance (game units, lower is closer), the share of the shape farther than 15 units from the other (coverage), voxel overlap, bounding box overlap and area ratio.",
		[](const Feature*, const json&) -> json { return HairLook::Result(); });
	FEATURE_QUERY("islandSizes", "How the rigid solver's islands split by constraint count in the last buffer build: islands and constraints per size bucket (1, 2-4, 5-8, 9-16, 17-32, 33-64, 65 or more), the island total, the largest island's constraints and the most colour classes one takes. Shows which solve kernel suits the islands.",
		[](const Feature* a_self, const json&) -> json { return static_cast<const SmpPhysicsFeature*>(a_self)->IslandSizesJson(); });
	FEATURE_QUERY("physicsHealth", "After nifPhysicsProbe has finished: each armor, cloak and wig the scan found physics files for, with the worst health among them (working, repaired or broken), the files, the hover stats the lists show and, for those not working, the report a mod author would be sent; what colours the Test crowd lists.",
		[](const Feature* a_self, const json&) -> json { return const_cast<SmpPhysicsFeature*>(static_cast<const SmpPhysicsFeature*>(a_self))->PhysicsHealthJson(); });
	FEATURE_COMMAND("claimTallyReset", "Clear the claim tally, then run reevaluate to count every actor's meshes again.",
		[](Feature* a_self, const json&) { static_cast<SmpPhysicsFeature*>(a_self)->ResetClaimTally(); });
	FEATURE_COMMAND("pinWindClock", "Hold the gust clock at one value so every gust is at the same phase, for comparing wind runs; the wind query's clock shows it. Args: clock (number, seconds from 0; leave out or pass a negative number to let it run again).",
		[](Feature* a_self, const json& a_args) { static_cast<SmpPhysicsFeature*>(a_self)->windClockPin = a_args.value("clock", -1.0f); });
	FEATURE_COMMAND("reevaluate", "Ask hdtSMP64 to re-run claiming for every loaded actor, so the current settings take effect.",
		[](Feature* a_self, const json&) { static_cast<SmpPhysicsFeature*>(a_self)->ReevaluateAllActors(); });
	FEATURE_COMMAND("setClaimEnabled", "Switch one actor's physics file off or on for testing: off, this feature declines the file for that actor and hdtSMP64 is asked to simulate it, so the same hair can be compared in both solvers; the settings menu lists the same switches. Args: actorFormID (number), file (string, the physics file as status lists it, compared without regard to case), enabled (bool, default true).",
		[](Feature* a_self, const json& a_args) { static_cast<SmpPhysicsFeature*>(a_self)->SetClaimEnabled(a_args.value("actorFormID", 0u), a_args.value("file", std::string{}), a_args.value("enabled", true)); });
	FEATURE_COMMAND("addClaimOverride", "Save a rule that keeps one physics file with hdtSMP64, as the settings menu's Always CPU buttons do, and write Overrides.json. Args: actorFormID (number, the actor whose file it is), file (string, as status lists it), scope (string, \"baseForm\" for that actor's character type or \"physicsFile\" for every character; default physicsFile).",
		[](Feature* a_self, const json& a_args) {
			auto* self = static_cast<SmpPhysicsFeature*>(a_self);
			const bool baseForm = a_args.value("scope", std::string("physicsFile")) == "baseForm";
			if (self->AddOverride(a_args.value("actorFormID", 0u), a_args.value("file", std::string{}), baseForm ? OverrideScope::BaseForm : OverrideScope::PhysicsFile))
				PluginSettings::SaveOverrides(*self);
		});
	FEATURE_COMMAND("removeClaimOverride", "Drop the saved rule at this index of the claimOverrides query and write Overrides.json. Args: index (number).",
		[](Feature* a_self, const json& a_args) {
			auto* self = static_cast<SmpPhysicsFeature*>(a_self);
			if (self->RemoveOverride(a_args.value("index", std::size_t{ 0 })))
				PluginSettings::SaveOverrides(*self);
		});
	FEATURE_QUERY("claimOverrides", "The saved rules that keep physics files with hdtSMP64, in the order removeClaimOverride counts them.",
		[](const Feature* a_self, const json&) -> json {
			json result = json::object();
			result["rules"] = static_cast<const SmpPhysicsFeature*>(a_self)->GetOverrideLines();
			return result;
		});
	FEATURE_COMMAND("reevaluatePlayer", "Ask hdtSMP64 to re-run claiming for the player only.",
		[](Feature* a_self, const json&) { static_cast<SmpPhysicsFeature*>(a_self)->ReevaluatePlayer(); });
	FEATURE_QUERY("kinematicCheck", "Measure, for a claimed mesh, how far the engine's skinning matrices for the bones the solver does not simulate are from matrices rebuilt from the world poses recorded when the solver stepped: engineVsStepPoseMax near float rounding means those bones could be built once per frame after the solver step. Call with arm true, move the actor or camera for a few seconds, then call with arm false to read samples, staticBones, engineVsBindPoseMax, engineVsStepPoseMax and stepVsBindTranslationMax. Args: actorFormID (number), mesh (string), arm (boolean).",
		[](const Feature* a_self, const json& a_args) -> json { return static_cast<const SmpPhysicsFeature*>(a_self)->KinematicCheckJson(a_args); });
	FEATURE_QUERY("skinPaletteCheck", "Compare the skinning matrices bound for a claimed mesh with the engine's own, bone by bone: bones the solver does not simulate must match exactly, simulated bones should differ only by the solver's newer pose. Each call requests a fresh capture and answers with the one the previous call requested. Args: actorFormID (number), mesh (string).",
		[](const Feature* a_self, const json& a_args) -> json { return static_cast<const SmpPhysicsFeature*>(a_self)->SkinPaletteCheckJson(a_args); });
	FEATURE_QUERY("collisionAudit", "Report, on demand, the collision proxies this feature built for an actor: per claim, how many spheres it has and how many of those start inside a collider and are exempt from it, then every collider's type, its driver node, its radius, whether it was fitted to the worn meshes or left at a default, and how many skinned body vertices the fit used; per claim, spheresBehindFace counts the spheres whose centre sits behind the nearest one-sided armor face by more than the allowance and skin, deepestBehindFace is the deepest of them, retargetedJoints, retargetMaxAngle, retargetMaxBoneMove and retargetSagMaxMove say how far draping a cape onto the body turned its rest, and spheresInsideShell (with insideShellBones per hair bone) counts the spheres now inside a worn shell by the drape's own measure, the distance straight out from the body axis to the face the hair would exit through, so the two agree when the hair settled where the retarget predicted; spheresBehindOutwardFace how many of those faces point away from the body axis (an outer plate rather than an inner lining), behindFaceDepthBuckets counts them at up to 1, 2, 4, 8, 16 and more units behind, behindFaceBones counts them per hair bone, behindFaceSurfaces counts them per surface as [outward-facing, inward-facing] lists over the same depth buckets, and behindBySphere lists each sphere's distance behind its nearest face, so a run before and after a pull shows which spheres ended up under the armor; every posed collision surface adds its triangle count, margin, penetration allowances and world-space bounds next to the head driver. Args: actorFormID (number), optionally with hairMesh and targetMesh together, which also measures how deep the hair mesh sinks into the target mesh, skinning both with the nodes' current world transforms so hdtSMP64-driven and claimed hair can be compared, with the GPU solver's pose for the bones it moves unless pose is \"engine\"; overlaps true, with neither mesh given, measures every ordered pair of the claim's own shapes whose tags let them collide and lists, per pair, how many vertices of the first sit behind the second and how deep. When any hair vertex lies behind the target it also reports insideBounds (low/high corners in the head frame), insideByHeight (counts per 10 unit bucket of head-frame height) and insideByBone (the hair bones owning most of those vertices, with their mean depth).",
		[](const Feature* a_self, const json& a_args) -> json { return static_cast<const SmpPhysicsFeature*>(a_self)->CollisionAuditJson(a_args); });
	FEATURE_QUERY("surfacePoints", "List a claim's posed collision-surface vertices (default surface Colision) in world space as flat x, y, z values, for comparing the body proxy with another solver's.",
		[](const Feature* a_self, const json& a_args) -> json { return static_cast<const SmpPhysicsFeature*>(a_self)->SurfacePointsJson(a_args); });
	FEATURE_QUERY("spherePoints", "List the rig bones of an actor's claims whose name contains a substring, each with its world position and its contact spheres' world centres and radii.",
		[](const Feature* a_self, const json& a_args) -> json { return static_cast<const SmpPhysicsFeature*>(a_self)->SpherePointsJson(a_args); });
	FEATURE_QUERY("surfaceCheck", "Copy back a submitted frame's GPU collision-surface pass and compare it with the CPU reference for the same driver poses, answering with the check the previous call requested (call twice, a frame apart), reporting how many triangle and node records were compared, the largest component error of each and how many records, node boxes and node topologies differ; no mismatches and a zero error means the GPU pass reproduces the reference exactly up to float rounding, and the check needs a submitted frame with the GPU backend active.",
		[](const Feature* a_self, const json&) -> json { return static_cast<const SmpPhysicsFeature*>(a_self)->SurfaceCheckJson(); });
}

void SmpPhysicsFeature::OnDeferredGeometryEnd()
{
	if (!settings.Enabled || !linked.load(std::memory_order_acquire))
		return;

	debugLines.Render();
}

void SmpPhysicsFeature::OnBoneMatricesUploaded(RE::NiSkinInstance* a_skin)
{
	gpuSkinning.Apply(a_skin);
}

namespace
{
	struct PoseSample
	{
		std::string name;
		RE::NiPoint3 local;
		float bendDeg;
		RE::NiPoint3 world;
		float rotation[9];
	};

	/** @return False when the actor or the reference node is not loaded; a_referenceWorld is the reference node's world position. */
	bool CollectPose(RE::FormID a_formID, const std::string& a_prefix, const std::string& a_referenceName, RE::NiPoint3& a_referenceWorld, std::vector<PoseSample>& a_out, const std::vector<std::string>& a_extraNames = {})
	{
		auto* actor = a_formID ? RE::TESForm::LookupByID<RE::Actor>(a_formID) : nullptr;
		auto* root = actor ? actor->Get3D() : nullptr;
		auto* reference = root ? root->GetObjectByName(RE::BSFixedString(a_referenceName)) : nullptr;
		if (!reference)
			return false;

		const auto& r = reference->world.rotate.entry;
		a_referenceWorld = reference->world.translate;
		std::function<void(RE::NiAVObject*)> visit = [&](RE::NiAVObject* a_node) {
			if (!a_node)
				return;
			const bool extra = std::ranges::any_of(a_extraNames, [&](const std::string& a_name) { return Util::IEquals(a_node->name.c_str(), a_name); });
			if (extra || (!a_prefix.empty() && a_node->name.size() >= a_prefix.size() && _strnicmp(a_node->name.c_str(), a_prefix.c_str(), a_prefix.size()) == 0)) {
				const auto& c = a_node->world.rotate.entry;
				float trace = 0.0f;
				for (int i = 0; i < 3; ++i)
					for (int k = 0; k < 3; ++k)
						trace += r[k][i] * c[k][i];
				const RE::NiPoint3 d = a_node->world.translate - a_referenceWorld;
				a_out.push_back({ a_node->name.c_str(),
					{ r[0][0] * d.x + r[0][1] * d.y + r[0][2] * d.z, r[1][0] * d.x + r[1][1] * d.y + r[1][2] * d.z, r[2][0] * d.x + r[2][1] * d.y + r[2][2] * d.z },
					std::acos(std::clamp((trace - 1.0f) * 0.5f, -1.0f, 1.0f)) * kDegreesPerRadian,
					a_node->world.translate,
					{ c[0][0], c[0][1], c[0][2], c[1][0], c[1][1], c[1][2], c[2][0], c[2][1], c[2][2] } });
			}
			if (auto* node = a_node->AsNode()) {
				for (auto& child : node->GetChildren())
					visit(child.get());
			}
		};
		visit(root);
		return true;
	}
}

json SmpPhysicsFeature::SampleBonesJson(const json& a_args)
{
	RE::NiPoint3 referenceWorld;
	std::vector<PoseSample> samples;
	if (!CollectPose(a_args.value("actorFormID", 0u), a_args.value("prefix", std::string{}), a_args.value("reference", std::string(SmpPhysics::kHeadBoneName)), referenceWorld, samples))
		return { { "error", "actor or reference node not loaded" } };

	json bones = json::array();
	for (const auto& sample : samples)
		bones.push_back({ { "name", sample.name }, { "bendDeg", sample.bendDeg }, { "x", sample.local.x }, { "y", sample.local.y }, { "z", sample.local.z } });
	return { { "bones", bones } };
}

void SmpPhysicsFeature::StartBoneRecording(const json& a_args)
{
	const std::scoped_lock lock(recordingMutex);
	recording = {};
	recording.actorFormID = a_args.value("actorFormID", 0u);
	recording.prefix = a_args.value("prefix", std::string{});
	recording.framesRemaining = std::clamp(a_args.value("frames", kDefaultRecordFrames), 1, kMaxRecordFrames);
	recording.world = a_args.value("world", false);
	recording.joints = a_args.value("joints", false);
	recording.jointFilter = a_args.value("jointFilter", std::string{});
	recording.extraNodes = a_args.value("extraNodes", std::vector<std::string>{});
	recording.active = true;
}

void SmpPhysicsFeature::RecordBoneFrame()
{
	const std::scoped_lock lock(recordingMutex);
	if (!recording.active)
		return;

	RE::NiPoint3 referenceWorld;
	std::vector<PoseSample> samples;
	if (CollectPose(recording.actorFormID, recording.prefix, SmpPhysics::kHeadBoneName, referenceWorld, samples, recording.extraNodes)) {
		if (recording.names.empty()) {
			for (const auto& sample : samples)
				recording.names.push_back(sample.name);
		}
		const float frameDelta = globals::game::deltaTime ? *globals::game::deltaTime : RE::GetSecondsSinceLastFrame();
		recording.elapsedSeconds += frameDelta;
		json bones = json::array();
		for (const auto& sample : samples)
			bones.push_back({ sample.local.x, sample.local.y, sample.local.z });
		json frame = { { "t", recording.elapsedSeconds }, { "dt", frameDelta }, { "head", { referenceWorld.x, referenceWorld.y, referenceWorld.z } }, { "bones", bones } };
		if (recording.world) {
			json world = json::array();
			for (const auto& sample : samples) {
				world.push_back({ sample.world.x, sample.world.y, sample.world.z });
				for (const float value : sample.rotation)
					world.back().push_back(value);
			}
			frame["world"] = std::move(world);
		}
		if (recording.joints)
			RecordJointFrame(frame);
		recording.frames.push_back(std::move(frame));
	}
	if (--recording.framesRemaining <= 0)
		recording.active = false;
}

void SmpPhysicsFeature::RecordJointFrame(json& a_frame)
{
	const std::scoped_lock lock(stateMutex);
	const Claim* claim = nullptr;
	for (const auto& [token, candidate] : claims) {
		if (candidate.actorFormID == recording.actorFormID && candidate.parsed && candidate.restPose.size() == candidate.nodes.size() &&
			candidate.physicsFile.find(recording.jointFilter) != std::string::npos && candidate.dynamicBoneCount > 0) {
			claim = &candidate;
			break;
		}
	}
	if (!claim)
		return;
	const SmpPhysics::SmpRig& rig = claim->parsed->rig;
	if (recording.jointToken != claim->token) {
		recording.jointToken = claim->token;
		recording.jointFrames.clear();
		json names = json::array(), parents = json::array(), lower = json::array(), upper = json::array();
		for (std::size_t index = 0; index < rig.joints.size(); ++index) {
			const SmpPhysics::RigJoint& joint = rig.joints[index];
			if (rig.bones[static_cast<std::size_t>(joint.child)].kinematic)
				continue;
			recording.jointFrames.emplace_back(index, SmpPhysics::ResolveJointFrames(joint, claim->restPose[static_cast<std::size_t>(joint.child)], claim->restPose[static_cast<std::size_t>(joint.parent)]));
			names.push_back(rig.bones[static_cast<std::size_t>(joint.child)].name);
			parents.push_back(rig.bones[static_cast<std::size_t>(joint.parent)].name);
			lower.push_back({ joint.angularLower.x, joint.angularLower.y, joint.angularLower.z });
			upper.push_back({ joint.angularUpper.x, joint.angularUpper.y, joint.angularUpper.z });
		}
		recording.jointInfo = { { "file", claim->physicsFile }, { "child", names }, { "parent", parents }, { "lower", lower }, { "upper", upper } };
	}
	json angles = json::array();
	for (const auto& [index, frames] : recording.jointFrames) {
		const SmpPhysics::RigJoint& joint = rig.joints[index];
		const SmpPhysics::Transform parent = claim->BoneWorld(static_cast<std::size_t>(joint.parent));
		const SmpPhysics::Transform child = claim->BoneWorld(static_cast<std::size_t>(joint.child));
		const SmpPhysics::Quat jointRotation = parent.rotation * frames.frameB.rotation;
		const SmpPhysics::Vec3 euler = SmpPhysics::ToEulerXYZ(SmpPhysics::Conjugate(jointRotation) * child.rotation * frames.frameA.rotation);
		angles.push_back({ euler.x, euler.y, euler.z });
	}
	a_frame["joints"] = std::move(angles);
}

json SmpPhysicsFeature::RecordedBonesJson() const
{
	const std::scoped_lock lock(recordingMutex);
	return { { "active", recording.active }, { "frameCount", recording.frames.size() }, { "names", recording.names }, { "jointInfo", recording.jointInfo }, { "frames", recording.frames } };
}

json SmpPhysicsFeature::SolverBonesJson(const json& a_args) const
{
	const RE::FormID only = a_args.value("actorFormID", 0u);
	json claimRows = json::array();
	const std::scoped_lock lock(stateMutex);
	for (const auto& entry : claims) {
		const Claim& claim = entry.second;
		if (!claim.parsed || (only != 0 && claim.actorFormID != only))
			continue;
		const SmpPhysics::SmpRig& rig = claim.parsed->rig;
		json bones = json::array();
		for (std::size_t index = 0; index < rig.bones.size(); ++index) {
			if (rig.bones[index].kinematic)
				continue;
			json row = { { "bone", index }, { "name", rig.bones[index].name } };
			if (index < claim.gpuLastBones.size()) {
				const SmpPhysics::Transform& pose = claim.gpuLastBones[index];
				const bool finite = SmpPhysics::IsFiniteTransform(pose);
				const float distance = SmpPhysics::Length(pose.translation);
				row["finite"] = finite;
				row["local"] = { pose.translation.x, pose.translation.y, pose.translation.z };
				row["distance"] = distance;
				if (index < claim.boneReach.size())
					row["exceedsReach"] = !finite || distance > claim.boneReach[index];
			}
			if (index < claim.boneReach.size())
				row["reach"] = claim.boneReach[index];
			bones.push_back(std::move(row));
		}
		claimRows.push_back({ { "token", entry.first }, { "actorFormID", claim.actorFormID }, { "file", claim.physicsFile },
			{ "gpuRegistered", claim.gpuRegistered }, { "hasPose", claim.gpuLastBones.size() == rig.bones.size() },
			{ "bones", std::move(bones) } });
	}
	return { { "claims", std::move(claimRows) } };
}

json SmpPhysicsFeature::BuildStatusJson() const
{
	json result;
	{
		const std::scoped_lock lock(stateMutex);
		result["linked"] = linked.load(std::memory_order_relaxed);
		result["interfaceVersion"] = { interfaceVersion.major, interfaceVersion.minor, interfaceVersion.patch };
		result["enabled"] = settings.Enabled;
		result["claimCount"] = claims.size();
		result["externalColliderSlots"] = SmpPhysics::kExternalColliderSlots;
		json overrides = json::array();
		for (const SmpPhysics::CollisionOverride& override : collisionOverrides)
			overrides.push_back({ { "piece", override.piece }, { "target", override.target } });
		result["collisionOverrides"] = std::move(overrides);
		result["simulationBudget"] = settings.MaxSimulatedClaims;
		result["culledByBudget"] = std::count_if(claims.begin(), claims.end(), [](const auto& a_entry) { return a_entry.second.culledByBudget; });
		result["culledOffscreen"] = std::count_if(claims.begin(), claims.end(), [](const auto& a_entry) { return a_entry.second.culledOffscreen; });
		result["totalStepMicroseconds"] = totalStepMicroseconds;
		result["gpuAvailable"] = gpuSolver.Available();
		result["gpuClaimCount"] = gpuSolver.ClaimCount();
		result["gpuRigidClaimCount"] = gpuSolver.Rigid().ClaimCount();
		const SmpPhysics::GpuSolver::ContactWork work = gpuSolver.Work();
		{
			const SmpPhysics::GpuRig::CullSummary cull = gpuSolver.CullStats();
			result["gpuCull"] = { { "skipBones", cull.bones[0] }, { "emptyBones", cull.bones[1] }, { "workBones", cull.bones[2] }, { "skipSpheres", cull.spheres[0] },
				{ "emptySpheres", cull.spheres[1] }, { "workSpheres", cull.spheres[2] }, { "workBonesReachingWorld", cull.worldBones } };
		}
		result["gpuContactWork"] = { { "spheres", work.spheres }, { "clothVertices", work.clothVertices }, { "clothTriangles", work.clothTriangles }, { "clothBoneEntries", work.clothBoneEntries }, { "worldTriangles", work.worldTriangles } };
		result["worldFeed"] = worldFeedReport;
		result["gpuRigidAvailable"] = gpuSolver.Rigid().Available();
		result["heldStrands"] = HeldStrandsJson();
		result["grip"] = GripReportJson();
		result["gpuSurfacePrep"] = SurfacePrepJson(gpuSolver.SurfacePrep());
		if (!gpuSolver.Available())
			result["gpuUnavailableReason"] = gpuSolver.UnavailableReason();
		result["wind"] = { { "outdoors", windOutdoors }, { "strength", settings.WindStrength }, { "clock", windClock } };
		{
			const SmpPhysics::DebugLines::Stats lineStats = debugLines.GetStats();
			result["debugLines"] = { { "requested", lineStats.requested }, { "drawn", lineStats.drawn }, { "stateFailures", lineStats.stateFailures }, { "failed", lineStats.failed },
				{ "developerMode", globals::state->IsDeveloperMode() } };
		}
		result["gpuSkinning"] = { { "enabled", settings.GpuSkinning }, { "skinInstances", gpuSkinning.SkinCount() }, { "appliedSinceLastStatus", gpuSkinning.TakeAppliedCount() }, { "batched", settings.BatchSkinPalette }, { "batchedSkinInstances", gpuSkinning.BatchedSkinCount() } };
		{
			const SmpPhysics::ContextLock::Stats lockStats = SmpPhysics::ContextLock::GetStats();
			result["rendererLock"] = { { "installed", SmpPhysics::ContextLock::Configured() }, { "acquired", lockStats.acquired }, { "busy", lockStats.busy }, { "unlocked", lockStats.unlocked } };
		}

		result["claims"] = json::array();
		gpuSolver.RequestContactStats();
		const auto contactStats = gpuSolver.ContactStats();
		for (const auto& entry : claims) {
			const Claim& claim = entry.second;
			json contacts = { { "touching", 0 }, { "meanDepth", 0.0f }, { "maxDepth", 0.0f } };
			for (const auto& stat : contactStats) {
				if (stat.token == entry.first)
					contacts = { { "touching", stat.touching }, { "meanDepth", stat.meanDepth }, { "maxDepth", stat.maxDepth }, { "bones", stat.bones },
						{ "detail", [&stat]() { json rows = json::array(); for (std::size_t i = 0; i < stat.contacts.size(); ++i) { const auto& contact = stat.contacts[i]; rows.push_back({ { "bone", stat.bones[i] }, { "depth", contact.depth }, { "deepest", contact.deepest }, { "collider", contact.collider }, { "normal", { contact.normal[0], contact.normal[1], contact.normal[2] } }, { "position", { contact.position[0], contact.position[1], contact.position[2] } } }); } return rows; }() } };
			}
			result["claims"].push_back({ { "token", entry.first },
				{ "contacts", contacts },
				{ "boneSpheres", [&claim]() { json counts = json::array(); for (const auto& list : claim.spheres) counts.push_back(list.size()); return counts; }() },
				{ "actorFormID", claim.actorFormID },
				{ "file", claim.physicsFile },
				{ "boneCount", claim.boneCount },
				{ "dynamicBoneCount", claim.dynamicBoneCount },
				{ "additionalJointCount", claim.additionalJointCount },
				{ "sphereCount", claim.sphereCount },
				{ "colliderCount", claim.colliderCount },
				{ "worldFloor", claim.floorDriver >= 0 && claim.floor.floor ? json{ claim.floor.floor->translation.x, claim.floor.floor->translation.y, claim.floor.floor->translation.z } : json() },
				{ "surfaceCount", claim.surfaces.size() },
				{ "gpuRegistered", claim.gpuRegistered },
				{ "inactive", claim.inactive },
				{ "shown", claim.shown ? json(*claim.shown) : json() },
				{ "settled", claim.settling.stopped },
				{ "groundRays", claim.groundRays },
				{ "headPart", claim.headPart },
				{ "stepMicroseconds", claim.stepMicroseconds },
				{ "windFactor", claim.windFactor },
				{ "windVector", { claim.wind.x, claim.wind.y, claim.wind.z } },
				{ "windMagnitude", SmpPhysics::Length(claim.wind) },
				{ "windTarget", claim.windTarget },
				{ "windWorldExposure", claim.windWorldExposure },
				{ "windHit", [&claim]() {
					 json hit = { { "distance", claim.windHitDistance }, { "reference", claim.windHitReference } };
					 if (auto* reference = claim.windHitReference ? RE::TESForm::LookupByID<RE::TESObjectREFR>(claim.windHitReference) : nullptr) {
						 hit["name"] = reference->GetDisplayFullName();
						 hit["baseEditorId"] = reference->GetBaseObject() ? reference->GetBaseObject()->GetFormEditorID() : "";
						 hit["formType"] = static_cast<int>(reference->GetFormType());
					 }
					 return hit;
				 }() },
				{ "windSelfExposure", claim.windSelfExposure }, { "windRayHits", claim.windRayHits }, { "actorFound", RE::TESForm::LookupByID<RE::Actor>(claim.actorFormID) != nullptr }, { "actor3DLoaded", [&claim]() { const auto* actor = RE::TESForm::LookupByID<RE::Actor>(claim.actorFormID); return actor != nullptr && actor->Is3DLoaded(); }() }, { "cameraDistance", claim.lastCameraDistance }, { "steppedFrames", claim.steppedFrames }, { "skippedByDistanceFrames", claim.skippedByDistanceFrames }, { "skippedNotReadyFrames", claim.skippedNotReadyFrames }, { "culledByBudget", claim.culledByBudget }, { "culledOffscreen", claim.culledOffscreen }, { "externalColliders", claim.externalCount }, { "externalCapsules", [&claim]() { json rows = json::array(); for (std::size_t i = 0; i < claim.externalColliders.size(); ++i) { const auto& collider = claim.externalColliders[i]; rows.push_back({ collider.segmentA.x, collider.segmentA.y, collider.segmentA.z, collider.segmentB.x, collider.segmentB.y, collider.segmentB.z, collider.radius, claim.externalOwners[i] }); } return rows; }() }, { "externalCentre", { claim.externalCentre.x, claim.externalCentre.y, claim.externalCentre.z } } });
		}

		result["declined"] = json::array();
		for (const auto& entry : declinedFiles)
			result["declined"].push_back({ { "file", entry.first }, { "reason", entry.second } });
	}
	return result;
}

SmpPhysicsFeature::UiStatus SmpPhysicsFeature::GetUiStatus() const
{
	const std::scoped_lock lock(stateMutex);
	return { linked.load(std::memory_order_relaxed), linkStatus, claims.size(), totalStepMicroseconds / kMicrosecondsPerMillisecond };
}

void SmpPhysicsFeature::ApplyCrowdHairColor(std::string a_color)
{
	if (auto* task = SKSE::GetTaskInterface())
		task->AddTask([this, color = std::move(a_color)] {
			if (color.empty())
				crowdWigs.RestoreNaturalColorsNow(TestBench::GetCrowd());
			else if (color == SmpPhysics::kCharacterColor)
				crowdWigs.RestoreNaturalColorsNow(TestBench::GetCrowd(), true);
			else
				crowdWigs.SetHairColorNow(TestBench::GetCrowd(), color);
		});
}

json SmpPhysicsFeature::CrowdWigTints(RE::FormID a_formID) const
{
	if (!a_formID)
		return SmpPhysics::CrowdWigs::TintReport(TestBench::GetCrowd().OutfitTargets());
	auto* actor = RE::TESForm::LookupByID<RE::Actor>(a_formID);
	return SmpPhysics::CrowdWigs::TintReport(actor ? std::vector<RE::Actor*>{ actor } : std::vector<RE::Actor*>{});
}

std::vector<SmpPhysicsFeature::ClaimRow> SmpPhysicsFeature::GetClaimRows() const
{
	const std::scoped_lock lock(stateMutex);
	std::vector<ClaimRow> rows;
	for (const auto& entry : claims) {
		const Claim& claim = entry.second;
		const char* state = nullptr;
		if (claim.culledByBudget)
			state = "over the simulation budget";
		else if (claim.culledOffscreen)
			state = "out of view";
		rows.push_back({ claim.actorFormID, claim.physicsFile, claim.boneCount, claim.gpuRegistered, true, entry.first, state });
	}
	for (const auto& entry : disabledClaims)
		rows.push_back(entry.second);
	return rows;
}

std::vector<std::string> SmpPhysicsFeature::GetDeclinedLines() const
{
	const std::scoped_lock lock(stateMutex);
	std::vector<std::string> lines;
	for (const auto& entry : declinedFiles) {
		if (lines.size() >= kMaxDeclinedRows)
			break;
		lines.push_back(entry.first + ": " + entry.second);
	}
	return lines;
}

std::vector<std::pair<std::string, std::string>> SmpPhysicsFeature::GetRepairReports() const
{
	std::vector<std::pair<std::string, std::string>> reports;
	for (const SmpPhysics::RepairLog::FileReport& report : repairLog.Take())
		reports.emplace_back(report.file, SmpPhysics::RepairLog::Format(report));
	return reports;
}

std::vector<SmpPhysics::Health> SmpPhysicsFeature::ItemHealths(const std::vector<std::vector<std::string>>& a_itemFiles)
{
	std::set<std::string> repaired;
	for (const SmpPhysics::RepairLog::FileReport& report : repairLog.Take())
		repaired.insert(SmpPhysics::PathKey(report.file));
	std::map<std::string, std::string> declined;
	{
		const std::scoped_lock lock(stateMutex);
		for (const auto& entry : declinedFiles)
			declined.emplace(SmpPhysics::PathKey(entry.first), entry.second);
	}

	std::map<std::string, SmpPhysics::FileHealth> byFile;
	std::vector<SmpPhysics::Health> result;
	result.reserve(a_itemFiles.size());
	for (const std::vector<std::string>& files : a_itemFiles) {
		std::vector<SmpPhysics::FileHealth> states;
		for (const std::string& file : files) {
			const std::string fileKey = SmpPhysics::PathKey(file);
			auto found = byFile.find(fileKey);
			if (found == byFile.end()) {
				const auto parsed = GetParsedRig(file);
				const auto reason = declined.find(fileKey);
				const bool parsedOk = parsed->status == SmpPhysics::ParseStatus::Ok;
				const SmpPhysics::Health health = SmpPhysics::ClassifyFile(parsedOk, parsed->reason, repaired.contains(fileKey) || !parsed->warnings.empty(), reason != declined.end() ? std::string_view(reason->second) : std::string_view{});
				found = byFile.emplace(fileKey, SmpPhysics::FileHealth{ health, !parsedOk && parsed->reason == SmpPhysics::kMissingFileReason }).first;
			}
			states.push_back(found->second);
		}
		result.push_back(SmpPhysics::ClassifyItem(states));
	}
	return result;
}

std::vector<int> SmpPhysicsFeature::ItemBoneCounts(const std::vector<std::vector<std::string>>& a_itemFiles)
{
	std::vector<int> counts;
	counts.reserve(a_itemFiles.size());
	for (const std::vector<std::string>& files : a_itemFiles) {
		std::size_t bones = 0;
		for (const std::string& file : files) {
			if (const auto parsed = GetParsedRig(file); parsed && parsed->status == SmpPhysics::ParseStatus::Ok)
				bones += parsed->rig.bones.size();
		}
		counts.push_back(static_cast<int>(bones));
	}
	return counts;
}

std::string SmpPhysicsFeature::ItemStatsText(RE::FormID a_armor)
{
	return FilesStatsText(NifProbe::XmlPaths(a_armor));
}

std::string SmpPhysicsFeature::ItemTipText(RE::FormID a_form)
{
	const auto* form = RE::TESForm::LookupByID(a_form);
	if (!form)
		return {};
	SmpPhysics::ItemMeta meta;
	if (const RE::TESFile* file = form->GetFile(0)) {
		meta.plugin = Util::ToUtf8(file->GetFilename());
		meta.author = Util::ToUtf8(file->createdBy);
	}
	if (const RE::TESFile* last = form->GetFile())
		meta.lastPlugin = Util::ToUtf8(last->GetFilename());
	meta.formID = a_form;
	return SmpPhysics::FormatItemTip(meta, NifProbe::Generation() ? ItemStatsText(a_form) : "Press Check physics files to see this item's files.");
}

std::string SmpPhysicsFeature::FilesStatsText(const std::vector<std::string>& a_files)
{
	if (!NifProbe::Generation())
		return {};
	std::vector<SmpPhysics::FileStats> stats;
	for (const std::string& path : a_files) {
		SmpPhysics::FileStats file;
		file.file = path;
		file.health = ItemHealths({ { path } }).front();
		const auto parsed = GetParsedRig(path);
		file.missing = parsed && parsed->reason == SmpPhysics::kMissingFileReason;
		if (parsed && parsed->status == SmpPhysics::ParseStatus::Ok) {
			file.read = true;
			file.bones = parsed->rig.bones.size();
			file.dynamic = static_cast<std::size_t>(std::ranges::count_if(parsed->rig.bones, [](const SmpPhysics::RigBone& a_bone) { return !a_bone.kinematic; }));
			file.joints = parsed->rig.joints.size() + parsed->rig.additionalJoints.size();
		}
		{
			const std::scoped_lock lock(stateMutex);
			if (const auto found = claimTrims.find(SmpPhysics::PathKey(path)); found != claimTrims.end())
				file.claim = found->second;
		}
		stats.push_back(std::move(file));
	}
	return SmpPhysics::FormatItemStats(stats);
}

std::string SmpPhysicsFeature::ItemReportText(RE::FormID a_armor)
{
	const auto* armor = RE::TESForm::LookupByID<RE::TESObjectARMO>(a_armor);
	const std::vector<std::string> files = NifProbe::XmlPaths(a_armor);
	if (!armor || files.empty())
		return {};
	static constexpr std::array<const char*, 4> kNames = { "no physics found", "works", "repaired and used", "broken" };
	const SmpPhysics::Health health = ItemHealths({ files }).front();
	const RE::TESFile* file = armor->GetFile(0);
	std::string text = std::format("{} [{:08X}] from {}\nPhysics: {}\n", armor->GetName(), a_armor, file ? file->GetFilename() : std::string_view("?"), kNames[static_cast<std::size_t>(health)]);
	const std::vector<SmpPhysics::RepairLog::FileReport> reports = repairLog.Take();
	for (const std::string& path : files) {
		text += "File: " + path + '\n';
		if (const auto parsed = GetParsedRig(path); parsed->status != SmpPhysics::ParseStatus::Ok)
			text += (parsed->reason == SmpPhysics::kMissingFileReason ? std::string("Missing: no file at that path") : "Not read: " + parsed->reason) + '\n';
		for (const SmpPhysics::RepairLog::FileReport& report : reports) {
			if (SmpPhysics::PathKey(report.file) == SmpPhysics::PathKey(path))
				text += SmpPhysics::RepairLog::Format(report) + '\n';
		}
		const std::scoped_lock lock(stateMutex);
		for (const auto& declined : declinedFiles) {
			if (SmpPhysics::PathKey(declined.first) == SmpPhysics::PathKey(path))
				text += "Declined: " + declined.second + '\n';
		}
	}
	return text;
}

json SmpPhysicsFeature::IslandSizesJson() const
{
	const SmpPhysics::RigidGpu::IslandSizes& sizes = gpuSolver.Rigid().IslandSizeSummary();
	return { { "buckets", json::array({ "1", "2-4", "5-8", "9-16", "17-32", "33-64", "65+" }) }, { "islands", sizes.islands }, { "constraints", sizes.constraints },
		{ "total", sizes.total }, { "largest", sizes.largest }, { "mostColors", sizes.mostColors } };
}

json SmpPhysicsFeature::PhysicsHealthJson()
{
	static constexpr std::array<const char*, 4> kNames = { "none", "working", "repaired", "broken" };
	json rows = json::array();
	for (const auto& list : { TestBench::TestCrowd::ArmorForms(), TestBench::TestCrowd::CloakForms(), SmpPhysics::CrowdWigs::WigForms() }) {
		std::vector<std::vector<std::string>> files;
		for (const RE::TESObjectARMO* armor : list)
			files.push_back(NifProbe::XmlPaths(armor->GetFormID()));
		const std::vector<SmpPhysics::Health> health = ItemHealths(files);
		for (std::size_t index = 0; index < list.size(); ++index) {
			if (health[index] == SmpPhysics::Health::None)
				continue;
			json row = { { "name", list[index]->GetName() }, { "formId", list[index]->GetFormID() }, { "health", kNames[static_cast<std::size_t>(health[index])] }, { "files", files[index] }, { "stats", ItemTipText(list[index]->GetFormID()) } };
			if (health[index] != SmpPhysics::Health::Working)
				row["report"] = ItemReportText(list[index]->GetFormID());
			rows.push_back(std::move(row));
		}
	}
	return { { "items", std::move(rows) } };
}

json SmpPhysicsFeature::SurfaceCheckJson() const
{
	const SmpPhysics::GpuSolver::SurfacePrepCheckResult check = gpuSolver.LastSurfacePrepCheck();
	gpuSolver.RequestSurfacePrepCheck();
	json result = { { "ran", check.ran },
		{ "triangles", check.triangles },
		{ "nodes", check.nodes },
		{ "maxTriangleError", check.maxTriangleError },
		{ "maxNormalError", check.maxNormalError },
		{ "triangleMismatches", check.triangleMismatches },
		{ "maxNodeError", check.maxNodeError },
		{ "nodeMismatches", check.nodeMismatches },
		{ "topologyMismatches", check.topologyMismatches },
		{ "gpuSurfacePrep", SurfacePrepJson(gpuSolver.SurfacePrep()) } };
	if (!check.ran)
		result["reason"] = check.reason;
	return result;
}

void SmpPhysicsFeature::ReevaluateActor(RE::Actor* a_actor)
{
	if (a_actor)
		ReloadActors({ a_actor->GetFormID() });
}

void SmpPhysicsFeature::ReevaluatePlayer()
{
	ReevaluateActor(globals::game::player);
}

void SmpPhysicsFeature::ResetSettings()
{
	{
		const std::scoped_lock lock(stateMutex);
		settings = Settings{};
	}
	ApplyClothSettings();
	ReevaluateAllActors();
}

void SmpPhysicsFeature::ReevaluateAllActors()
{
	// The settings page calls this from the menu thread; hdtSMP64 must rebuild an actor's physics on the game thread.
	auto* task = SKSE::GetTaskInterface();
	if (!task)
		return;
	task->AddTask([this] {
		if (shuttingDown)
			return;
		hdt::PluginInterface* smpInterface = nullptr;
		{
			const std::scoped_lock lock(stateMutex);
			smpInterface = linkedInterface;
			handedBack.clear();
		}
		if (!smpInterface)
			return;
		Util::ForEachLoadedActor([smpInterface](RE::Actor* a_actor) {
			if (a_actor)
				smpInterface->reloadActorPhysics(a_actor);
		});
	});
}

void SmpPhysicsFeature::ReevaluateClaimedActors()
{
	auto* task = SKSE::GetTaskInterface();
	if (!task)
		return;
	task->AddTask([this] {
		if (shuttingDown)
			return;
		hdt::PluginInterface* smpInterface = nullptr;
		std::vector<RE::FormID> actorFormIDs;
		{
			const std::scoped_lock lock(stateMutex);
			smpInterface = linkedInterface;
			actorFormIDs.reserve(claims.size());
			for (const auto& entry : claims) {
				const RE::FormID formID = entry.second.actorFormID;
				if (formID != 0 && std::find(actorFormIDs.begin(), actorFormIDs.end(), formID) == actorFormIDs.end())
					actorFormIDs.push_back(formID);
			}
		}
		if (!smpInterface)
			return;
		for (const RE::FormID formID : actorFormIDs) {
			if (auto* actor = RE::TESForm::LookupByID<RE::Actor>(formID))
				smpInterface->reloadActorPhysics(actor);
		}
	});
}

namespace
{
	SmpPhysics::ClaimTier ClaimTierOf(RE::FormID a_actorFormID)
	{
		if (a_actorFormID == kPlayerFormID)
			return SmpPhysics::ClaimTier::Player;
		const auto* actor = a_actorFormID ? RE::TESForm::LookupByID<RE::Actor>(a_actorFormID) : nullptr;
		return actor && actor->IsPlayerTeammate() ? SmpPhysics::ClaimTier::Follower : SmpPhysics::ClaimTier::Other;
	}
}

void SmpPhysicsFeature::SetClaimEnabled(RE::FormID a_actorFormID, const std::string& a_file, bool a_enabled)
{
	hdt::PluginInterface* smpInterface = nullptr;
	{
		const std::scoped_lock lock(stateMutex);
		const auto key = std::make_pair(a_actorFormID, Util::ToLowerAscii(a_file));
		if (a_enabled) {
			disabledClaims.erase(key);
		} else {
			int boneCount = 0;
			for (const auto& entry : claims) {
				if (entry.second.actorFormID == a_actorFormID && Util::ToLowerAscii(entry.second.physicsFile) == key.second)
					boneCount = entry.second.boneCount;
			}
			disabledClaims.insert_or_assign(key, ClaimRow{ a_actorFormID, a_file, boneCount, false, false });
		}
		smpInterface = linkedInterface;
	}
	if (!smpInterface)
		return;
	ReloadActors({ a_actorFormID });
}

void SmpPhysicsFeature::ReloadActors(const std::set<RE::FormID>& a_actorFormIDs)
{
	// hdtSMP64 accepts a reload on the game thread only, and every mesh then asks the owners again, which re-enters
	// claim() and takes stateMutex, so the task runs with it released.
	auto* task = SKSE::GetTaskInterface();
	if (!task)
		return;
	task->AddTask([this, actorFormIDs = a_actorFormIDs] {
		if (shuttingDown)
			return;
		hdt::PluginInterface* smpInterface = nullptr;
		{
			const std::scoped_lock lock(stateMutex);
			smpInterface = linkedInterface;
		}
		if (!smpInterface)
			return;
		for (const RE::FormID formID : actorFormIDs) {
			if (auto* actor = RE::TESForm::LookupByID<RE::Actor>(formID))
				smpInterface->reloadActorPhysics(actor);
		}
	});
}

bool SmpPhysicsFeature::CanRememberBaseForm(RE::FormID a_actorFormID) const
{
	const auto* actor = RE::TESForm::LookupByID<RE::Actor>(a_actorFormID);
	return actor && !Util::FormKeyOf(actor->GetActorBase()).empty();
}

bool SmpPhysicsFeature::AddOverride(RE::FormID a_actorFormID, const std::string& a_file, OverrideScope a_scope)
{
	SmpPhysics::OverrideRule rule{ {}, SmpPhysics::ClaimOverrides::NormalizeFile(a_file) };
	if (a_scope == OverrideScope::BaseForm) {
		const auto* actor = RE::TESForm::LookupByID<RE::Actor>(a_actorFormID);
		rule.base = SmpPhysics::ClaimOverrides::NormalizeBase(actor ? Util::FormKeyOf(actor->GetActorBase()) : std::string());
		if (rule.base.empty())
			return false;
	}
	std::vector<std::pair<RE::FormID, std::string>> held;
	{
		const std::scoped_lock lock(stateMutex);
		if (!keepRules.Add(rule))
			return false;
		for (const auto& entry : claims)
			held.emplace_back(entry.second.actorFormID, entry.second.physicsFile);
	}
	std::set<RE::FormID> affected;
	for (const auto& [formID, file] : held) {
		const auto* actor = RE::TESForm::LookupByID<RE::Actor>(formID);
		if (actor && SmpPhysics::ClaimOverrides::Matches(rule, Util::FormKeyOf(actor->GetActorBase()), file))
			affected.insert(formID);
	}
	ReloadActors(affected);
	return true;
}

bool SmpPhysicsFeature::RemoveOverride(std::size_t a_index)
{
	std::set<RE::FormID> blocked;
	{
		const std::scoped_lock lock(stateMutex);
		if (!keepRules.Remove(a_index))
			return false;
		blocked.swap(overrideBlockedActors);
	}
	ReloadActors(blocked);
	return true;
}

std::vector<std::string> SmpPhysicsFeature::GetOverrideLines() const
{
	const std::scoped_lock lock(stateMutex);
	std::vector<std::string> lines;
	for (const auto& rule : keepRules.Rules())
		lines.push_back(rule.base.empty() ? std::format("Every character: {}", rule.file) : std::format("{}: {}", rule.base, rule.file));
	return lines;
}

void SmpPhysicsFeature::LoadOverrides(const json& a_json)
{
	const std::scoped_lock lock(stateMutex);
	keepRules.FromJson(a_json);
}

void SmpPhysicsFeature::SaveOverrides(json& a_json) const
{
	const std::scoped_lock lock(stateMutex);
	a_json = keepRules.ToJson();
}

hdt::IMeshClaim* SmpPhysicsFeature::MeshOwner::claim(const hdt::IMeshClaimContext& a_context)
{
	pendingDeclineReason.clear();
	const std::uint64_t token = feature.nextClaimToken.fetch_add(1, std::memory_order_relaxed);
	bool accepted = false;
	try {
		accepted = feature.ClaimMesh(a_context, token);
	} catch (const std::exception& e) {
		try {
			if (const char* path = a_context.getPhysicsFile(); path && *path)
				feature.RecordDecline(path, std::string("claiming threw: ") + e.what());
		} catch (...) {
		}
	} catch (...) {
	}
	try {
		feature.TallyClaim(a_context, accepted);
	} catch (...) {
	}
	if (!accepted)
		return nullptr;
	auto* handle = new (std::nothrow) ClaimHandle(feature, token);
	if (!handle) {
		try {
			feature.ReleaseMesh(token);
		} catch (...) {
		}
	}
	return handle;
}

void SmpPhysicsFeature::ClaimHandle::release()
{
	try {
		feature.ReleaseMesh(token);
	} catch (...) {
	}
	delete this;
}

RE::BSEventNotifyControl SmpPhysicsFeature::FrameListener::ProcessEvent(
	const hdt::PluginFrameEvent* a_event, RE::BSTEventSource<hdt::PluginFrameEvent>*)
{
	if (a_event)
		feature.gamePaused.store(a_event->gamePaused, std::memory_order_relaxed);
	try {
		feature.RunHdtGrip();
	} catch (const std::exception& error) {
		logger::error("{} the hdtSMP64 grip step failed: {}", kLogPrefix, error.what());
	}
	return RE::BSEventNotifyControl::kContinue;
}

RE::BSEventNotifyControl SmpPhysicsFeature::ShutdownListener::ProcessEvent(
	const hdt::PluginShutdownEvent*, RE::BSTEventSource<hdt::PluginShutdownEvent>*)
{
	feature.shuttingDown.store(true, std::memory_order_relaxed);
	if (feature.gripService) {
		feature.gripService->endAllHolds();
		feature.gripService = nullptr;
	}
	return RE::BSEventNotifyControl::kContinue;
}

RE::BSEventNotifyControl SmpPhysicsFeature::FrameSyncListener::ProcessEvent(
	const hdt::PluginFrameSyncEvent*, RE::BSTEventSource<hdt::PluginFrameSyncEvent>*)
{
	globals::state->frameCountAtomic.fetch_add(1, std::memory_order_relaxed);
	GpuPassTimer::NextFrame();
	HavokStepTimer::NextFrame();
	TracyGpu::NextFrame();
	try {
		feature.crowdWigs.Tick();
		SmpPhysics::GetCrowdGear().Tick();
		feature.hairTarget.Tick(feature.crowdWigs);
		feature.StepClaims();
		feature.RecordBoneFrame();
		feature.SamplePatchProbe();
	} catch (const std::exception& error) {
		logger::error("{} the frame step failed: {}", kLogPrefix, error.what());
	}
	return RE::BSEventNotifyControl::kContinue;
}

RE::BSEventNotifyControl SmpPhysicsFeature::CrosshairListener::ProcessEvent(const SKSE::CrosshairRefEvent* a_event, RE::BSTEventSource<SKSE::CrosshairRefEvent>*)
{
	const auto* actor = a_event && a_event->crosshairRef ? a_event->crosshairRef->As<RE::Actor>() : nullptr;
	if (actor && !actor->IsPlayerRef())
		feature.hairTarget.NoteCrosshair(actor->GetFormID());
	return RE::BSEventNotifyControl::kContinue;
}

RE::BSEventNotifyControl SmpPhysicsFeature::BodyChangeListener::ProcessEvent(const RE::TESEquipEvent* a_event, RE::BSTEventSource<RE::TESEquipEvent>*)
{
	if (a_event && a_event->actor)
		feature.bodyScanWindows.Note(a_event->actor->GetFormID());
	return RE::BSEventNotifyControl::kContinue;
}

RE::BSEventNotifyControl SmpPhysicsFeature::BodyChangeListener::ProcessEvent(const RE::TESObjectLoadedEvent* a_event, RE::BSTEventSource<RE::TESObjectLoadedEvent>*)
{
	if (a_event)
		feature.bodyScanWindows.Note(a_event->formID);
	return RE::BSEventNotifyControl::kContinue;
}

bool SmpPhysicsFeature::PassesClaimGate(const hdt::IMeshClaimContext& a_context, const std::string& a_path)
{
	const char* declineReason = nullptr;
	{
		const std::scoped_lock lock(stateMutex);
		if (!linked.load(std::memory_order_relaxed) || !linkedInterface || !settings.Enabled)
			return false;
		if (a_context.getKind() == hdt::MeshKind::HeadPart && !settings.ClaimHeadParts)
			declineReason = "head part claiming is disabled";
		else if (a_context.getKind() == hdt::MeshKind::Armor && !settings.ClaimArmor)
			declineReason = "armor claiming is disabled";
		else if (std::count_if(claims.begin(), claims.end(), [](const auto& a_entry) { return !a_entry.second.inactive; }) >= settings.MaxClaims)
			declineReason = kClaimLimitReason;
	}
	if (declineReason) {
		RecordDecline(a_path, declineReason);
		return false;
	}
	return true;
}

/** @brief The rig without the bones the skeleton lacks and the joints that name them, as SMP skips both. */
static SmpPhysics::SmpRig DropMissingBones(const hdt::IMeshClaimContext& a_context, RE::NiNode* a_skeleton, const SmpPhysics::SmpRig& a_rig)
{
	std::vector<bool> missing(a_rig.bones.size(), false);
	for (std::size_t index = 0; index < a_rig.bones.size(); ++index) {
		const std::string& boneName = a_rig.bones[index].name;
		const char* mergedName = a_context.getMergedBoneName(boneName.c_str());
		missing[index] = a_skeleton->GetObjectByName(RE::BSFixedString(mergedName && *mergedName ? mergedName : boneName.c_str())) == nullptr;
	}
	return SmpPhysics::DropBones(a_rig, missing);
}

/** @brief Whether a simulated bone of the rig hangs below a_node. */
static bool CarriesSimulatedBone(const SmpPhysics::SmpRig& a_rig, const std::vector<RE::NiPointer<RE::NiAVObject>>& a_nodes, const RE::NiAVObject* a_node)
{
	for (std::size_t index = 0; index < a_rig.bones.size(); ++index) {
		if (a_rig.bones[index].kinematic)
			continue;
		for (const RE::NiAVObject* above = a_nodes[index]->parent; above; above = above->parent) {
			if (above == a_node)
				return true;
		}
	}
	return false;
}

RE::NiAVObject* SmpPhysicsFeature::AnimatedBone(RE::NiAVObject* a_node, RE::NiAVObject* a_skeleton)
{
	return SmpPhysics::AnimatedBone(
		a_node, a_skeleton, [](const RE::NiAVObject* a_object) -> RE::NiAVObject* { return a_object->parent; },
		[](const RE::NiAVObject* a_object) { return std::string_view(a_object->name.c_str() ? a_object->name.c_str() : ""); },
		[](RE::NiAVObject* a_root, std::string_view a_name) { return a_root->GetObjectByName(RE::BSFixedString(std::string(a_name).c_str())); });
}

bool SmpPhysicsFeature::ResolveRigNodes(const hdt::IMeshClaimContext& a_context, RE::NiNode* a_skeleton, const SmpPhysics::SmpRig& a_rig,
	const std::string& a_path, std::vector<RE::NiPointer<RE::NiAVObject>>& a_nodes)
{
	a_nodes.assign(a_rig.bones.size(), nullptr);
	SmpPhysics::BoundBones<RE::NiAVObject> bound;
	const std::function<void(RE::NiAVObject*)> collect = [&](RE::NiAVObject* a_object) {
		if (!a_object)
			return;
		if (auto* geometry = a_object->AsGeometry()) {
			RE::NiSkinInstance* skin = geometry->GetGeometryRuntimeData().skinInstance.get();
			const std::uint32_t count = skin && skin->skinData && skin->bones ? skin->skinData->GetBoneCount() : 0;
			const bool live = count == 0 || SmpPhysics::LiveSceneScope::AllLive(skin->bones, count);
			for (std::uint32_t bone = 0; live && bone < count; ++bone) {
				if (skin->bones[bone])
					bound.Add(skin->bones[bone]->name.c_str(), skin->bones[bone]);
			}
		}
		if (auto* node = a_object->AsNode()) {
			for (auto& child : node->GetChildren())
				collect(child.get());
		}
	};
	collect(a_context.getModel());
	RE::NiAVObject* boundRoot = bound.CommonRoot(static_cast<RE::NiAVObject*>(a_skeleton), [](RE::NiAVObject* a_object) -> RE::NiAVObject* { return a_object->parent; });
	for (std::size_t index = 0; index < a_rig.bones.size(); ++index) {
		const std::string& boneName = a_rig.bones[index].name;
		const char* mergedName = a_context.getMergedBoneName(boneName.c_str());
		const char* lookupName = mergedName && *mergedName ? mergedName : boneName.c_str();
		const RE::BSFixedString fixedName(lookupName);
		RE::NiAVObject* inRoot = boundRoot != a_skeleton ? boundRoot->GetObjectByName(fixedName) : nullptr;
		RE::NiAVObject* node = bound.Resolve(lookupName, inRoot ? inRoot : a_skeleton->GetObjectByName(fixedName));
		if (!node) {
			RecordDecline(a_path, std::format("bone '{}' has no node below the skeleton", boneName));
			return false;
		}
		a_nodes[index].reset(node);
	}
	for (std::size_t index = 0; index < a_rig.bones.size(); ++index) {
		RE::NiAVObject* animated = AnimatedBone(a_nodes[index].get(), a_skeleton);
		// A simulated bone takes its rest pose from the node it hangs from, so a clone that carries one stays.
		if (a_rig.bones[index].kinematic && animated != a_nodes[index].get() && !CarriesSimulatedBone(a_rig, a_nodes, a_nodes[index].get()))
			a_nodes[index].reset(animated);
	}

	for (const SmpPhysics::RigJoint& joint : a_rig.joints) {
		if (joint.reversed)
			continue;
		const auto* parentNode = a_nodes[static_cast<std::size_t>(joint.parent)]->AsNode();
		const RE::NiAVObject* childNode = a_nodes[static_cast<std::size_t>(joint.child)].get();
		const RE::NiAVObject* sceneParent = SmpPhysics::NearestBoneAncestor(
			childNode, [](const RE::NiAVObject* a_node) -> const RE::NiAVObject* { return a_node->parent; },
			[&a_nodes](const RE::NiAVObject* a_node) { return std::any_of(a_nodes.begin(), a_nodes.end(), [a_node](const auto& a_bone) { return a_bone.get() == a_node; }); });
		if (!parentNode || !sceneParent) {
			const std::string parentName = a_rig.bones[static_cast<std::size_t>(joint.parent)].name;
			const std::string childName = a_rig.bones[static_cast<std::size_t>(joint.child)].name;
			RecordDecline(a_path, std::format("no rig bone sits above '{}' to take the physics parent '{}'", childName, parentName));
			return false;
		}
		if (sceneParent != parentNode) {
			repairLog.Record(a_path, std::format("'{}' hangs under '{}' in the skeleton but its joint is to '{}'", a_rig.bones[static_cast<std::size_t>(joint.child)].name, sceneParent->name.c_str(), a_rig.bones[static_cast<std::size_t>(joint.parent)].name),
				"used the skeleton's pose and kept the joint to the file's parent");
		} else if (childNode->parent != parentNode) {
			repairLog.Record(a_path, std::format("'{}' hangs under '{}', a node hdtSMP64 added when it merged the armor, not directly under '{}' as the file says", a_rig.bones[static_cast<std::size_t>(joint.child)].name, childNode->parent ? childNode->parent->name.c_str() : "nothing", a_rig.bones[static_cast<std::size_t>(joint.parent)].name),
				"simulated the bone from where the skeleton puts it");
		}
	}
	return true;
}

bool SmpPhysicsFeature::ResolveRestPose(const SmpPhysics::SmpRig& a_rig, const std::vector<RE::NiPointer<RE::NiAVObject>>& a_nodes,
	const std::string& a_path, std::vector<SmpPhysics::Transform>& a_restPose, std::size_t& a_dynamicCount, float& a_bodyScale)
{
	if (ReadRestPose(a_rig, a_nodes, a_restPose, a_dynamicCount, a_bodyScale))
		return true;
	RecordDecline(a_path, "a dynamic bone's rest pose does not resolve from the scene graph");
	return false;
}

bool SmpPhysicsFeature::ReadRestPose(const SmpPhysics::SmpRig& a_rig, const std::vector<RE::NiPointer<RE::NiAVObject>>& a_nodes,
	std::vector<SmpPhysics::Transform>& a_restPose, std::size_t& a_dynamicCount, float& a_bodyScale)
{
	// A dynamic bone's rest pose has to come from local, which no simulation writes, because its
	// world transform is already overwritten by hdtSMP64 before the first frame this feature sees.
	const std::size_t boneCount = a_rig.bones.size();
	std::vector<RE::NiTransform> restTransforms(boneCount);
	std::vector<bool> resolved(boneCount, false);
	a_dynamicCount = 0;
	for (std::size_t index = 0; index < boneCount; ++index) {
		if (a_rig.bones[index].kinematic) {
			restTransforms[index] = a_nodes[index]->world;
			resolved[index] = true;
		} else {
			++a_dynamicCount;
		}
	}

	// The scene graph, not the joints, says where a bone rests: a joint NormalizeRigTopology turned around hangs a bone
	// from its physics child.
	std::unordered_map<const RE::NiAVObject*, std::size_t> boneOfNode;
	for (std::size_t index = 0; index < boneCount; ++index)
		boneOfNode.emplace(a_nodes[index].get(), index);
	std::size_t pending = a_dynamicCount;
	for (std::size_t pass = 0; pass <= boneCount && pending > 0; ++pass) {
		for (std::size_t index = 0; index < boneCount; ++index) {
			if (resolved[index])
				continue;
			const RE::NiAVObject* sceneParent = a_nodes[index]->parent;
			if (!sceneParent)
				continue;
			const auto parentBone = boneOfNode.find(sceneParent);
			if (parentBone != boneOfNode.end() && !resolved[parentBone->second])
				continue;
			const RE::NiTransform& parentWorld = parentBone != boneOfNode.end() ? restTransforms[parentBone->second] : sceneParent->world;
			restTransforms[index] = parentWorld * a_nodes[index]->local;
			resolved[index] = true;
			--pending;
		}
	}
	if (pending > 0)
		return false;

	a_restPose.resize(boneCount);
	a_bodyScale = 1.0f;
	bool scaleRead = false;
	for (std::size_t index = 0; index < boneCount; ++index) {
		a_restPose[index] = ToSolverTransform(restTransforms[index]);
		if (!scaleRead && !a_rig.bones[index].kinematic) {
			a_bodyScale = restTransforms[index].scale;
			scaleRead = true;
		}
	}
	return true;
}

/** @brief The text of one of hdtSMP64's configuration files, empty when it is missing. */
static std::string ReadHdtConfig(const char* a_name)
{
	std::ifstream stream(std::format("Data/SKSE/Plugins/hdtSkinnedMeshConfigs/{}", a_name), std::ios::binary);
	return std::string(std::istreambuf_iterator<char>(stream), std::istreambuf_iterator<char>());
}

void SmpPhysicsFeature::ApplyHdtSolverConfig()
{
	const SmpPhysics::HdtSolverConfig config = SmpPhysics::ParseHdtSolverConfig(ReadHdtConfig("configs.json"), ReadHdtConfig("userConfigs.json"));
	gpuSolver.SetStepSettings(1.0f / static_cast<float>(config.minFps), config.maxSubSteps, config.iterations, config.erp);
	logger::info("{} Following hdtSMP64's solver settings: {} iterations, {} Hz fixed step, {} substeps at most, erp {}", kLogPrefix, config.iterations, config.minFps,
		config.maxSubSteps, config.erp);
}

void SmpPhysicsFeature::ReadViewRules(Claim& a_claim)
{
	const SmpPhysics::HdtViewRules rules = SmpPhysics::ParseHdtViewRules(ReadHdtConfig("configs.json"), ReadHdtConfig("userConfigs.json"));
	a_claim.hideUnderWig = rules.disableHairUnderWig;
	a_claim.firstPersonOff = rules.disableInFirstPerson;
	a_claim.stateRules = { SmpPhysics::ResolveRule(settings.SkipDeadActors, rules.skipDeadActors),
		SmpPhysics::ResolveRule(settings.HideInvisibleHair, rules.hideInvisibleHair), a_claim.headPart, a_claim.cloth };
}

void SmpPhysicsFeature::InstallClaimFloor(Claim& a_claim, ClaimCollision& a_collision) const
{
	a_claim.floorDriver = -1;
	a_claim.floorFallbackDriver = -1;
	a_claim.floor = {};
	a_claim.ground.reset();
	a_claim.seatBack.Clear();
	if (!settings.WorldFloor || !a_claim.actorFormID)
		return;
	auto plane = std::ranges::find(a_collision.colliders, SmpPhysics::Collider::Type::Plane, &SmpPhysics::Collider::type);
	if (plane == a_collision.colliders.end()) {
		a_collision.colliders.push_back(SmpPhysics::MakeGroundPlane({}, { 0.0f, 0.0f, 1.0f }, -1));
		a_collision.colliderFits.push_back({ 0, true });
		++a_claim.colliderCount;
		plane = std::prev(a_collision.colliders.end());
	} else {
		a_claim.floorFallbackDriver = plane->driverIndex;
	}
	a_claim.floorDriver = static_cast<int>(a_collision.drivers.size());
	a_collision.drivers.emplace_back();
	plane->driverIndex = a_claim.floorDriver;
	if (!a_claim.cloth)
		return;
	a_claim.ground = std::make_unique<SmpPhysics::GroundGrid>();
	// A cape put on by someone seated starts below the seat, which must still hold it.
	const auto planeIndex = static_cast<std::size_t>(plane - a_collision.colliders.begin());
	if (planeIndex < SmpPhysics::kMaximumExemptColliders) {
		for (SmpPhysics::BoneSphere& sphere : a_collision.spheres | std::views::join)
			sphere.exemptMask &= ~(1u << planeIndex);
	}
}

std::optional<SmpPhysics::Transform> SmpPhysicsFeature::UpdateGround(Claim& a_claim, const SmpPhysics::Vec3& a_point, float a_frameDelta)
{
	ZoneScopedN("SmpPhysics::UpdateGround");
	constexpr float kGroundClearance = 1.5f;  // The land that is drawn rises slightly above the land that collides, and would cover a cape lying on it.
	auto* actor = RE::TESForm::LookupByID<RE::Actor>(a_claim.actorFormID);
	if (!actor || a_claim.restPose.size() != a_claim.nodes.size()) {
		a_claim.seatBack.Clear();
		return std::nullopt;
	}
	// The wearer's pose carries the grid, not the cloth, so a swinging cape does not move its own ground.
	SmpPhysics::Vec3 sum{};
	float count = 0.0f, highest = a_point.z, lowest = a_point.z;
	for (std::size_t bone = 0; bone < a_claim.nodes.size(); ++bone) {
		if (a_claim.parsed->rig.bones[bone].kinematic)
			continue;
		const auto root = static_cast<std::size_t>(a_claim.treeKinematicParent[bone]);
		const SmpPhysics::Vec3 place = (a_claim.kinematicInput[root] * a_claim.restPose[root].Inverse()).TransformPoint(a_claim.restPose[bone].translation);
		sum = sum + place;
		count += 1.0f;
		highest = std::max({ highest, place.z, a_claim.kinematicInput[root].translation.z });
		lowest = std::min(lowest, place.z);
	}
	if (count == 0.0f) {
		a_claim.seatBack.Clear();
		return std::nullopt;
	}
	SmpPhysics::Vec3 centre = sum * (1.0f / count);
	centre.z = SmpPhysics::GroundRayStart(highest, Util::IsAtSeat(*actor), actor->GetPositionZ());
	const SmpPhysics::GroundGrid::SurfaceBelow surfaceBelow = [actor](const SmpPhysics::Vec3& a_from) {
		const std::optional<float> height = SmpPhysics::SurfaceBelow(*actor, a_from);
		return height ? std::optional{ *height + kGroundClearance } : height;
	};
	if (Util::IsSeated(*actor) && SmpPhysics::SitsUp(highest, actor->GetPositionZ())) {
		const float heading = actor->GetAngleZ();
		const SmpPhysics::Vec3 behind{ -std::sin(heading), -std::cos(heading), 0.0f }, side = SmpPhysics::SeatBack::SideOf(behind);
		SmpPhysics::Vec3 shoulders = a_point + side * SmpPhysics::Dot(centre - a_point, side);
		shoulders.z = highest;
		const bool appeared = a_claim.seatBack.Update(shoulders, behind, highest - lowest, a_frameDelta, [actor](const SmpPhysics::Vec3& a_from, const SmpPhysics::Vec3& a_direction) { return SmpPhysics::WallAlong(*actor, a_from, a_direction, SmpPhysics::SeatBack::kReach); }, surfaceBelow);
		if (appeared)
			a_claim.ground->Restart();
	} else {
		a_claim.seatBack.Clear();
	}
	a_claim.ground->SitOn(a_claim.seatBack.Ground());
	a_claim.groundRays += static_cast<std::uint64_t>(a_claim.ground->Update(centre, lowest, a_frameDelta, surfaceBelow));
	const SmpPhysics::GroundHeights* ground = a_claim.ground->Ground();
	if (!ground)
		return std::nullopt;
	SmpPhysics::Vec3 outward{};
	const float distance = SmpPhysics::GroundDistance(*ground, a_point, outward);
	return SmpPhysics::Transform{ {}, { a_point.x, a_point.y, a_point.z - distance / outward.z } };
}

void SmpPhysicsFeature::UpdateFloor(Claim& a_claim, float a_frameDelta)
{
	if (a_claim.floorDriver < 0 || a_claim.firstKinematicBone < 0)
		return;
	const SmpPhysics::Vec3 point = a_claim.kinematicInput[static_cast<std::size_t>(a_claim.firstKinematicBone)].translation;
	const auto now = std::chrono::steady_clock::now();
	if (a_claim.ground) {
		a_claim.floor.floor = UpdateGround(a_claim, point, a_frameDelta);
		a_claim.floor.sampledAt = point;
	} else if (SmpPhysics::FloorSampleDue(a_claim.floor, point, now)) {
		auto* actor = RE::TESForm::LookupByID<RE::Actor>(a_claim.actorFormID);
		a_claim.floor.floor = actor ? SmpPhysics::SampleWorldFloor(*actor, point) : std::nullopt;
		a_claim.floor.sampled = true;
		a_claim.floor.sampledAt = point;
		a_claim.floor.sampledTime = now;
	}
	std::optional<SmpPhysics::Transform> fallback;
	if (a_claim.floorFallbackDriver >= 0)
		fallback = a_claim.driverWorld[static_cast<std::size_t>(a_claim.floorFallbackDriver)];
	const SmpPhysics::FloorPlacement placement = SmpPhysics::PlaceFloor(a_claim.floor, fallback);
	a_claim.driverWorld[static_cast<std::size_t>(a_claim.floorDriver)] = placement.world;
	if (placement.fresh)
		a_claim.freshDrivers.push_back(static_cast<std::uint32_t>(a_claim.floorDriver));
}

void SmpPhysicsFeature::InstallClaimCollision(Claim& a_claim, ClaimCollision& a_collision)
{
	InstallClaimFloor(a_claim, a_collision);
	std::vector<SmpPhysics::Collider> solverColliders = a_collision.colliders;
	solverColliders.resize(solverColliders.size() + SmpPhysics::kExternalColliderSlots);
	a_claim.externalDriver = static_cast<int>(a_collision.drivers.size());
	a_collision.drivers.resize(a_collision.drivers.size() + 1 + SmpPhysics::kExternalColliderSlots);
	a_claim.externalSlots = {};
	a_claim.driverWorld.assign(a_collision.drivers.size(), SmpPhysics::Transform{});
	a_claim.gpuCollision = SmpPhysics::GpuRig::PackCollision(a_collision.spheres, solverColliders,
		static_cast<std::uint32_t>(a_collision.drivers.size()), a_collision.boneSurfaceMask);
	SmpPhysics::GpuRig::PackClothTriangles(a_claim.gpuCollision, a_collision.clothTriangles);
	a_claim.spheres = std::move(a_collision.spheres);
	a_claim.retargetSagMaxMove = a_collision.retargetSagMaxMove;
	a_claim.sagPose = std::move(a_collision.sagPose);
	a_claim.retargetedJoints = a_collision.retargetedJoints;
	a_claim.retargetMaxAngle = a_collision.retargetMaxAngle;
	a_claim.retargetMaxBoneMove = a_collision.retargetMaxBoneMove;
	a_claim.colliders = std::move(a_collision.colliders);
	a_claim.colliderFits = std::move(a_collision.colliderFits);
	a_claim.surfaces = std::move(a_collision.surfaces);
	a_claim.collisionDrivers = std::move(a_collision.drivers);
	a_claim.hairMeshNames = std::move(a_collision.hairMeshNames);
	a_claim.bodySignature = a_collision.bodySignature;
	a_claim.modelName = std::move(a_collision.modelName);
	a_claim.collisionActive = true;
}

bool SmpPhysicsFeature::ClaimMesh(const hdt::IMeshClaimContext& a_context, std::uint64_t a_token)
{
	ZoneScopedN("SmpPhysics::ClaimMesh");
	const auto claimStart = std::chrono::steady_clock::now();
	const char* rawPath = a_context.getPhysicsFile();
	const std::string path = rawPath && *rawPath ? std::string(rawPath) : std::string();
	if (path.empty()) {
		RecordDecline("<no physics file>", "the mesh has no physics file");
		return false;
	}
	if (shuttingDown.load(std::memory_order_relaxed))
		return false;
	const RE::Actor* claimActor = a_context.getActor();
	if (claimActor && claimActor->IsPlayerRef() && playerCameraDriven.load(std::memory_order_relaxed)) {
		RecordDecline(path, "the player's body is camera-driven, which hdtSMP64 simulates in body-local space");
		return false;
	}
	const std::string baseKey = claimActor ? Util::FormKeyOf(claimActor->GetActorBase()) : std::string();
	{
		const std::scoped_lock lock(stateMutex);
		if (claimActor) {
			const std::pair<RE::FormID, std::string> key{ claimActor->GetFormID(), Util::ToLowerAscii(path) };
			if (disabledClaims.contains(key) || handedBack.contains(key))
				return false;
		}
		if (keepRules.Blocks(baseKey, path)) {
			if (claimActor)
				overrideBlockedActors.insert(claimActor->GetFormID());
			return false;
		}
	}
	if (!PassesClaimGate(a_context, path))
		return false;

	RE::NiNode* skeleton = a_context.getSkeleton();
	if (!skeleton) {
		RecordDecline(path, "the mesh has no skeleton node");
		return false;
	}

	const auto parsed = GetParsedRig(path);
	if (!parsed || parsed->status != SmpPhysics::ParseStatus::Ok) {
		RecordDecline(path, parsed && !parsed->reason.empty() ? parsed->reason : std::string("the physics file is not supported"));
		return false;
	}

	SmpPhysics::SmpRig rig = DropMissingBones(a_context, skeleton, parsed->rig);
	const std::size_t bonesInFile = parsed->rig.bones.size();
	const std::size_t bonesOnSkeleton = rig.bones.size();
	std::string topologyReason;
	if (!SmpPhysics::NormalizeRigTopology(rig, topologyReason)) {
		RecordDecline(path, topologyReason);
		return false;
	}
	const auto isKinematic = [](const SmpPhysics::RigBone& a_bone) { return a_bone.kinematic; };
	if (std::all_of(rig.bones.begin(), rig.bones.end(), isKinematic) && !std::all_of(parsed->rig.bones.begin(), parsed->rig.bones.end(), isKinematic)) {
		RecordDecline(path, "no dynamic bone is left once the bones the skeleton lacks and the groups no joint holds are dropped");
		return false;
	}
	const std::size_t boneCount = rig.bones.size();

	std::vector<RE::NiPointer<RE::NiAVObject>> nodes;
	std::vector<SmpPhysics::Transform> restPose;
	std::size_t dynamicCount = 0;
	float bodyScale = 1.0f;
	// A worn mesh can name a bone freed while it was rebound, so every read of a skin's bones below is checked against these nodes.
	RE::Actor* liveActor = a_context.getActor();
	const SmpPhysics::LiveSceneScope liveNodes(SmpPhysics::WalkedNodes({ liveActor ? liveActor->Get3D(false) : nullptr, liveActor ? liveActor->Get3D(true) : nullptr,
		skeleton, a_context.getModel() }));
	if (!ResolveRigNodes(a_context, skeleton, rig, path, nodes) || !ResolveRestPose(rig, nodes, path, restPose, dynamicCount, bodyScale))
		return false;

	const bool hasCollisionShapes = !rig.collision.vertexShapes.empty() || !rig.collision.triangleShapes.empty();
	if (hasCollisionShapes && !settings.CollisionEnabled) {
		RecordDecline(path, "collision is switched off in the settings");
		return false;
	}

	ClaimCollision collision;
	bool collisionDropped = false;
	if (hasCollisionShapes) {
		std::string collisionReason;
		const bool built = BuildClaimCollision(a_context, rig, nodes, restPose, collision, collisionReason);
		RegisterBodyShapes(a_context, path, collision.bodyShapes);
		if (!built) {
			if (!SmpPhysics::MayClaimWithoutCollision(collision.noCollisionGeometry, static_cast<int>(dynamicCount))) {
				RecordDecline(path, collisionReason);
				return false;
			}
			logger::info("{} '{}': {}, so it runs without collision", kLogPrefix, path, collisionReason);
			collision = ClaimCollision{};
			collisionDropped = true;
		}
	}

	SmpPhysics::SolverParams params;
	params.gravityScale = settings.GravityScale;
	params.stiffnessScale = settings.StiffnessScale;
	params.dampingScale = settings.DampingScale;
	params.bodyScale = bodyScale;

	if (!gpuSolver.Available()) {
		RecordDecline(path, "the GPU solver is not available: " + gpuSolver.UnavailableReason());
		return false;
	}
	if (!gpuSolver.Rigid().Available()) {
		RecordDecline(path, "the rigid-body solver is not available");
		return false;
	}
	std::string rigReason;
	if (!SmpPhysics::ValidateRig(rig, rigReason)) {
		RecordDecline(path, rigReason);
		return false;
	}
	if (restPose.size() != boneCount ||
		!std::all_of(restPose.begin(), restPose.end(), [](const SmpPhysics::Transform& a_pose) { return SmpPhysics::IsFiniteTransform(a_pose); })) {
		RecordDecline(path, "the rest pose is not usable by the solver");
		return false;
	}

	Claim claim;
	claim.solverParams = SmpPhysics::SanitizeParams(params);

	for (std::size_t index = 0; index < boneCount; ++index) {
		if (rig.bones[index].kinematic) {
			claim.firstKinematicBone = static_cast<int>(index);
			break;
		}
	}

	std::vector<RE::NiPointer<RE::NiSkinInstance>> skins;
	std::vector<RE::NiPointer<RE::NiAVObject>> cardGeometries;
	CollectClaimedSkins(a_context.getModel(), nodes, skins, cardGeometries);

	auto* actor = a_context.getActor();
	claim.token = a_token;
	claim.feel = IsHairClaim(a_context) ? SmpPhysics::HapticMaterial::Hair : SmpPhysics::HapticMaterial::Cloth;
	claim.headPart = a_context.getKind() == hdt::MeshKind::HeadPart;
	claim.cloth = !collisionDropped && IsClothClaim(a_context);
	claim.vertexCloth = claim.cloth && IsVertexClothClaim(a_context, rig);
	ReadViewRules(claim);
	claim.actorFormID = actor ? actor->GetFormID() : 0;
	claim.awaitsWornPlace = !collisionDropped && actor && !cardGeometries.empty() && a_context.getKind() == hdt::MeshKind::Armor &&
	                        FindWornPlace(actor, cardGeometries.front().get()) == WornPlace::Nowhere;
	claim.physicsFile = path;
	const bool rigChanged = rig.bones.size() != parsed->rig.bones.size() || rig.joints.size() != parsed->rig.joints.size() ||
	                        rig.additionalJoints.size() != parsed->rig.additionalJoints.size() ||
	                        std::any_of(rig.joints.begin(), rig.joints.end(), [](const SmpPhysics::RigJoint& a_joint) { return a_joint.reversed; });
	if (rigChanged) {
		auto claimRig = std::make_shared<SmpPhysics::ParseResult>(*parsed);
		claimRig->rig = rig;
		claim.parsed = std::move(claimRig);
	} else {
		claim.parsed = parsed;
	}
	claim.nodes = std::move(nodes);
	claim.skins = std::move(skins);
	claim.cardGeometries = std::move(cardGeometries);
	claim.kinematicInput.assign(boneCount, SmpPhysics::Transform{});
	claim.previousKinematic = restPose;
	claim.restPose = std::move(restPose);
	claim.treeKinematicParent = SmpPhysics::GpuRig::BuildTreeKinematicParents(rig);
	claim.boneReach = SmpPhysics::GpuRig::BuildBoneReach(rig, claim.restPose, kBoneReachSlack, kBoneReachMargin, bodyScale);
	claim.boneCount = static_cast<int>(boneCount);
	claim.dynamicBoneCount = static_cast<int>(dynamicCount);
	claim.additionalJointCount = static_cast<int>(rig.additionalJoints.size());
	claim.sphereCount = collision.sphereCount;
	claim.exemptSphereCount = collision.exemptSpheres;
	claim.colliderCount = static_cast<int>(collision.colliders.size());
	if (hasCollisionShapes && !collisionDropped)
		InstallClaimCollision(claim, collision);

	const int additionalJoints = claim.additionalJointCount;
	const int sphereCount = claim.sphereCount;
	const int exemptSpheres = claim.exemptSphereCount;
	const int colliderCount = claim.colliderCount;
	{
		const std::scoped_lock lock(stateMutex);
		// A token hdtSMP64 reuses must not leave the GPU backend holding the previous rig for it.
		gpuSolver.RemoveClaim(a_token);
		gpuSkinning.RemoveClaim(a_token);
		clothClaims.Remove(a_token);
		claimTrims[SmpPhysics::PathKey(path)].Add(boneCount);
		if (claim.cloth) {
			wornPlaceGuard.Forget(WornPlaceKey(claim));
			RegisterClothMeshes(claim.actorFormID, claim.cardGeometries);
		}
		claims.insert_or_assign(a_token, std::move(claim));
		++claimSetSerial;
	}
	logger::info("{} Claimed '{}' for token {} ({} of the file's {} bones kept, {} missing from the skeleton, {} in groups no joint holds; {} dynamic, {} extra joints, {} collision spheres, {} of {} start inside a collider and are exempt, {} colliders, {} fitted, {} defaulted, {} layer pairs exempt) in {} ms",
		kLogPrefix, path, a_token, boneCount, bonesInFile, bonesInFile - bonesOnSkeleton, bonesOnSkeleton - boneCount, dynamicCount, additionalJoints, sphereCount,
		exemptSpheres, sphereCount, colliderCount, collision.fitted, collision.defaulted, collision.layerExempted,
		std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - claimStart).count());
	return true;
}

std::shared_ptr<const SmpPhysics::ParseResult> SmpPhysicsFeature::GetParsedRig(const std::string& a_path)
{
	{
		const std::scoped_lock lock(stateMutex);
		if (const auto found = parsedRigs.find(a_path); found != parsedRigs.end())
			return found->second;
	}

	auto parsed = std::make_shared<SmpPhysics::ParseResult>(ReadPhysicsFile(a_path));
	for (const std::string& warning : parsed->warnings) {
		logger::warn("{} '{}': {}", kLogPrefix, a_path, warning);
		repairLog.Record(a_path, warning, {});
	}

	const std::scoped_lock lock(stateMutex);
	const auto entry = parsedRigs.try_emplace(a_path, std::move(parsed));
	healthChanges.fetch_add(1, std::memory_order_relaxed);
	return entry.first->second;
}

void SmpPhysicsFeature::RegisterBodyShapes(const hdt::IMeshClaimContext& a_context, const std::string& a_file,
	const std::vector<SmpPhysics::RigShape>& a_shapes)
{
	const RE::Actor* actor = a_context.getActor();
	if (!actor || a_shapes.empty())
		return;
	const RE::FormID formID = actor->GetFormID();
	const std::scoped_lock lock(stateMutex);
	std::vector<BodyShape>& known = bodyShapes[formID];
	bool added = false;
	for (const SmpPhysics::RigShape& shape : a_shapes) {
		const bool present = std::any_of(known.begin(), known.end(),
			[&](const BodyShape& body) { return body.file == a_file && body.shape.name == shape.name; });
		if (!present) {
			known.push_back({ a_file, shape });
			added = true;
		}
	}
	if (added && std::find(bodyShapeActors.begin(), bodyShapeActors.end(), formID) == bodyShapeActors.end())
		bodyShapeActors.push_back(formID);
}

void SmpPhysicsFeature::TallyClaim(const hdt::IMeshClaimContext& a_context, bool a_accepted)
{
	const char* path = a_context.getPhysicsFile();
	const RE::Actor* actor = a_context.getActor();
	const auto kind = a_context.getKind() == hdt::MeshKind::HeadPart ? SmpPhysics::ClaimTally::Kind::HeadPart : SmpPhysics::ClaimTally::Kind::Armor;
	const std::string_view reason = pendingDeclineReason.empty() ? std::string_view("declined without a reason (switched off for this actor, or refused by the claim gate)") : std::string_view(pendingDeclineReason);
	claimTally.Record(kind, actor ? actor->GetFormID() : 0, path && *path ? path : "<no physics file>", a_accepted, a_accepted ? std::string_view{} : reason);
}

json SmpPhysicsFeature::ClaimTallyJson() const
{
	const SmpPhysics::ClaimTally::Snapshot snapshot = claimTally.Take();
	json result = { { "armor", { { "attempts", snapshot.kinds[0].attempts }, { "accepts", snapshot.kinds[0].accepts }, { "declines", snapshot.kinds[0].declines } } },
		{ "headPart", { { "attempts", snapshot.kinds[1].attempts }, { "accepts", snapshot.kinds[1].accepts }, { "declines", snapshot.kinds[1].declines } } },
		{ "pairsAccepted", snapshot.pairsAccepted }, { "pairsDeclined", snapshot.pairsDeclined }, { "pairsTruncated", snapshot.pairsTruncated } };
	result["reasons"] = json::array();
	for (const auto& row : snapshot.reasons)
		result["reasons"].push_back({ { "reason", row.reason }, { "example", row.example }, { "declines", row.declines }, { "pairs", row.pairs }, { "armor", row.byKind[0] }, { "headPart", row.byKind[1] }, { "sampleFiles", row.sampleFiles } });
	result["files"] = json::array();
	for (const auto& row : snapshot.files)
		result["files"].push_back({ { "file", row.file }, { "attempts", row.attempts }, { "accepts", row.accepts }, { "declines", row.declines } });
	return result;
}

void SmpPhysicsFeature::SetCollisionOverride(const std::string& a_piece, const std::string& a_target, bool a_off)
{
	const std::scoped_lock lock(stateMutex);
	if (a_piece.empty() && a_target.empty()) {
		collisionOverrides.clear();
		return;
	}
	std::erase_if(collisionOverrides, [&](const SmpPhysics::CollisionOverride& a_override) { return a_override.piece == a_piece && a_override.target == a_target; });
	if (a_off)
		collisionOverrides.push_back({ a_piece, a_target });
}

void SmpPhysicsFeature::SetClothShape(const std::string& a_shape, bool a_enabled)
{
	if (Util::TrimAscii(a_shape).empty())
		return;
	const std::scoped_lock lock(stateMutex);
	std::erase_if(clothShapeOverrides, [&a_shape](const std::string& a_name) {
		return Util::IEquals(Util::TrimAscii(a_name), Util::TrimAscii(a_shape));
	});
	if (a_enabled)
		clothShapeOverrides.push_back(a_shape);
	clothClaims.SetOverrides(clothShapeOverrides);
}

void SmpPhysicsFeature::ClearClothShapes()
{
	const std::scoped_lock lock(stateMutex);
	clothShapeOverrides.clear();
	clothClaims.SetOverrides(clothShapeOverrides);
}

void SmpPhysicsFeature::SetClothDraw(bool a_enabled)
{
	const std::scoped_lock lock(stateMutex);
	clothClaims.SetDrawEnabled(a_enabled);
}

json SmpPhysicsFeature::ClothStatusJson()
{
	const std::scoped_lock lock(stateMutex);
	json instances = json::array();
	for (const SmpPhysics::ClothClaims::Status& status : clothClaims.GetStatus()) {
		instances.push_back({ { "token", status.token }, { "actor", status.actor }, { "shape", status.shape }, { "particles", status.particles },
			{ "edges", status.edges }, { "tethers", status.tethers }, { "pinned", status.pinned }, { "healthy", status.healthy }, { "reason", status.reason },
			{ "drawing", status.drawing }, { "drawReason", status.drawReason }, { "framesReason", status.framesReason }, { "sampled", status.sampled },
			{ "boundsMin", { status.boundsMin.x, status.boundsMin.y, status.boundsMin.z } },
			{ "boundsMax", { status.boundsMax.x, status.boundsMax.y, status.boundsMax.z } }, { "maxSpeed", status.maxSpeed },
			{ "covered", status.covered }, { "held", status.held }, { "heldAway", status.heldAway } });
	}
	return { { "mode", settings.ClothMode }, { "available", clothClaims.Available() }, { "unavailableReason", clothClaims.UnavailableReason() },
		{ "overrides", clothShapeOverrides }, { "instances", std::move(instances) } };
}

void SmpPhysicsFeature::ResetClaimTally()
{
	claimTally.Reset();
}

void SmpPhysicsFeature::RecordDecline(const std::string& a_file, const std::string& a_reason)
{
	pendingDeclineReason = a_reason;
	bool shouldLog = false;
	{
		const std::scoped_lock lock(stateMutex);
		const auto existing = declinedFiles.find(a_file);
		if (existing != declinedFiles.end()) {
			if (existing->second != a_reason) {
				existing->second = a_reason;
				shouldLog = true;
			}
		} else if (declinedFiles.size() < kMaxDeclinedFiles) {
			declinedFiles.emplace(a_file, a_reason);
			shouldLog = true;
		}
	}
	if (shouldLog) {
		healthChanges.fetch_add(1, std::memory_order_relaxed);
		logger::info("{} Declined '{}': {}", kLogPrefix, a_file, a_reason);
	}
	if (SmpPhysics::RepairLog::IsFileFault(a_reason))
		repairLog.Record(a_file, a_reason, a_reason == SmpPhysics::kMissingFileReason ? "nothing to simulate; hdtSMP64 skips a missing file too" : "not simulated here; hdtSMP64 simulates it instead");
}

void SmpPhysicsFeature::ReleaseMesh(std::uint64_t a_token)
{
	const std::scoped_lock lock(stateMutex);
	gpuSolver.RemoveClaim(a_token);
	gpuSkinning.RemoveClaim(a_token);
	clothClaims.Remove(a_token);
	claims.erase(a_token);
	++claimSetSerial;
}

json SmpPhysicsFeature::QueueWindProbe(const json& a_args)
{
	WindProbeRequest request;
	request.actor = a_args.value("actorFormID", 0u);
	if (a_args.contains("elevations") && a_args["elevations"].is_array()) {
		for (const auto& value : a_args["elevations"]) {
			if (value.is_number() && request.elevations.size() < kMaxProbeElevations)
				request.elevations.push_back(Util::ClampFinite(value.get<float>(), -kMaxProbeElevation, kMaxProbeElevation, 0.0f));
		}
	}
	if (request.elevations.empty())
		request.elevations.assign(kDefaultProbeElevations.begin(), kDefaultProbeElevations.end());
	if (a_args.contains("azimuth") && a_args["azimuth"].is_number())
		request.azimuthDegrees = Util::ClampFinite(a_args["azimuth"].get<float>(), -kMaxProbeAzimuth, kMaxProbeAzimuth, 0.0f);
	request.reach = std::clamp(a_args.value("reach", kDefaultProbeReach), kMinProbeReach, kMaxProbeReach);
	const std::scoped_lock lock(windProbeMutex);
	windProbeRequest = std::move(request);
	windProbeResult = { { "pending", true } };
	return windProbeResult;
}

json SmpPhysicsFeature::WindProbeResult() const
{
	const std::scoped_lock lock(windProbeMutex);
	return windProbeResult;
}

json SmpPhysicsFeature::QueueWorldPool(const json& a_args)
{
	WorldPoolRequest request;
	request.actor = a_args.value("actorFormID", 0u);
	if (request.actor == 0) {
		const auto* player = RE::PlayerCharacter::GetSingleton();
		request.actor = player ? player->GetFormID() : 0u;
	}
	request.radius = std::clamp(a_args.value("radius", 300.0f), 50.0f, 1500.0f);
	const std::scoped_lock lock(worldPoolMutex);
	worldPoolRequest = request;
	worldPoolResult = { { "pending", true } };
	return worldPoolResult;
}

json SmpPhysicsFeature::WorldPoolResult() const
{
	const std::scoped_lock lock(worldPoolMutex);
	return worldPoolResult;
}

void SmpPhysicsFeature::RunWorldPoolGather()
{
	std::optional<WorldPoolRequest> request;
	{
		const std::scoped_lock lock(worldPoolMutex);
		request.swap(worldPoolRequest);
	}
	if (!request)
		return;
	json result;
	auto* actor = RE::TESForm::LookupByID<RE::Actor>(request->actor);
	if (!actor)
		result = { { "error", "the actor is not loaded" } };
	else
		result = SmpPhysics::ReportWorldPool(*actor, request->radius);
	result["pending"] = false;
	const std::scoped_lock lock(worldPoolMutex);
	worldPoolResult = std::move(result);
}

void SmpPhysicsFeature::RefreshWorldPool()
{
	const auto* player = globals::game::player;
	auto* cell = settings.WorldGeometry && player ? player->GetParentCell() : nullptr;
	RE::bhkWorld* world = cell ? cell->GetbhkWorld() : nullptr;
	std::uint32_t space = 0;
	if (world) {
		const auto* worldSpace = cell->IsInteriorCell() ? nullptr : cell->GetRuntimeData().worldSpace;
		space = worldSpace ? worldSpace->formID : cell->formID;
	}

	std::vector<RE::FormID> actors;
	if (world) {
		const std::scoped_lock lock(stateMutex);
		for (const auto& [token, claim] : claims) {
			if (claim.actorFormID && !claim.inactive && !claim.culled())
				actors.push_back(claim.actorFormID);
		}
	}
	std::ranges::sort(actors);
	actors.erase(std::ranges::unique(actors).begin(), actors.end());

	std::vector<SmpPhysics::Vec3> centres;
	for (const RE::FormID formID : actors) {
		const auto* actor = RE::TESForm::LookupByID<RE::Actor>(formID);
		const auto* actorCell = actor && actor->Is3DLoaded() ? actor->GetParentCell() : nullptr;
		if (!actorCell || actorCell->GetbhkWorld() != world)
			continue;
		const RE::NiPoint3 position = actor->GetPosition();
		centres.push_back({ position.x, position.y, position.z + SmpPhysics::kWorldCentreHeight });
	}

	auto pool = worldFeed.Update(world, space, centres, std::chrono::steady_clock::now());
	if (!world && !pool)
		return;
	const std::scoped_lock lock(stateMutex);
	if (pool)
		gpuSolver.SetWorldPool(std::move(*pool));
	worldFeedReport = worldFeed.Report();
}

void SmpPhysicsFeature::RunWindProbe()
{
	std::optional<WindProbeRequest> request;
	{
		const std::scoped_lock lock(windProbeMutex);
		request.swap(windProbeRequest);
	}
	if (!request)
		return;
	json result = { { "pending", false } };
	auto* actor = RE::TESForm::LookupByID<RE::Actor>(request->actor);
	if (!actor || !actor->Is3DLoaded()) {
		result["error"] = "the actor is not loaded";
	} else {
		const RE::NiPoint3 origin = HeadOrigin(*actor);
		float azimuth = request->azimuthDegrees;
		if (!std::isfinite(azimuth)) {
			SmpPhysics::Vec3 wind{};
			{
				const std::scoped_lock lock(stateMutex);
				for (const auto& entry : claims) {
					if (entry.second.actorFormID == request->actor) {
						wind = entry.second.wind;
						break;
					}
				}
			}
			azimuth = SmpPhysics::Length(wind) > 0.0f ? std::atan2(-wind.y, -wind.x) * kDegreesPerRadian : 0.0f;
		}
		const float heading = azimuth / kDegreesPerRadian;
		result["origin"] = { origin.x, origin.y, origin.z };
		result["azimuth"] = azimuth;
		result["rays"] = json::array();
		for (const float elevationDegrees : request->elevations) {
			const float elevation = elevationDegrees / kDegreesPerRadian;
			const RE::NiPoint3 direction{ std::cos(elevation) * std::cos(heading), std::cos(elevation) * std::sin(heading), std::sin(elevation) };
			json ray = { { "elevation", elevationDegrees }, { "distance", -1.0f }, { "reference", 0 } };
			if (const auto hit = Util::FirstOccluder(*actor, origin, origin + direction * request->reach)) {
				ray["distance"] = hit->distance;
				ray["reference"] = hit->reference;
				if (auto* reference = hit->reference ? RE::TESForm::LookupByID<RE::TESObjectREFR>(hit->reference) : nullptr) {
					ray["formType"] = static_cast<int>(reference->GetFormType());
					ray["name"] = reference->GetDisplayFullName();
					ray["baseFormId"] = reference->GetBaseObject() ? reference->GetBaseObject()->GetFormID() : 0u;
				}
			}
			result["rays"].push_back(std::move(ray));
		}
	}
	const std::scoped_lock lock(windProbeMutex);
	windProbeResult = std::move(result);
}

void SmpPhysicsFeature::UpdateWind(float a_frameDelta)
{
	windClock = SmpPhysics::AdvanceWindClock(windClock, windClockPin, a_frameDelta);
	windCooldown -= a_frameDelta;
	if (windCooldown <= 0.0f) {
		windCooldown = kWindTick;
		const auto* player = globals::game::player;
		const auto* cell = player ? player->GetParentCell() : nullptr;
		const auto* worldSpace = cell ? cell->GetRuntimeData().worldSpace : nullptr;
		windOutdoors = worldSpace != nullptr &&
		               std::find(kNotExteriorWorlds.begin(), kNotExteriorWorlds.end(), worldSpace->formID) == kNotExteriorWorlds.end();
	}

	std::vector<float3> positions;
	std::vector<Claim*> owners;
	for (auto& entry : claims) {
		Claim& claim = entry.second;
		claim.wind = {};
		if (!windOutdoors || !(settings.WindStrength > 0.0f) || claim.firstKinematicBone < 0 || claim.nodes.size() <= static_cast<std::size_t>(claim.firstKinematicBone))
			continue;
		const auto* node = claim.nodes[static_cast<std::size_t>(claim.firstKinematicBone)].get();
		if (!node)
			continue;
		positions.push_back({ node->world.translate.x, node->world.translate.y, node->world.translate.z });
		owners.push_back(&claim);
	}
	if (positions.empty())
		return;
	std::vector<Wind::PublishedWindSample> samples(positions.size());
	if (!globals::features::wind.SamplePublishedWind(positions, samples))
		return;
	const float scale = settings.WindStrength * SmpPhysics::kWindSpeedPerStrength;
	for (std::size_t index = 0; index < owners.size(); ++index) {
		const float3& field = samples[index].wind;
		SmpPhysics::Vec3 wind{ field.x * scale, field.y * scale, field.z * scale };
		const float magnitude = SmpPhysics::Length(wind);
		if (!std::isfinite(magnitude))
			continue;
		owners[index]->wind = magnitude > SmpPhysics::kMaxWindSpeed ? wind * (SmpPhysics::kMaxWindSpeed / magnitude) : wind;
	}
}

void SmpPhysicsFeature::UpdateClaimWindExposure(Claim& a_claim, float a_frameDelta)
{
	if (a_claim.steppedFrames <= 1)
		a_claim.windProbeTimer = kWindTick * static_cast<float>(a_claim.token % kWindProbeSlots) / static_cast<float>(kWindProbeSlots);
	a_claim.windProbeTimer -= a_frameDelta;
	if (a_claim.windProbeTimer <= 0.0f) {
		a_claim.windProbeTimer = kWindTick;
		a_claim.windWorldExposure = 1.0f;
		a_claim.windSelfExposure = 1.0f;
		const float magnitude = SmpPhysics::Length(a_claim.wind);
		auto* actor = a_claim.actorFormID != 0 ? RE::TESForm::LookupByID<RE::Actor>(a_claim.actorFormID) : nullptr;
		if (actor && magnitude > 0.0f) {
			const RE::NiPoint3 origin = HeadOrigin(*actor);
			const RE::NiPoint3 towardSource{ -a_claim.wind.x / magnitude, -a_claim.wind.y / magnitude, -a_claim.wind.z / magnitude };
			const WindShelter::Estimate shelter = WindShelter::EstimateShelter(*actor, origin, RE::NiPoint3{ a_claim.wind.x, a_claim.wind.y, a_claim.wind.z });
			a_claim.windWorldExposure = shelter.exposure;
			a_claim.windRayHits = shelter.hitDistance;
			a_claim.windHitDistance = shelter.blockerDistance;
			a_claim.windHitReference = shelter.blockerReference;

			std::vector<SmpPhysics::Vec3> samples;
			const std::size_t stride = std::max<std::size_t>(1, a_claim.nodes.size() / kWindShelterSamples);
			for (std::size_t index = 0; index < a_claim.nodes.size(); index += stride) {
				const auto* node = a_claim.nodes[index].get();
				if (node && !a_claim.parsed->rig.bones[index].kinematic)
					samples.push_back({ node->world.translate.x, node->world.translate.y, node->world.translate.z });
			}
			const SmpPhysics::Vec3 toward{ towardSource.x, towardSource.y, towardSource.z };
			a_claim.windSelfExposure = SmpPhysics::SelfWindExposure(a_claim.colliders, a_claim.surfaces, a_claim.driverWorld, samples, toward, SmpPhysics::kSelfShelterReach);
		}
		a_claim.windTarget = a_claim.windWorldExposure * a_claim.windSelfExposure;
	}
	const float next = a_claim.windFactor + (a_claim.windTarget - a_claim.windFactor) * kWindExposureEasing;
	a_claim.windFactor = std::abs(a_claim.windTarget - next) < kWindExposureSnap ? a_claim.windTarget : next;
}

void SmpPhysicsFeature::ApplyCulling()
{
	const RE::NiPoint3 eye = Util::GetAverageEyePosition();
	constexpr float kKeepBias = 1.1f;  // A claim already inside the budget keeps its place against one about as near, so two never trade places every frame.
	struct Ranked
	{
		Claim* claim;
		float key;
		SmpPhysics::ClaimTier tier{ SmpPhysics::ClaimTier::Other };
	};
	std::vector<Ranked> live;
	live.reserve(claims.size());
	for (auto& entry : claims) {
		Claim& claim = entry.second;
		const bool wasCulled = claim.culledByBudget;
		claim.culledByBudget = false;
		if (claim.inactive || claim.settling.stopped || claim.firstKinematicBone < 0)
			continue;
		const auto* node = claim.nodes[static_cast<std::size_t>(claim.firstKinematicBone)].get();
		if (!node)
			continue;
		claim.lastCameraDistance = node->world.translate.GetDistance(eye);
		if (settings.CullOffscreen && claim.lastCameraDistance > kOffscreenKeepDistance &&
			!Util::SphereInViewFrustum(node->world.translate, claim.culledOffscreen ? kOffscreenResumeMargin : kOffscreenMargin))
			++claim.offscreenFrames;
		else
			claim.offscreenFrames = 0;
		claim.culledOffscreen = claim.offscreenFrames >= kOffscreenCullFrames;
		if (claim.culledOffscreen)
			continue;
		live.push_back({ &claim, claim.lastCameraDistance * (wasCulled ? kKeepBias : 1.0f) });
	}
	const auto budget = static_cast<std::size_t>(settings.MaxSimulatedClaims);
	if (live.size() <= budget)
		return;
	for (Ranked& ranked : live)
		ranked.tier = ClaimTierOf(ranked.claim->actorFormID);
	std::sort(live.begin(), live.end(), [](const Ranked& a_left, const Ranked& a_right) {
		return SmpPhysics::RanksBefore({ a_left.tier, a_left.key }, { a_right.tier, a_right.key });
	});
	for (std::size_t index = budget; index < live.size(); ++index)
		live[index].claim->culledByBudget = true;
}

void SmpPhysicsFeature::WearWig(int a_index)
{
	if (auto* task = SKSE::GetTaskInterface())
		task->AddTask([this, a_index] { crowdWigs.WearNow(TestBench::GetCrowd(), a_index); });
}

void SmpPhysicsFeature::TakeOffCrowdWigs()
{
	if (auto* task = SKSE::GetTaskInterface())
		task->AddTask([this] { crowdWigs.TakeOffNow(TestBench::GetCrowd()); });
}

namespace
{
	RE::Actor* HairTargetActor(std::uint32_t a_formID)
	{
		return a_formID ? RE::TESForm::LookupByID<RE::Actor>(a_formID) : RE::PlayerCharacter::GetSingleton();
	}
}

void SmpPhysicsFeature::WearOnTarget(SmpPhysics::TargetItem a_item, int a_index)
{
	if (auto* task = SKSE::GetTaskInterface()) {
		task->AddTask([this, a_item, a_index] {
			auto* actor = HairTargetActor(hairTarget.FormID());
			if (!actor || a_index < 0)
				return;
			const auto index = static_cast<std::size_t>(a_index);
			switch (a_item) {
			case SmpPhysics::TargetItem::Armor:
				TestBench::GetCrowd().DressArmorOn(*actor, index);
				break;
			case SmpPhysics::TargetItem::Cloak:
				TestBench::GetCrowd().DressCloakOn(*actor, index);
				break;
			case SmpPhysics::TargetItem::HairPart:
				crowdHairParts.SetActorNow(TestBench::GetCrowd(), *actor, a_index);
				break;
			default:
				crowdWigs.WearOn(*actor, a_index);
			}
		});
	}
}

void SmpPhysicsFeature::ApplyTargetHairColor(std::string a_color)
{
	if (auto* task = SKSE::GetTaskInterface())
		task->AddTask([this, color = std::move(a_color)] {
			if (auto* actor = HairTargetActor(hairTarget.FormID()))
				crowdWigs.SetActorHairColorNow(TestBench::GetCrowd(), *actor, color);
		});
}

void SmpPhysicsFeature::RestoreTarget(SmpPhysics::TargetItem a_item)
{
	if (auto* task = SKSE::GetTaskInterface()) {
		task->AddTask([this, a_item] {
			auto* actor = HairTargetActor(hairTarget.FormID());
			if (!actor)
				return;
			switch (a_item) {
			case SmpPhysics::TargetItem::Armor:
				TestBench::GetCrowd().RestoreActor(*actor);
				break;
			case SmpPhysics::TargetItem::Cloak:
				TestBench::GetCrowd().TakeOffCloaks(*actor);
				break;
			case SmpPhysics::TargetItem::HairPart:
				crowdHairParts.RestoreActorNow(TestBench::GetCrowd(), *actor);
				break;
			default:
				crowdWigs.TakeOff(*actor);
			}
		});
	}
}

void SmpPhysicsFeature::SetBodyContactProbe(const json& a_args)
{
	using Probe = BodyContactProbe;
	const std::scoped_lock lock(stateMutex);
	bodyContactProbe.active = a_args.value("enabled", true);
	bodyContactProbe.actorFormID = a_args.value("actorFormID", 0u);
	bodyContactProbe.length = Util::ClampFinite(a_args.value("length", Probe::kDefaultLength), 0.0f, Probe::kMaxExtent, Probe::kDefaultLength);
	bodyContactProbe.radius = Util::ClampFinite(a_args.value("radius", Probe::kDefaultRadius), kMinProbeRadius, Probe::kMaxExtent, Probe::kDefaultRadius);
	bodyContactProbe.offset = {};
	if (a_args.contains("offset") && a_args["offset"].is_array() && a_args["offset"].size() == 3) {
		float offset[3]{};
		for (std::size_t axis = 0; axis < 3; ++axis) {
			const json& value = a_args["offset"][axis];
			offset[axis] = value.is_number() ? Util::ClampFinite(value.get<float>(), -Probe::kMaxExtent, Probe::kMaxExtent, 0.0f) : 0.0f;
		}
		bodyContactProbe.offset = { offset[0], offset[1], offset[2] };
	}
}

/** @brief A sphere in world space that holds a claim's hair. */
struct HairBound
{
	RE::NiPoint3 center;
	float radius = 0.0f;
};

SmpPhysics::Transform SmpPhysicsFeature::Claim::BoneWorld(std::size_t a_bone) const
{
	if (a_bone >= nodes.size() || !nodes[a_bone] || !parsed)
		return {};
	if (!parsed->rig.bones[a_bone].kinematic && a_bone < treeKinematicParent.size()) {
		const int root = treeKinematicParent[a_bone];
		if (gpuRegistered && gpuLastBones.size() == nodes.size() && root >= 0 && static_cast<std::size_t>(root) < nodes.size() && nodes[static_cast<std::size_t>(root)])
			return ToSolverTransform(nodes[static_cast<std::size_t>(root)]->world) * gpuLastBones[a_bone];
	}
	return ToSolverTransform(nodes[a_bone]->world);
}

std::vector<std::optional<SmpPhysics::Vec3>> SmpPhysicsFeature::Claim::BonePositions() const
{
	std::vector<std::optional<SmpPhysics::Vec3>> positions(nodes.size());
	for (std::size_t bone = 0; bone < nodes.size(); ++bone) {
		if (nodes[bone])
			positions[bone] = BoneWorld(bone).translation;
	}
	return positions;
}

/** @brief A sphere around every bone of a claim: the centre of its nodes and how far the farthest one lies from it, plus a margin. */
static HairBound MeasureHairBound(const std::vector<RE::NiPointer<RE::NiAVObject>>& a_nodes, const RE::NiPoint3& a_fallbackCenter)
{
	RE::NiPoint3 sum{};
	std::size_t count = 0;
	for (const auto& node : a_nodes) {
		if (!node)
			continue;
		sum += node->world.translate;
		++count;
	}
	if (count == 0)
		return { a_fallbackCenter, kHairScreenRadius };
	const RE::NiPoint3 center = sum / static_cast<float>(count);
	float farthest = 0.0f;
	for (const auto& node : a_nodes) {
		if (node)
			farthest = std::max(farthest, (node->world.translate - center).Length());
	}
	return { center, std::min(farthest + kHairBoundMargin, kMaxHairBoundRadius) };
}

/** @brief The stretch of hair a bone carries: from its origin to its first dynamic child's, or past its origin by half the last segment for a tip. */
static bool StrandSegmentOf(const std::vector<std::optional<SmpPhysics::Vec3>>& a_positions, const SmpPhysics::SmpRig& a_rig, std::size_t a_bone,
	SmpPhysics::Vec3& a_start, SmpPhysics::Vec3& a_end)
{
	const auto position = [&a_positions](std::size_t a_index, SmpPhysics::Vec3& a_out) {
		if (a_index >= a_positions.size() || !a_positions[a_index])
			return false;
		a_out = *a_positions[a_index];
		return true;
	};
	if (!position(a_bone, a_start))
		return false;
	for (const SmpPhysics::RigJoint& joint : a_rig.joints) {
		if (joint.parent == static_cast<int>(a_bone) && joint.child >= 0 && !a_rig.bones[static_cast<std::size_t>(joint.child)].kinematic)
			return position(static_cast<std::size_t>(joint.child), a_end);
	}
	for (const SmpPhysics::RigJoint& joint : a_rig.joints) {
		SmpPhysics::Vec3 parent;
		if (joint.child == static_cast<int>(a_bone) && joint.parent >= 0 && position(static_cast<std::size_t>(joint.parent), parent)) {
			a_end = a_start + (a_start - parent) * kTipSegmentExtension;
			return true;
		}
	}
	return false;
}

/** @brief The position a strand hangs from and how long it is from there to the held bone and point at rest; false when the rig does not say. */
static bool StrandReachOf(const SmpPhysics::SmpRig& a_rig, const std::vector<SmpPhysics::Transform>& a_restPose, std::size_t a_bone,
	const SmpPhysics::Vec3& a_heldLocal, std::size_t& a_rootBone, float& a_length)
{
	if (a_bone >= a_rig.bones.size() || a_bone >= a_restPose.size())
		return false;
	std::vector<int> parentOf(a_rig.bones.size(), -1);
	for (const SmpPhysics::RigJoint& joint : a_rig.joints) {
		if (joint.child >= 0 && static_cast<std::size_t>(joint.child) < parentOf.size())
			parentOf[static_cast<std::size_t>(joint.child)] = joint.parent;
	}
	float length = SmpPhysics::Length(a_heldLocal);
	std::size_t bone = a_bone;
	for (std::size_t guard = 0; guard < a_rig.bones.size(); ++guard) {
		const int parent = parentOf[bone];
		if (parent < 0 || static_cast<std::size_t>(parent) >= a_restPose.size())
			return false;
		length += SmpPhysics::Length(a_restPose[bone].translation - a_restPose[static_cast<std::size_t>(parent)].translation);
		if (a_rig.bones[static_cast<std::size_t>(parent)].kinematic) {
			a_rootBone = static_cast<std::size_t>(parent);
			a_length = length;
			return true;
		}
		bone = static_cast<std::size_t>(parent);
	}
	return false;
}

/** @brief The first dynamic bone of the chain a bone belongs to, so every stretch of one hair card counts as one strand. */
static std::uint32_t StrandGroupOf(const SmpPhysics::SmpRig& a_rig, const std::vector<int>& a_parentOf, std::size_t a_bone)
{
	std::size_t bone = a_bone;
	for (std::size_t guard = 0; guard < a_rig.bones.size(); ++guard) {
		const int parent = a_parentOf[bone];
		if (parent < 0 || a_rig.bones[static_cast<std::size_t>(parent)].kinematic)
			break;
		bone = static_cast<std::size_t>(parent);
	}
	return static_cast<std::uint32_t>(bone);
}

/** @brief The sphere cast HIGGS makes from a hand's palm to pick what it will grab: where it starts and which way the palm faces. */
struct PalmCastFrame
{
	SmpPhysics::Vec3 origin;
	SmpPhysics::Vec3 normal;
	SmpPhysics::Vec3 fingers;  ///< Unit vector along the open fingers.
	SmpPhysics::HiggsCast size;
	SmpPhysics::Vec3 middle;  ///< Halfway along the cast.
};

static PalmCastFrame PalmCastOf(const RE::NiAVObject& a_hand, bool a_left)
{
	SmpPhysics::Vec3 vector = SmpPhysics::kHiggsPalmVector;
	SmpPhysics::Vec3 offset = SmpPhysics::kHiggsPalmPosition;
	if (a_left) {
		vector.x = -vector.x;
		offset.x = -offset.x;
	}
	const RE::NiMatrix3& rotation = a_hand.world.rotate;
	const RE::NiPoint3 normal = rotation * RE::NiPoint3{ vector.x, vector.y, vector.z };
	const RE::NiPoint3 origin = a_hand.world.translate + rotation * (RE::NiPoint3{ offset.x, offset.y, offset.z } * a_hand.world.scale);
	const RE::NiPoint3 fingers = rotation * RE::NiPoint3{ 0.0f, 0.0f, 1.0f };
	PalmCastFrame cast{ { origin.x, origin.y, origin.z }, SmpPhysics::Normalized({ normal.x, normal.y, normal.z }), SmpPhysics::Normalized({ fingers.x, fingers.y, fingers.z }),
		SmpPhysics::MakeHiggsCast(Util::Higgs::GetSetting("NearCastRadius"), Util::Higgs::GetSetting("NearCastDistance")) };
	cast.middle = cast.origin + cast.normal * (cast.size.distance * 0.5f);
	return cast;
}

/** @brief The view of flat Skyrim. */
struct ViewLine
{
	SmpPhysics::Transform start;  ///< Turned as the camera is, and level with the player's head, so that nothing between the two counts in third person.
	SmpPhysics::Vec3 direction;

	/** @brief The frame of a hand held out along the view. */
	[[nodiscard]] SmpPhysics::Transform At(float a_along) const { return { start.rotation, start.translation + direction * a_along }; }
};

static std::optional<ViewLine> ViewLineOf()
{
	const auto* camera = RE::Main::WorldRootCamera();
	const auto* player = globals::game::player;
	if (!camera || !player || !player->Is3DLoaded())
		return std::nullopt;
	const RE::NiPoint3 forward = camera->world.rotate * RE::NiPoint3{ 1.0f, 0.0f, 0.0f };
	const RE::NiPoint3 head = player->GetLookingAtLocation();
	ViewLine view{ ToSolverTransform(camera->world), SmpPhysics::Normalized({ forward.x, forward.y, forward.z }) };
	const float toHead = SmpPhysics::Dot(SmpPhysics::Vec3{ head.x, head.y, head.z } - view.start.translation, view.direction);
	view.start = view.At(std::max(toHead, 0.0f));
	return view;
}

/** @brief How far along a cast the nearest body part of anyone but the player is. */
static std::optional<float> BodyAlong(const SmpPhysics::Vec3& a_origin, const SmpPhysics::Vec3& a_direction, const SmpPhysics::HiggsCast& a_cast)
{
	std::optional<float> nearest;
	for (const Util::BodyCapsules::Capsule& capsule : Util::BodyCapsules::GetTracker().GetCapsules()) {
		if (capsule.owner == kPlayerFormID)
			continue;
		const SmpPhysics::Vec3 start{ capsule.pointA.x, capsule.pointA.y, capsule.pointA.z };
		const SmpPhysics::Vec3 end{ capsule.pointB.x, capsule.pointB.y, capsule.pointB.z };
		if (const auto hit = SmpPhysics::PalmCastHit(a_origin, a_direction, start, end, capsule.radius, a_cast)) {
			const float surface = std::max(*hit - capsule.radius, 0.0f);
			if (!nearest || surface < *nearest)
				nearest = surface;
		}
	}
	return nearest;
}

/** @brief The middle line of a hand whose open fingers point along a_fingers, as thick as the hand mesh was found to be on average. */
static SmpPhysics::HandLine HandLineOf(const RE::NiAVObject& a_hand, const SmpPhysics::Vec3& a_fingers)
{
	const auto& tracker = Util::BodyCapsules::GetTracker();
	const SmpPhysics::Vec3 wrist = ToSolverTransform(a_hand.world).translation;
	return { wrist, wrist + a_fingers * SmpPhysics::kHandLength, (tracker.GetAveragePalmRadius() + tracker.GetAverageFingerRadius()) * 0.5f };
}

void SmpPhysicsFeature::ReleaseGrabState()
{
	auto* higgs = Util::Higgs::GetInterface();
	for (std::size_t side = 0; side < heldPins.size(); ++side) {
		LetGo(side);
		if (higgs && higgsHandDisabled[side])
			higgs->EnableHand(side == 0);
		higgsHandDisabled[side] = false;
		gripReport.hands[side].target = SmpPhysics::PalmTarget::None;
	}
	SmpPhysics::ReadyWeaponGate::SetHeldHands(0);
	SmpPhysics::ActivateGate::SetTarget({});
	SmpPhysics::ActivateGate::LetGo();
}

void SmpPhysicsFeature::LetGo(std::size_t a_side)
{
	for (const HeldPin& pin : heldPins[a_side]) {
		if (const auto found = claims.find(pin.token); found != claims.end()) {
			found->second.releasedSides |= 1 << a_side;
			found->second.releasedFrames[a_side] = 0;
		}
	}
	heldPins[a_side].clear();
	EndHdtHolds(a_side);
	grabOverstretchSeconds[a_side] = 0.0f;
	grabOverreachSeconds[a_side] = 0.0f;
}

void SmpPhysicsFeature::EndHdtHolds(std::size_t a_side)
{
	for (const HdtHold& hold : heldHdt[a_side]) {
		if (hold.handle != 0)
			hdtHandlesToEnd.push_back(hold.handle);
	}
	heldHdt[a_side].clear();
}

static std::string_view PalmTargetName(SmpPhysics::PalmTarget a_target)
{
	switch (a_target) {
	case SmpPhysics::PalmTarget::Hair:
		return "hair";
	case SmpPhysics::PalmTarget::Other:
		return "other";
	default:
		return "none";
	}
}

/** @brief What holds strands on a side, for the log. */
static std::string_view HolderName(std::size_t a_side)
{
	if (!globals::game::isVR)
		return "view";
	return a_side == 0 ? "left hand" : "right hand";
}

static std::string_view StrandKindName(hdt::StrandKind a_kind)
{
	switch (a_kind) {
	case hdt::StrandKind::HeadPart:
		return "hair";
	case hdt::StrandKind::Armor:
		return "armor";
	case hdt::StrandKind::Wig:
		return "wig";
	case hdt::StrandKind::Plugin:
		return "banner or other plugin cloth";
	default:
		return "unknown";
	}
}

std::string SmpPhysicsFeature::DescribeHeld(std::size_t a_side) const
{
	std::set<std::string> names;
	for (const HeldPin& pin : heldPins[a_side]) {
		if (const auto found = claims.find(pin.token); found != claims.end())
			names.insert(found->second.physicsFile);
	}
	for (const HdtHold& hold : heldHdt[a_side])
		names.insert(std::format("hdtSMP64 {}", StrandKindName(hold.kind)));
	std::string result;
	for (const std::string& name : names)
		result += (result.empty() ? "" : ", ") + name;
	return result;
}

void SmpPhysicsFeature::RunHdtGrip()
{
	if (!gripService)
		return;
	const bool active = settings.Enabled && (UsesHands() || GrabsByView());
	std::vector<std::uint32_t> ending;
	std::array<std::vector<HdtHold>, 2> holds;
	{
		const std::scoped_lock lock(stateMutex);
		if (!active) {
			for (std::size_t side = 0; side < heldHdt.size(); ++side)
				EndHdtHolds(side);
		}
		ending.swap(hdtHandlesToEnd);
		holds = heldHdt;
	}
	for (const std::uint32_t handle : ending)
		gripService->endHold(handle);
	if (!active) {
		const std::scoped_lock lock(stateMutex);
		for (auto& strands : hdtStrands)
			strands.clear();
		return;
	}

	for (auto& sideHolds : holds) {
		for (HdtHold& hold : sideHolds) {
			const hdt::Vec3 target{ hold.target.x, hold.target.y, hold.target.z };
			hdt::StrandHoldState state;
			if (hold.handle == 0) {
				hdt::StrandHold request;
				request.system = hold.system;
				request.generation = hold.generation;
				request.bone = hold.bone;
				request.hand = static_cast<std::uint8_t>(&sideHolds == &holds[1] ? 1 : 0);
				request.target = target;
				gripService->beginHold(request, state);
			} else {
				gripService->updateHold(hold.handle, target, state);
			}
			hold.handle = state.handle;
			hold.tension = state.tension;
			hold.refused = state.handle == 0;
		}
	}

	std::array<std::vector<hdt::StrandSegment>, 2> strands;
	const auto query = [&](std::size_t a_side, const SmpPhysics::Vec3& a_middle, float a_radius) {
		strands[a_side].resize(kHdtQueryCapacity);
		const std::uint32_t found = gripService->queryStrands({ a_middle.x, a_middle.y, a_middle.z }, a_radius, strands[a_side].data(), kHdtQueryCapacity);
		strands[a_side].resize(std::min(found, kHdtQueryCapacity));
	};
	const auto& tracker = Util::BodyCapsules::GetTracker();
	for (std::size_t side = 0; side < strands.size(); ++side) {
		if (const RE::NiAVObject* handNode = tracker.GetHandNode(side == 0))
			query(side, PalmCastOf(*handNode, side == 0).middle, SmpPhysics::kHdtQueryRadius);
	}
	if (GrabsByView() && (SmpPhysics::ActivateGate::IsDown() || SmpPhysics::ActivateGate::IsClosed())) {
		if (const auto view = ViewLineOf())
			query(kViewSide, view->At(SmpPhysics::kViewReach * 0.5f).translation, SmpPhysics::kViewReach * 0.5f + SmpPhysics::kHdtQueryRadius);
	}

	const std::scoped_lock lock(stateMutex);
	for (std::size_t side = 0; side < holds.size(); ++side) {
		for (const HdtHold& sent : holds[side]) {
			const auto live = std::ranges::find_if(heldHdt[side], [&sent](const HdtHold& a_hold) { return a_hold.system == sent.system && a_hold.bone == sent.bone; });
			if (live == heldHdt[side].end()) {
				if (sent.handle != 0)
					hdtHandlesToEnd.push_back(sent.handle);
				continue;
			}
			live->handle = sent.handle;
			live->tension = sent.tension;
			live->refused = sent.refused;
		}
	}
	hdtStrands = std::move(strands);
}

bool SmpPhysicsFeature::UsesHands() const
{
	return globals::game::isVR && settings.BodyContacts && (settings.GrabStrands || settings.HapticStrength > 0.0f);
}

bool SmpPhysicsFeature::GrabsByView() const
{
	return !globals::game::isVR && settings.BodyContacts && settings.GrabStrands;
}

static SmpPhysics::HapticMaterial MaterialOf(hdt::StrandKind a_kind) noexcept
{
	switch (a_kind) {
	case hdt::StrandKind::HeadPart:
	case hdt::StrandKind::Wig:
		return SmpPhysics::HapticMaterial::Hair;
	case hdt::StrandKind::Plugin:
		return SmpPhysics::HapticMaterial::Banner;
	default:
		return SmpPhysics::HapticMaterial::Cloth;
	}
}

std::vector<SmpPhysics::GrabCandidate> SmpPhysicsFeature::StrandsNearHand(std::size_t a_side, const SmpPhysics::Vec3& a_middle, float a_reach, std::size_t& a_ownCount) const
{
	const RE::NiPoint3 middle{ a_middle.x, a_middle.y, a_middle.z };
	std::vector<SmpPhysics::GrabCandidate> strands;
	for (const auto& entry : claims) {
		const Claim& claim = entry.second;
		if (claim.inactive || claim.culled() || !claim.parsed)
			continue;
		const HairBound bound = MeasureHairBound(claim.nodes, middle);
		if ((bound.center - middle).Length() > bound.radius + a_reach + kGrabNearClaimMargin)
			continue;
		const SmpPhysics::SmpRig& rig = claim.parsed->rig;
		std::vector<int> parentOf(rig.bones.size(), -1);
		for (const SmpPhysics::RigJoint& joint : rig.joints) {
			if (joint.child >= 0 && static_cast<std::size_t>(joint.child) < parentOf.size())
				parentOf[static_cast<std::size_t>(joint.child)] = joint.parent;
		}
		const auto positions = claim.BonePositions();
		for (std::size_t bone = 0; bone < rig.bones.size() && bone < claim.nodes.size(); ++bone) {
			if (rig.bones[bone].kinematic || !claim.nodes[bone])
				continue;
			SmpPhysics::Vec3 start;
			SmpPhysics::Vec3 end;
			if (!StrandSegmentOf(positions, rig, bone, start, end))
				continue;
			const std::uint32_t group = StrandGroupOf(rig, parentOf, bone);
			const int rootBone = parentOf[group];
			const SmpPhysics::Vec3 root = rootBone >= 0 ? positions[static_cast<std::size_t>(rootBone)].value_or(start) : start;
			strands.push_back({ entry.first, group, static_cast<int>(bone), start, end, false, claim.feel, root, start, claim.actorFormID == kPlayerFormID });
		}
	}
	a_ownCount = strands.size();
	std::map<std::pair<std::uint64_t, std::uint32_t>, float> strandLengths;
	for (const hdt::StrandSegment& segment : hdtStrands[a_side]) {
		float& length = strandLengths[{ segment.system, segment.strand }];
		length = std::max(length, segment.restLengthEnd);
	}
	for (const hdt::StrandSegment& segment : hdtStrands[a_side]) {
		const SmpPhysics::Vec3 start{ segment.start.x, segment.start.y, segment.start.z };
		const SmpPhysics::Vec3 bone{ segment.end.x, segment.end.y, segment.end.z };
		SmpPhysics::Vec3 end = bone;
		if (segment.restLengthEnd >= strandLengths[{ segment.system, segment.strand }])
			end = end + (end - start) * kTipSegmentExtension;
		strands.push_back({ segment.system, segment.strand, static_cast<int>(segment.bone), start, end, true, MaterialOf(segment.kind), { segment.root.x, segment.root.y, segment.root.z }, bone, segment.owner == kPlayerFormID });
	}
	return strands;
}

void SmpPhysicsFeature::Vibrate(std::size_t a_side, SmpPhysics::HapticEvent a_event)
{
	a_event.start *= settings.HapticStrength;
	a_event.end *= settings.HapticStrength;
	handFeel[a_side].last = a_event;
	Util::Haptics::Play(a_side, a_event);
}

void SmpPhysicsFeature::FeelHand(std::size_t a_side, const HandMotion& a_motion, std::vector<SmpPhysics::GrabCandidate>&& a_strands, float a_frameSeconds)
{
	HandFeel& hand = handFeel[a_side];
	if (settings.HapticStrength <= 0.0f) {
		hand = {};
		return;
	}
	const SmpPhysics::Vec3 middle = (a_motion.line.wrist + a_motion.line.tip) * 0.5f;
	const SmpPhysics::Vec3 move = middle - std::exchange(hand.middle, middle).value_or(middle);
	const float speed = a_frameSeconds > 0.0f ? SmpPhysics::Length(move) / a_frameSeconds : 0.0f;
	const auto strandsBefore = std::exchange(hand.strands, std::move(a_strands));
	FeelHeld(a_side, SmpPhysics::MeasurePull(a_motion.tension, a_motion.overreach, speed), a_motion.slipped);
	FeelStroke(a_side, a_motion, move, strandsBefore, a_frameSeconds);
}

void SmpPhysicsFeature::FeelHeld(std::size_t a_side, const SmpPhysics::HandPull& a_pull, bool a_slipped)
{
	HandFeel& hand = handFeel[a_side];
	std::optional<SmpPhysics::HapticMaterial> held;
	for (const HeldPin& pin : heldPins[a_side]) {
		if (const auto found = claims.find(pin.token); found != claims.end())
			held = std::max(held, std::optional(found->second.feel));
	}
	for (const HdtHold& hold : heldHdt[a_side])
		held = std::max(held, std::optional(MaterialOf(hold.kind)));

	const auto before = std::exchange(hand.held, held);
	const float shareBefore = std::exchange(hand.pullShare, a_pull.share);
	if (held && !before) {
		hand.higgs = SmpPhysics::ReadHiggsHaptics(Util::Higgs::GetSetting);
		hand.pull = {};
		Vibrate(a_side, SmpPhysics::GrabEvent(SmpPhysics::FeelOf(*held), hand.higgs));
		++hapticCounts.grabs;
	} else if (before && !held && a_slipped) {
		Vibrate(a_side, SmpPhysics::SlipEvent(SmpPhysics::FeelOf(*before), hand.higgs, shareBefore));
		++hapticCounts.slips;
	} else if (before && !held) {
		Vibrate(a_side, SmpPhysics::ReleaseEvent(SmpPhysics::FeelOf(*before), hand.higgs));
		++hapticCounts.releases;
	} else if (held && hand.pull.Step(a_pull.distance)) {
		Vibrate(a_side, SmpPhysics::PullEvent(SmpPhysics::FeelOf(*held), hand.higgs, a_pull.share));
		++hapticCounts.pulls;
	}
}

void SmpPhysicsFeature::FeelStroke(std::size_t a_side, const HandMotion& a_motion, const SmpPhysics::Vec3& a_move, std::span<const SmpPhysics::GrabCandidate> a_strandsBefore, float a_frameSeconds)
{
	HandFeel& hand = handFeel[a_side];
	const auto touchedBefore = std::exchange(hand.touched, std::nullopt);
	if (!a_motion.open) {
		hand.stroke.Rest();
		return;
	}
	const auto touch = SmpPhysics::FindTouch(hand.strands, a_motion.line, touchedBefore);
	if (!touch) {
		hand.stroke.Lift(a_frameSeconds);
		return;
	}
	if (!touchedBefore)
		hand.higgs = SmpPhysics::ReadHiggsHaptics(Util::Higgs::GetSetting);
	const SmpPhysics::GrabCandidate& strand = hand.strands[touch->index];
	hand.touched = strand.material;
	hand.touchDistance = touch->distance;

	// A strand that was not near the hand a frame ago is taken to move with it, so it is not a stroke.
	SmpPhysics::StrokeMove move{ a_move, a_move, a_move };
	const auto before = std::ranges::find_if(a_strandsBefore, [&strand](const SmpPhysics::GrabCandidate& a_other) {
		return a_other.external == strand.external && a_other.claim == strand.claim && a_other.bone == strand.bone;
	});
	if (before != a_strandsBefore.end()) {
		move.surface = (strand.start + strand.end - before->start - before->end) * 0.5f;
		move.root = strand.root - before->root;
	}
	const SmpPhysics::HapticFeel& feel = SmpPhysics::FeelOf(strand.material);
	const SmpPhysics::StrokeFeel felt = hand.stroke.Step(move, feel, a_frameSeconds);
	hapticCounts.touches += felt.touch ? 1 : 0;
	hapticCounts.brushes += felt.tick ? 1 : 0;
	if (const SmpPhysics::HapticEvent event = SmpPhysics::BrushEvent(feel, hand.higgs, felt, a_frameSeconds); event.seconds > 0.0f)
		Vibrate(a_side, event);
}

/** @brief Whether a hand has a weapon, a shield or a spell out, so it is not free to feel anything. */
static bool IsArmed(bool a_left)
{
	auto* player = globals::game::player;
	return player && player->AsActorState()->IsWeaponDrawn() && player->GetEquippedObject(a_left != RE::BSOpenVRControllerDevice::IsLeftHandedMode());
}

SmpPhysics::HoldStrain SmpPhysicsFeature::AimHolds(std::size_t a_side, const SmpPhysics::Transform& a_hand, float a_frameSeconds)
{
	std::vector<SmpPhysics::HeldStrand> held;
	SmpPhysics::HoldStrain strain;
	for (HeldPin& pin : heldPins[a_side]) {
		const Claim& claim = claims.find(pin.token)->second;
		pin.target = a_hand.TransformPoint(pin.anchor);
		SmpPhysics::HeldStrand& strand = held.emplace_back(claim.BoneWorld(static_cast<std::size_t>(pin.bone)).TransformPoint(pin.local));
		std::size_t rootBone = 0;
		if (claim.parsed && StrandReachOf(claim.parsed->rig, claim.restPose, static_cast<std::size_t>(pin.bone), pin.local, rootBone, strand.restLength))
			strand.root = claim.BoneWorld(rootBone).translation;
		strain.tension = std::max(strain.tension, SmpPhysics::Length(pin.target - strand.point));
		strain.overreach = std::max(strain.overreach, SmpPhysics::HoldOverreach(pin.target, strand.root, strand.restLength));
	}
	for (HdtHold& hold : heldHdt[a_side]) {
		hold.target = a_hand.TransformPoint(hold.anchor);
		strain.tension = std::max(strain.tension, hold.tension);
		const auto segment = std::ranges::find_if(hdtStrands[a_side], [&hold](const hdt::StrandSegment& a_segment) { return a_segment.system == hold.system && a_segment.bone == hold.bone; });
		if (segment != hdtStrands[a_side].end()) {
			hold.strand.point = { segment->end.x, segment->end.y, segment->end.z };
			hold.strand.root = { segment->root.x, segment->root.y, segment->root.z };
		}
		held.push_back(hold.strand);
		strain.overreach = std::max(strain.overreach, SmpPhysics::HoldOverreach(hold.target, hold.strand.root, hold.strand.restLength));
	}
	if (SmpPhysics::ClothHold& sheet = heldCloth[a_side]; !held.empty() && !sheet.shares.empty()) {
		const SmpPhysics::Vec3 point = a_hand.TransformPoint(sheet.anchor);
		strain = SmpPhysics::PullCloth(sheet, held, point, a_frameSeconds);
		auto share = sheet.shares.begin();
		for (HeldPin& pin : heldPins[a_side])
			pin.target = point + (share++)->offset;
		for (HdtHold& hold : heldHdt[a_side])
			hold.target = point + (share++)->offset;
	}
	return strain;
}

void SmpPhysicsFeature::TakeStrands(std::size_t a_side, const SmpPhysics::Transform& a_hand, std::span<const SmpPhysics::GrabCandidate> a_candidates, std::size_t a_ownCount, std::span<const SmpPhysics::GrabPick> a_picks, const SmpPhysics::ClothPick* a_cloth)
{
	const auto hold = [&](std::size_t a_index, const SmpPhysics::Vec3& a_point) {
		const SmpPhysics::GrabCandidate& candidate = a_candidates[a_index];
		if (candidate.external) {
			const hdt::StrandSegment& segment = hdtStrands[a_side][a_index - a_ownCount];
			heldHdt[a_side].push_back({ segment.system, segment.generation, segment.bone, segment.kind, 0, a_hand.Inverse().TransformPoint(candidate.origin), candidate.origin, { candidate.origin, candidate.root, segment.restLengthEnd } });
			return;
		}
		const auto owner = claims.find(candidate.claim);
		const SmpPhysics::Transform boneWorld = owner->second.BoneWorld(static_cast<std::size_t>(candidate.bone));
		heldPins[a_side].push_back({ candidate.claim, candidate.bone, boneWorld.Inverse().TransformPoint(a_point), a_hand.Inverse().TransformPoint(a_point) });
	};
	heldCloth[a_side] = {};
	for (const SmpPhysics::GrabPick& pick : a_picks)
		hold(pick.index, pick.point);
	if (a_cloth) {
		heldCloth[a_side] = SmpPhysics::TakeCloth(*a_cloth, a_hand);
		for (const SmpPhysics::ClothSupport& support : a_cloth->supports)
			hold(support.index, support.point);
	}
}

SmpPhysics::HoldStrain SmpPhysicsFeature::PullHolds(std::size_t a_side, const SmpPhysics::Transform& a_hand, float a_frameSeconds)
{
	std::vector<HeldPin>& pins = heldPins[a_side];
	std::vector<HdtHold>& hdtHolds = heldHdt[a_side];
	GripDiagnostic& diag = gripReport.hands[a_side];
	std::erase_if(pins, [this](const HeldPin& a_pin) {
		const auto found = claims.find(a_pin.token);
		return found == claims.end() || found->second.inactive || found->second.culled();
	});
	SmpPhysics::HoldStrain strain = AimHolds(a_side, a_hand, a_frameSeconds);
	const bool hdtRefused = std::ranges::any_of(hdtHolds, &HdtHold::refused);
	const bool slipped = SmpPhysics::ShouldDropGrab(strain.tension, a_frameSeconds, grabOverstretchSeconds[a_side]);
	const bool overreached = SmpPhysics::ShouldDropOverreach(strain.overreach, a_frameSeconds, grabOverreachSeconds[a_side]);
	if ((!pins.empty() || !hdtHolds.empty()) && (slipped || overreached || hdtRefused)) {
		logger::info("{} {}: dropped {} strand(s) ({}) that could no longer follow it ({:.1f} units from it, {:.1f} past its own length)", kLogPrefix, HolderName(a_side), pins.size() + hdtHolds.size(), diag.held, strain.tension, strain.overreach);
		LetGo(a_side);
		diag.dropped = true;
		strain.tension = 0.0f;
	}
	for (const HeldPin& pin : pins) {
		Claim& claim = claims.find(pin.token)->second;
		claim.grabs.push_back({ pin.bone, pin.local, pin.target, SmpPhysics::kGrabStiffness });
		if (!(claim.grabSides & 1 << a_side)) {
			const SmpPhysics::ClothHold& sheet = heldCloth[a_side];
			claim.hands.push_back({ static_cast<std::uint32_t>(a_side), a_hand, sheet.shares.empty() ? pin.target : a_hand.TransformPoint(sheet.anchor) });
		}
		claim.grabSides |= 1 << a_side;
	}
	const std::size_t heldCount = pins.size() + hdtHolds.size();
	if (heldCount != diag.pins)
		diag.held = DescribeHeld(a_side);
	diag.pins = heldCount;
	diag.tension = strain.tension;
	return strain;
}

/** @brief Whether the game draws any of a mesh: neither it nor a node above it is hidden, and a partition of it is switched on. */
static bool IsDrawn(const RE::NiAVObject* a_geometry, RE::NiSkinInstance* a_skin)
{
	for (const RE::NiAVObject* object = a_geometry; object; object = object->parent) {
		if (object->GetFlags().any(RE::NiAVObject::Flag::kHidden))
			return false;
	}
	auto* dismember = netimmerse_cast<RE::BSDismemberSkinInstance*>(a_skin);
	if (!dismember)
		return true;
	const auto& parts = dismember->GetRuntimeData();
	if (!parts.partitions || parts.numPartitions <= 0)
		return true;
	return std::ranges::any_of(std::span(parts.partitions, static_cast<std::size_t>(parts.numPartitions)), &RE::BSDismemberSkinInstance::Data::visible);
}

bool SmpPhysicsFeature::ShowsStrands(const Claim& a_claim)
{
	const auto simulates = [&a_claim](const RE::NiAVObject* a_bone) {
		for (std::size_t bone = 0; bone < a_claim.nodes.size(); ++bone) {
			if (a_claim.nodes[bone].get() == a_bone)
				return !a_claim.parsed->rig.bones[bone].kinematic;
		}
		return false;
	};
	for (std::size_t index = 0; index < a_claim.skins.size(); ++index) {
		RE::NiSkinInstance* skin = a_claim.skins[index].get();
		if (!skin || !skin->skinData || !skin->bones || !IsDrawn(a_claim.cardGeometries[index].get(), skin))
			continue;
		if (std::ranges::any_of(std::span(skin->bones, skin->skinData->GetBoneCount()), simulates))
			return true;
	}
	return false;
}

SmpPhysics::ActivateGate::Target SmpPhysicsFeature::AimView(const ViewLine& a_view, SmpPhysics::PalmTarget a_before)
{
	GripDiagnostic& diag = gripReport.hands[kViewSide];
	const SmpPhysics::Vec3& start = a_view.start.translation;
	std::size_t ownCount = 0;
	std::vector<SmpPhysics::GrabCandidate> candidates = StrandsNearHand(kViewSide, a_view.At(SmpPhysics::kViewReach * 0.5f).translation, SmpPhysics::kViewReach * 0.5f, ownCount);
	std::map<std::uint64_t, bool> shown;
	for (SmpPhysics::GrabCandidate& candidate : candidates) {
		if (!candidate.worn && !candidate.external && !shown.contains(candidate.claim)) {
			Claim& claim = claims.find(candidate.claim)->second;
			claim.shown = shown[candidate.claim] = ShowsStrands(claim);
		}
		if (candidate.worn || (!candidate.external && !shown[candidate.claim]))
			candidate.bone = -1;
	}
	const auto aim = SmpPhysics::AimAlongView(candidates, start, a_view.direction);
	if (!aim)
		return {};
	const std::size_t first = aim->cloth ? aim->cloth->supports.front().index : aim->strands.front().index;
	diag.target = SmpPhysics::DecidePalmTarget(aim->along, BodyAlong(start, a_view.direction, { 0.0f, SmpPhysics::kViewReach }), a_before, candidates[first].material);
	const RE::NiPoint3 from{ start.x, start.y, start.z };
	const SmpPhysics::Vec3 end = a_view.At(aim->along).translation;
	const auto wall = Util::FirstOccluder(*globals::game::player, from, { end.x, end.y, end.z }, Util::RayTargets::FixedGeometry);
	if (wall && wall->distance < aim->along - SmpPhysics::kGrabReach)
		diag.target = SmpPhysics::PalmTarget::Other;
	if (diag.target != SmpPhysics::PalmTarget::Hair)
		return {};
	const RE::FormID owner = first < ownCount ? claims.find(candidates[first].claim)->second.actorFormID : hdtStrands[kViewSide][first - ownCount].owner;
	const auto* actor = RE::TESForm::LookupByID<RE::Actor>(owner);
	if (actor && actor->IsDead())
		return {};
	diag.inReach = aim->strands.size();
	diag.cloth = aim->cloth.has_value();
	diag.nearest = aim->along;
	if (diag.closed) {
		viewGrabDistance = aim->along;
		TakeStrands(kViewSide, a_view.At(aim->along), candidates, ownCount, aim->strands, aim->cloth ? &*aim->cloth : nullptr);
	}
	return { actor ? SmpPhysics::ActivateGate::Aim::Person : SmpPhysics::ActivateGate::Aim::Thing, owner };
}

void SmpPhysicsFeature::UpdateViewGrab(float a_frameSeconds)
{
	GripDiagnostic& diag = gripReport.hands[kViewSide];
	const auto view = ViewLineOf();
	const bool wasClosed = diag.closed;
	const std::size_t heldBefore = diag.pins;
	diag.closed = view && SmpPhysics::ActivateGate::IsClosed();
	diag.inReach = 0;
	diag.nearest = -1.0f;
	diag.cloth = false;
	const SmpPhysics::PalmTarget targetBefore = std::exchange(diag.target, SmpPhysics::PalmTarget::None);
	if (wasClosed && !diag.closed) {
		LetGo(kViewSide);
		diag.dropped = false;
	}
	const auto holding = [this] { return !heldPins[kViewSide].empty() || !heldHdt[kViewSide].empty(); };
	SmpPhysics::ActivateGate::Target target;
	if (view && !holding() && (diag.closed || SmpPhysics::ActivateGate::IsDown()))
		target = AimView(*view, targetBefore);
	SmpPhysics::ActivateGate::SetTarget(target);
	PullHolds(kViewSide, view ? view->At(viewGrabDistance) : SmpPhysics::Transform{}, a_frameSeconds);
	if (!view || (diag.closed && !holding() && (diag.dropped || !SmpPhysics::ActivateGate::IsDown())))
		SmpPhysics::ActivateGate::LetGo();
	if (diag.pins != heldBefore)
		logger::info("{} view: holding {} strand(s){} at {:.0f} units", kLogPrefix, diag.pins, diag.pins ? std::format(" ({})", diag.held) : std::string{}, viewGrabDistance);
}

void SmpPhysicsFeature::UpdateStrandGrabs(float a_frameDelta)
{
	debugReachSegments.clear();
	debugGrabBones.clear();
	for (auto& entry : claims) {
		entry.second.grabs.clear();
		entry.second.hands.clear();
		entry.second.grabSides = 0;
	}
	if (strandProbe.active) {
		const auto probed = claims.find(strandProbe.token);
		if (probed != claims.end() && !probed->second.inactive) {
			probed->second.grabs.insert(probed->second.grabs.end(), strandProbe.grabs.begin(), strandProbe.grabs.end());
			probed->second.hands.push_back(strandProbe.hand);
			SmpPhysics::Vec3& hand = strandProbe.hand.hand.translation;
			const SmpPhysics::Vec3 left = strandProbe.grabs.front().target - hand;
			hand = hand + left * std::min(1.0f, kProbeHandSpeed * a_frameDelta / std::max(SmpPhysics::Length(left), 1.0e-3f));
			strandProbe.hand.point = hand;
		} else {
			strandProbe.active = false;
		}
	}
	if (GrabsByView()) {
		UpdateViewGrab(a_frameDelta);
		return;
	}
	const auto release = [this] { ReleaseGrabState(); };
	if (!UsesHands()) {
		release();
		handFeel = {};
		return;
	}
	if (!settings.GrabStrands)
		release();
	auto* higgs = Util::Higgs::GetInterface();
	const auto setHiggsHand = [this, higgs](std::size_t a_side, bool a_disabled) {
		if (!higgs || higgsHandDisabled[a_side] == a_disabled)
			return;
		if (a_disabled)
			higgs->DisableHand(a_side == 0);
		else
			higgs->EnableHand(a_side == 0);
		higgsHandDisabled[a_side] = a_disabled;
	};
	gripReport.higgsBuild = higgs ? higgs->GetBuildNumber() : 0;
	gripReport.higgs = higgs != nullptr;

	const auto& tracker = Util::BodyCapsules::GetTracker();
	std::uint32_t gate = 0;
	for (std::size_t side = 0; side < heldPins.size(); ++side) {
		const bool left = side == 0;
		std::vector<HeldPin>& pins = heldPins[side];
		GripDiagnostic before = gripReport.hands[side];
		GripDiagnostic& diag = gripReport.hands[side];
		diag.handNodes = false;
		diag.inReach = 0;
		diag.nearest = -1.0f;
		diag.cloth = false;
		diag.tension = 0.0f;
		const RE::NiAVObject* handNode = tracker.GetHandNode(left);
		if (!handNode) {
			LetGo(side);
			setHiggsHand(side, false);
			diag.closed = false;
			diag.target = SmpPhysics::PalmTarget::None;
			diag.pins = 0;
			handFeel[side] = {};
			continue;
		}
		diag.handNodes = true;
		diag.closed = SmpPhysics::ReadyWeaponGate::IsGripDown(left);
		const SmpPhysics::Transform hand = ToSolverTransform(handNode->world);
		if (before.closed && !diag.closed) {
			LetGo(side);
			diag.dropped = false;
		}

		const PalmCastFrame cast = PalmCastOf(*handNode, left);
		gripReport.cast = cast.size;
		const float farReach = std::max(SmpPhysics::kGrabReach, cast.size.radius);
		std::size_t ownCandidates = 0;
		std::vector<SmpPhysics::GrabCandidate> candidates = StrandsNearHand(side, cast.middle, farReach, ownCandidates);
		const SmpPhysics::GrabHandShape handShape = SmpPhysics::MakeHandGrabShape(cast.origin, cast.normal, cast.fingers);
		auto picks = SmpPhysics::PickGrabCandidates(candidates, handShape, SmpPhysics::kGrabReach, SmpPhysics::kMaxGrabPinsPerHand);
		std::vector<HdtHold>& hdtHolds = heldHdt[side];
		std::optional<SmpPhysics::ClothPick> cloth;
		// Cloth is nearly everywhere on a cape or a robe, so a hand that is already closed does not catch on it.
		if (settings.GrabStrands && !before.closed && picks.empty() && pins.empty() && hdtHolds.empty())
			cloth = SmpPhysics::PickCloth(candidates, handShape, SmpPhysics::kGrabReach);
		diag.cloth = cloth.has_value();
		// HIGGS takes a head from farther away than a closing hand reaches, so with nothing nearer the hair in its cast is caught first.
		if (picks.empty() && !diag.cloth && higgs)
			picks = SmpPhysics::PickGrabCandidates(candidates, SmpPhysics::MakeHandGrabShape(cast.origin, cast.normal, cast.fingers, cast.size.distance), farReach, SmpPhysics::kMaxGrabPinsPerHand);
		std::optional<float> hairAlong;
		if (diag.cloth || !picks.empty())
			hairAlong = std::max(SmpPhysics::Dot((diag.cloth ? cloth->point : picks.front().point) - cast.origin, cast.normal), 0.0f);
		diag.target = SmpPhysics::DecidePalmTarget(hairAlong, BodyAlong(cast.origin, cast.normal, cast.size), before.target);
		diag.inReach = picks.size();
		if (settings.ShowGrabDebug) {
			for (const SmpPhysics::GrabPick& pick : picks)
				debugReachSegments.push_back({ candidates[pick.index].start, candidates[pick.index].end, SmpPhysics::DebugColor::InReach });
			for (std::size_t index = 0; diag.cloth && index < cloth->supports.size(); ++index)
				debugReachSegments.push_back({ cloth->point, cloth->supports[index].point, SmpPhysics::DebugColor::InReach });
		}
		diag.nearest = picks.empty() ? -1.0f : picks.front().distance;
		if (diag.cloth)
			diag.nearest = cloth->distance;

		if (settings.GrabStrands && diag.closed && pins.empty() && hdtHolds.empty() && !diag.dropped && diag.target != SmpPhysics::PalmTarget::Other && !(higgs && higgs->IsHoldingObject(left)))
			TakeStrands(side, hand, candidates, ownCandidates, picks, diag.cloth ? &*cloth : nullptr);
		const auto [grabTension, grabOverreach] = PullHolds(side, hand, a_frameDelta);
		const std::size_t heldCount = diag.pins;
		if (settings.ShowGrabDebug || settings.ShowJointDebug) {
			const SmpPhysics::DebugColor castColor = heldCount != 0                               ? SmpPhysics::DebugColor::Held :
			                                         diag.target == SmpPhysics::PalmTarget::Hair  ? SmpPhysics::DebugColor::InReach :
			                                         diag.target == SmpPhysics::PalmTarget::Other ? SmpPhysics::DebugColor::Stretched :
			                                                                                        SmpPhysics::DebugColor::Hand;
			for (std::size_t segment = 0; segment < handShape.segmentCount; ++segment) {
				debugReachSegments.push_back({ handShape.segments[segment][0], handShape.segments[segment][1], castColor });
				SmpPhysics::AppendRing(debugReachSegments, handShape.segments[segment][1], SmpPhysics::Normalized(handShape.segments[segment][1] - handShape.segments[segment][0]), SmpPhysics::kGrabReach, castColor);
			}
			for (const SmpPhysics::GrabPick& pick : picks) {
				if (!candidates[pick.index].external)
					debugGrabBones.push_back({ candidates[pick.index].claim, candidates[pick.index].bone, false });
			}
			for (const HeldPin& pin : pins)
				debugGrabBones.push_back({ pin.token, pin.bone, true });
		}
		// HIGGS loses the hand only while the palm is pointed at hair rather than at a body part, so its body and object interactions work everywhere else.
		const bool onHair = heldCount != 0 || (settings.GrabStrands && diag.target == SmpPhysics::PalmTarget::Hair);
		if (const auto action = SmpPhysics::DecideHiggsHand(onHair, higgs && higgs->IsHoldingObject(left), higgsHandDisabled[side]); action != SmpPhysics::HiggsHandAction::None)
			setHiggsHand(side, action == SmpPhysics::HiggsHandAction::Disable);
		if (heldCount != 0)
			gate |= left ? SmpPhysics::ReadyWeaponGate::kLeftHand : SmpPhysics::ReadyWeaponGate::kRightHand;

		const bool reachChanged = heldCount == 0 && (before.inReach > 0 || before.cloth) != (diag.inReach > 0 || diag.cloth);
		if (before.closed != diag.closed || reachChanged || before.pins != diag.pins || before.handNodes != diag.handNodes) {
			logger::info("{} {} hand: grip {}, {} strand(s){} in reach{}, palm on {}, holding {}{}", kLogPrefix,
				left ? "left" : "right", diag.closed ? "closed" : "open", diag.inReach, diag.cloth ? " but the cloth between them" : "", diag.nearest >= 0.0f ? std::format(" (nearest {:.1f})", diag.nearest) : std::string{}, PalmTargetName(diag.target), diag.pins, diag.pins ? std::format(" ({})", diag.held) : std::string{});
		}
		const bool open = !diag.closed && heldCount == 0 && !(higgs && higgs->IsHoldingObject(left)) && !IsArmed(left);
		FeelHand(side, { HandLineOf(*handNode, cast.fingers), grabTension, grabOverreach, diag.dropped && !before.dropped, open }, std::move(candidates), a_frameDelta);
	}
	SmpPhysics::ReadyWeaponGate::SetHeldHands(gate);
}

void SmpPhysicsFeature::AppendJointLines(const Claim& a_claim, std::vector<SmpPhysics::DebugSegment>& a_out, const std::vector<DebugGrabBone>& a_grabBones)
{
	const auto positions = a_claim.BonePositions();
	const auto position = [&positions](int a_bone, SmpPhysics::Vec3& a_at) {
		if (a_bone < 0 || static_cast<std::size_t>(a_bone) >= positions.size() || !positions[static_cast<std::size_t>(a_bone)])
			return false;
		a_at = *positions[static_cast<std::size_t>(a_bone)];
		return true;
	};
	const SmpPhysics::DebugColor ownerColor = a_claim.inactive                           ? SmpPhysics::DebugColor::SolverIdle :
	                                          a_claim.culled() || !a_claim.gpuRegistered ? SmpPhysics::DebugColor::SolverCulled :
	                                                                                       SmpPhysics::DebugColor::SolverGpu;
	for (const SmpPhysics::RigJoint& joint : a_claim.parsed->rig.joints) {
		SmpPhysics::Vec3 parent;
		SmpPhysics::Vec3 child;
		if (!position(joint.parent, parent) || !position(joint.child, child))
			continue;
		bool stretched = false;
		if (static_cast<std::size_t>(std::max(joint.parent, joint.child)) < a_claim.restPose.size()) {
			const float rest = SmpPhysics::Length(a_claim.restPose[static_cast<std::size_t>(joint.child)].translation - a_claim.restPose[static_cast<std::size_t>(joint.parent)].translation);
			const float now = SmpPhysics::Length(child - parent);
			stretched = rest > kJointMinimumRestLength && std::abs(now / rest - 1.0f) > kJointLengthTolerance;
		}
		SmpPhysics::DebugColor color = stretched ? SmpPhysics::DebugColor::Stretched : ownerColor;
		for (const DebugGrabBone& grab : a_grabBones) {
			if (grab.token != a_claim.token || (grab.bone != joint.parent && grab.bone != joint.child))
				continue;
			color = grab.held ? SmpPhysics::DebugColor::Held : SmpPhysics::DebugColor::InReach;
			if (grab.held)
				break;
		}
		a_out.push_back({ parent, child, color });
		SmpPhysics::AppendCross(a_out, child, kJointCrossSize, color);
	}
}

void SmpPhysicsFeature::AppendDeclinedLines(std::vector<SmpPhysics::DebugSegment>& a_out)
{
	const auto* camera = RE::PlayerCamera::GetSingleton();
	const RE::NiPoint3 eye = camera && camera->cameraRoot ? camera->cameraRoot->world.translate : RE::NiPoint3{};
	std::size_t actorsDrawn = 0;
	std::vector<std::uint32_t> drawn;
	for (const auto& [formID, file] : claimTally.DeclinedPairs()) {
		const auto* actor = RE::TESForm::LookupByID<RE::Actor>(formID);
		RE::NiNode* root = actor && actor->Is3DLoaded() ? actor->Get3D()->AsNode() : nullptr;
		if (!root || root->world.translate.GetDistance(eye) > kDebugMaxDistance)
			continue;
		if (std::find(drawn.begin(), drawn.end(), formID) == drawn.end()) {
			if (actorsDrawn >= static_cast<std::size_t>(std::max(settings.DebugMaxActors, 0)))
				continue;
			drawn.push_back(formID);
			++actorsDrawn;
		}
		// stateMutex is already held, so this cannot go through GetParsedRig.
		auto cached = parsedRigs.find(file);
		if (cached == parsedRigs.end())
			cached = parsedRigs.try_emplace(file, std::make_shared<SmpPhysics::ParseResult>(ReadPhysicsFile(file))).first;
		const auto& parsed = cached->second;
		if (!parsed)
			continue;
		for (const SmpPhysics::RigJoint& joint : parsed->rig.joints) {
			if (joint.parent < 0 || joint.child < 0 || static_cast<std::size_t>(std::max(joint.parent, joint.child)) >= parsed->rig.bones.size())
				continue;
			const auto* from = root->GetObjectByName(RE::BSFixedString(parsed->rig.bones[static_cast<std::size_t>(joint.parent)].name));
			const auto* to = root->GetObjectByName(RE::BSFixedString(parsed->rig.bones[static_cast<std::size_t>(joint.child)].name));
			if (!from || !to)
				continue;
			const SmpPhysics::Vec3 end{ to->world.translate.x, to->world.translate.y, to->world.translate.z };
			a_out.push_back({ { from->world.translate.x, from->world.translate.y, from->world.translate.z }, end, SmpPhysics::DebugColor::SolverHdt });
			SmpPhysics::AppendCross(a_out, end, kJointCrossSize, SmpPhysics::DebugColor::SolverHdt);
		}
	}
}

void SmpPhysicsFeature::AppendSurfaceEdgesNearHair(const Claim& a_claim, std::vector<SmpPhysics::DebugSegment>& a_out)
{
	std::vector<SmpPhysics::Vec3> hair;
	const auto positions = a_claim.BonePositions();
	for (std::size_t bone = 0; bone < positions.size() && bone < a_claim.parsed->rig.bones.size(); ++bone) {
		if (!a_claim.parsed->rig.bones[bone].kinematic && positions[bone])
			hair.push_back(*positions[bone]);
	}
	if (hair.empty())
		return;

	struct NearTriangle
	{
		SmpPhysics::Vec3 a;
		SmpPhysics::Vec3 b;
		SmpPhysics::Vec3 c;
		float margin;
	};
	std::vector<NearTriangle> triangles;
	const std::size_t limit = a_out.size() + kSurfaceDebugMaxLines;
	for (const SmpPhysics::SkinnedSurface& surface : a_claim.surfaces) {
		const std::vector<SmpPhysics::Vec3> posed = SmpPhysics::PoseSurface(surface, a_claim.driverWorld);
		std::vector<char> closeToHair(posed.size(), 0);
		for (std::size_t vertex = 0; vertex < posed.size(); ++vertex) {
			closeToHair[vertex] = std::any_of(hair.begin(), hair.end(), [&](const SmpPhysics::Vec3& a_bone) {
				const SmpPhysics::Vec3 offset = posed[vertex] - a_bone;
				return SmpPhysics::Dot(offset, offset) < kSurfaceDebugReach * kSurfaceDebugReach;
			});
		}
		for (std::size_t corner = 0; corner + 2 < surface.indices.size(); corner += 3) {
			const std::size_t corners[3] = { surface.indices[corner], surface.indices[corner + 1], surface.indices[corner + 2] };
			if (corners[0] >= posed.size() || corners[1] >= posed.size() || corners[2] >= posed.size())
				continue;
			if (closeToHair[corners[0]] || closeToHair[corners[1]] || closeToHair[corners[2]])
				triangles.push_back({ posed[corners[0]], posed[corners[1]], posed[corners[2]], surface.margin });
			// An edge shared by two triangles is drawn by the one that traverses it from the lower index.
			for (std::size_t edge = 0; edge < 3 && a_out.size() < limit; ++edge) {
				const std::size_t from = corners[edge];
				const std::size_t to = corners[(edge + 1) % 3];
				if (from < to && (closeToHair[from] || closeToHair[to]))
					a_out.push_back({ posed[from], posed[to], SmpPhysics::DebugColor::Collider });
			}
		}
	}
	if (triangles.empty())
		return;

	const auto cellOf = [](float a_value) { return static_cast<std::int64_t>(std::floor(a_value / kSurfaceGridCell)); };
	const auto cellKey = [](std::int64_t a_x, std::int64_t a_y, std::int64_t a_z) {
		return static_cast<std::uint64_t>((a_x & kCellKeyMask) | ((a_y & kCellKeyMask) << kCellKeyBits) | ((a_z & kCellKeyMask) << (2 * kCellKeyBits)));
	};
	std::unordered_map<std::uint64_t, std::vector<std::uint32_t>> grid;
	for (std::size_t index = 0; index < triangles.size(); ++index) {
		const NearTriangle& triangle = triangles[index];
		const SmpPhysics::Vec3 low{ std::min({ triangle.a.x, triangle.b.x, triangle.c.x }), std::min({ triangle.a.y, triangle.b.y, triangle.c.y }), std::min({ triangle.a.z, triangle.b.z, triangle.c.z }) };
		const SmpPhysics::Vec3 high{ std::max({ triangle.a.x, triangle.b.x, triangle.c.x }), std::max({ triangle.a.y, triangle.b.y, triangle.c.y }), std::max({ triangle.a.z, triangle.b.z, triangle.c.z }) };
		const std::int64_t span = (cellOf(high.x) - cellOf(low.x) + 1) * (cellOf(high.y) - cellOf(low.y) + 1) * (cellOf(high.z) - cellOf(low.z) + 1);
		if (span > kMaxGridCellsPerTriangle)
			continue;
		for (std::int64_t x = cellOf(low.x); x <= cellOf(high.x); ++x) {
			for (std::int64_t y = cellOf(low.y); y <= cellOf(high.y); ++y) {
				for (std::int64_t z = cellOf(low.z); z <= cellOf(high.z); ++z)
					grid[cellKey(x, y, z)].push_back(static_cast<std::uint32_t>(index));
			}
		}
	}
	std::vector<std::uint32_t> visitedAt(triangles.size(), 0);
	std::uint32_t visitStamp = 0;

	const auto* camera = globals::game::playerCamera;
	const RE::NiPoint3 eye = camera ? camera->GetRuntimeData2().pos : RE::NiPoint3{};
	const auto& spheres = a_claim.spheres;
	std::size_t rings = 0;
	for (std::size_t bone = 0; bone < spheres.size() && bone < a_claim.nodes.size(); ++bone) {
		if (!a_claim.nodes[bone])
			continue;
		const SmpPhysics::Transform world = a_claim.BoneWorld(bone);
		for (const SmpPhysics::BoneSphere& sphere : spheres[bone]) {
			const SmpPhysics::Vec3 centre = world.TransformPoint(sphere.centerLocal);
			float nearest = std::numeric_limits<float>::max();
			SmpPhysics::Vec3 nearestPoint{};
			float nearestMargin = 0.0f;
			++visitStamp;
			for (std::int64_t x = cellOf(centre.x) - 1; x <= cellOf(centre.x) + 1; ++x) {
				for (std::int64_t y = cellOf(centre.y) - 1; y <= cellOf(centre.y) + 1; ++y) {
					for (std::int64_t z = cellOf(centre.z) - 1; z <= cellOf(centre.z) + 1; ++z) {
						const auto cell = grid.find(cellKey(x, y, z));
						if (cell == grid.end())
							continue;
						for (const std::uint32_t index : cell->second) {
							if (visitedAt[index] == visitStamp)
								continue;
							visitedAt[index] = visitStamp;
							const NearTriangle& triangle = triangles[index];
							SmpPhysics::Vec3 point;
							const float distance = SmpPhysics::DistanceToTriangle(centre, triangle.a, triangle.b, triangle.c, point);
							if (distance < nearest) {
								nearest = distance;
								nearestPoint = point;
								nearestMargin = triangle.margin;
							}
						}
					}
				}
			}
			if (nearest == std::numeric_limits<float>::max())
				continue;
			const float gap = nearest - sphere.radius - nearestMargin;
			if (gap > kSphereReportGap)
				continue;
			if (gap < kSphereTouchTolerance) {
				if (rings++ < kSphereRingMax)
					SmpPhysics::AppendRing(a_out, centre, centre - SmpPhysics::Vec3{ eye.x, eye.y, eye.z }, sphere.radius, SmpPhysics::DebugColor::SphereTouch);
			} else {
				a_out.push_back({ centre, nearestPoint, SmpPhysics::DebugColor::SphereGap });
			}
		}
	}
}

void SmpPhysicsFeature::AppendColliderOutlines(const Claim& a_claim, std::vector<SmpPhysics::DebugSegment>& a_out,
	std::vector<std::pair<SmpPhysics::Vec3, SmpPhysics::Vec3>>& a_drawnExternal, bool a_detailed, const std::vector<std::uint32_t>& a_shownActors)
{
	for (const SmpPhysics::Collider& collider : a_claim.colliders) {
		if (collider.driverIndex < 0 || static_cast<std::size_t>(collider.driverIndex) >= a_claim.driverWorld.size())
			continue;
		const SmpPhysics::Transform& world = a_claim.driverWorld[static_cast<std::size_t>(collider.driverIndex)];
		if (collider.type == SmpPhysics::Collider::Type::Capsule)
			SmpPhysics::AppendCapsuleOutline(a_out, world.TransformPoint(collider.segmentA), world.TransformPoint(collider.segmentB), collider.radius, SmpPhysics::DebugColor::Collider);
		else if (collider.type == SmpPhysics::Collider::Type::Ellipsoid)
			SmpPhysics::AppendEllipsoidOutline(a_out, world.TransformPoint(collider.center), world.rotation * collider.orientation, collider.halfExtents, SmpPhysics::DebugColor::Collider);
	}
	if (a_detailed)
		AppendSurfaceEdgesNearHair(a_claim, a_out);
	for (std::size_t index = 0; index < a_claim.externalColliders.size() && index < a_claim.externalOwners.size(); ++index) {
		const SmpPhysics::Collider& other = a_claim.externalColliders[index];
		const RE::FormID owner = a_claim.externalOwners[index];
		if (other.type != SmpPhysics::Collider::Type::Capsule)
			continue;
		if (owner != kPlayerFormID && std::find(a_shownActors.begin(), a_shownActors.end(), owner) == a_shownActors.end())
			continue;
		const bool drawn = std::any_of(a_drawnExternal.begin(), a_drawnExternal.end(), [&other](const auto& a_pair) {
			return SmpPhysics::Length(a_pair.first - other.segmentA) < kDebugDuplicateDistance && SmpPhysics::Length(a_pair.second - other.segmentB) < kDebugDuplicateDistance;
		});
		if (drawn)
			continue;
		a_drawnExternal.emplace_back(other.segmentA, other.segmentB);
		SmpPhysics::AppendCapsuleOutline(a_out, other.segmentA, other.segmentB, other.radius, SmpPhysics::DebugColor::Hand);
	}
}

void SmpPhysicsFeature::UpdateGrabDebug()
{
	std::vector<SmpPhysics::DebugSegment> segments;
	if ((settings.ShowGrabDebug || settings.ShowColliderDebug || settings.ShowJointDebug || settings.ShowSkeletonDebug || settings.ShowClothDebug) && globals::state->IsDeveloperMode()) {
		segments = debugReachSegments;
		const auto push = [&segments](const SmpPhysics::Vec3& a_start, const SmpPhysics::Vec3& a_end, SmpPhysics::DebugColor a_color) {
			segments.push_back({ a_start, a_end, a_color });
		};
		std::vector<std::pair<SmpPhysics::Vec3, SmpPhysics::Vec3>> drawnExternal;
		// Nearest claims first, so the line budget runs out on the far ones.
		std::vector<const Claim*> nearClaims;
		for (const auto& entry : claims) {
			if (!entry.second.inactive && entry.second.parsed && entry.second.lastCameraDistance < kDebugMaxDistance)
				nearClaims.push_back(&entry.second);
		}
		std::sort(nearClaims.begin(), nearClaims.end(), [](const Claim* a_left, const Claim* a_right) { return a_left->lastCameraDistance < a_right->lastCameraDistance; });
		// A mesh handed over with no actor counts as an actor of its own, so a scene full of them cannot all pass as one.
		const auto actorKey = [](const Claim& a_claim) { return a_claim.actorFormID != 0 ? a_claim.actorFormID : (kActorlessClaimKey | static_cast<std::uint32_t>(a_claim.token & 0x7FFFFFFFu)); };
		std::vector<SmpPhysics::ActorDistance> claimActors;
		for (const Claim* nearClaim : nearClaims)
			claimActors.push_back({ actorKey(*nearClaim), nearClaim->lastCameraDistance });
		const std::vector<std::uint32_t> shownActors = SmpPhysics::NearestActors(std::move(claimActors), settings.DebugMaxActors);
		std::erase_if(nearClaims, [&](const Claim* a_claim) { return std::find(shownActors.begin(), shownActors.end(), actorKey(*a_claim)) == shownActors.end(); });
		for (const Claim* nearClaim : nearClaims) {
			const Claim& claim = *nearClaim;
			if (settings.ShowColliderDebug)
				AppendColliderOutlines(claim, segments, drawnExternal, claim.lastCameraDistance < kDebugDetailDistance, shownActors);
			if (settings.ShowJointDebug)
				AppendJointLines(claim, segments, debugGrabBones);
			if (!settings.ShowGrabDebug || claim.culled())
				continue;
			const SmpPhysics::SmpRig& rig = claim.parsed->rig;
			std::vector<int> parentOf(rig.bones.size(), -1);
			for (const SmpPhysics::RigJoint& joint : rig.joints) {
				if (joint.child >= 0 && static_cast<std::size_t>(joint.child) < parentOf.size())
					parentOf[static_cast<std::size_t>(joint.child)] = joint.parent;
			}

			std::vector<std::uint32_t> heldGroups;
			for (const SmpPhysics::Grab& grab : claim.grabs) {
				if (grab.bone < 0 || static_cast<std::size_t>(grab.bone) >= claim.nodes.size() || !claim.nodes[static_cast<std::size_t>(grab.bone)])
					continue;
				heldGroups.push_back(StrandGroupOf(rig, parentOf, static_cast<std::size_t>(grab.bone)));
				const SmpPhysics::Vec3 held = claim.BoneWorld(static_cast<std::size_t>(grab.bone)).TransformPoint(grab.local);
				push(held, grab.target, SmpPhysics::DebugColor::Pull);
			}
			const auto positions = claim.BonePositions();
			for (std::size_t bone = 0; bone < rig.bones.size() && bone < claim.nodes.size(); ++bone) {
				if (rig.bones[bone].kinematic || !claim.nodes[bone])
					continue;
				SmpPhysics::Vec3 start;
				SmpPhysics::Vec3 end;
				if (!StrandSegmentOf(positions, rig, bone, start, end))
					continue;
				if (std::find(heldGroups.begin(), heldGroups.end(), StrandGroupOf(rig, parentOf, bone)) != heldGroups.end()) {
					push(start, end, SmpPhysics::DebugColor::Held);
					continue;
				}
				for (std::size_t index = 0; index < claim.externalColliders.size() && index < claim.externalOwners.size(); ++index) {
					if (claim.externalOwners[index] != kPlayerFormID)
						continue;
					const SmpPhysics::Collider& hand = claim.externalColliders[index];
					const SmpPhysics::Vec3 axis = hand.segmentB - hand.segmentA;
					const float lengthSquared = SmpPhysics::Dot(axis, axis);
					const SmpPhysics::Vec3 middle = (start + end) * 0.5f;
					const float along = lengthSquared > kMinSegmentLengthSquared ? std::clamp(SmpPhysics::Dot(middle - hand.segmentA, axis) / lengthSquared, 0.0f, 1.0f) : 0.0f;
					if (SmpPhysics::Length(middle - (hand.segmentA + axis * along)) < hand.radius + kDebugInfluenceMargin) {
						push(start, end, SmpPhysics::DebugColor::Influenced);
						break;
					}
				}
			}
			for (std::size_t index = 0; index < claim.externalColliders.size() && index < claim.externalOwners.size(); ++index) {
				if (claim.externalOwners[index] == kPlayerFormID)
					push(claim.externalColliders[index].segmentA, claim.externalColliders[index].segmentB, SmpPhysics::DebugColor::Hand);
			}
		}
		if (settings.ShowJointDebug)
			AppendDeclinedLines(segments);
		if (settings.ShowSkeletonDebug)
			AppendSkeletonLines(segments, settings.DebugMaxActors);
		if (settings.ShowClothDebug)
			clothClaims.AppendDebugSegments(segments, kClothDebugMaxSegments);
	}
	debugLines.SetSegments(std::move(segments));
}

static void AppendSkeletonOf(const RE::NiAVObject* a_node, SmpPhysics::DebugColor a_color, std::vector<SmpPhysics::DebugSegment>& a_out, int a_depth)
{
	// CommonLib has no const AsNode; nothing here writes to the node.
	const auto* node = a_node ? const_cast<RE::NiAVObject*>(a_node)->AsNode() : nullptr;
	if (!node || a_depth > kSkeletonMaxDepth)
		return;
	const RE::NiPoint3& from = node->world.translate;
	for (const auto& child : node->GetChildren()) {
		const auto* childNode = child ? child->AsNode() : nullptr;
		if (!childNode)
			continue;
		const RE::NiPoint3& to = childNode->world.translate;
		if ((to - from).Length() > kSkeletonMinLength)
			a_out.push_back({ { from.x, from.y, from.z }, { to.x, to.y, to.z }, a_color });
		AppendSkeletonOf(childNode, a_color, a_out, a_depth + 1);
	}
}

void SmpPhysicsFeature::AppendSkeletonLines(std::vector<SmpPhysics::DebugSegment>& a_out, int a_maxActors)
{
	const auto* camera = globals::game::playerCamera;
	const RE::NiPoint3 eye = camera ? camera->GetRuntimeData2().pos : RE::NiPoint3{};
	if (auto* processLists = RE::ProcessLists::GetSingleton()) {
		std::vector<SmpPhysics::ActorDistance> candidates;
		std::vector<RE::NiPointer<RE::Actor>> actors;
		for (const auto& handle : processLists->highActorHandles) {
			const auto actor = handle.get();
			if (!actor || actor->IsPlayerRef() || !actor->Is3DLoaded())
				continue;
			const float distance = (actor->GetPosition() - eye).Length();
			if (distance <= kDebugMaxDistance) {
				candidates.push_back({ actor->GetFormID(), distance });
				actors.push_back(actor);
			}
		}
		const std::vector<std::uint32_t> chosen = SmpPhysics::NearestActors(std::move(candidates), a_maxActors);
		for (const auto& actor : actors) {
			if (std::find(chosen.begin(), chosen.end(), actor->GetFormID()) != chosen.end())
				AppendSkeletonOf(actor->Get3D(), SmpPhysics::DebugColor::Skeleton, a_out, 0);
		}
	}
	const auto& tracker = Util::BodyCapsules::GetTracker();
	for (const bool left : { true, false })
		AppendSkeletonOf(tracker.GetHandNode(left), SmpPhysics::DebugColor::Fingers, a_out, 0);
}

static std::string_view MaterialName(std::optional<SmpPhysics::HapticMaterial> a_material)
{
	if (!a_material)
		return "nothing";
	switch (*a_material) {
	case SmpPhysics::HapticMaterial::Hair:
		return "hair";
	case SmpPhysics::HapticMaterial::Banner:
		return "banner";
	default:
		return "cloth";
	}
}

json SmpPhysicsFeature::GripReportJson() const
{
	json result;
	result["hdtGripService"] = gripService != nullptr;
	result["higgs"] = gripReport.higgs;
	result["higgsBuild"] = gripReport.higgsBuild;
	result["higgsCast"] = { { "radius", gripReport.cast.radius }, { "distance", gripReport.cast.distance } };
	result["readyWeaponEventsSwallowed"] = SmpPhysics::ReadyWeaponGate::SwallowedCount();
	json higgsSettings;
	static_cast<void>(SmpPhysics::ReadHiggsHaptics([this, &higgsSettings](const char* a_name) {
		const auto value = gripReport.higgs ? Util::Higgs::GetSetting(a_name) : std::nullopt;
		higgsSettings[a_name] = value ? json(*value) : json(nullptr);
		return value;
	}));
	result["haptics"] = { { "strength", settings.HapticStrength }, { "pulsesSent", Util::Haptics::PulsesSent() }, { "higgsSettings", std::move(higgsSettings) },
		{ "counts", { { "grabs", hapticCounts.grabs }, { "pulls", hapticCounts.pulls }, { "slips", hapticCounts.slips }, { "releases", hapticCounts.releases }, { "touches", hapticCounts.touches }, { "brushes", hapticCounts.brushes } } } };
	result["weaponDrawn"] = globals::game::player && globals::game::player->AsActorState()->IsWeaponDrawn();
	result["hands"] = json::array();
	for (std::size_t side = 0; side < gripReport.hands.size(); ++side) {
		const GripDiagnostic& diag = gripReport.hands[side];
		json hdtHolds = json::array();
		for (const HdtHold& hold : heldHdt[side])
			hdtHolds.push_back({ { "bone", hold.bone }, { "accepted", hold.handle != 0 }, { "tension", hold.tension }, { "target", { hold.target.x, hold.target.y, hold.target.z } } });
		result["hands"].push_back({ { "hand", side == 0 ? "left" : "right" }, { "handNodes", diag.handNodes }, { "closed", diag.closed }, { "strandsInReach", diag.inReach }, { "clothInReach", diag.cloth }, { "nearestDistance", diag.nearest }, { "holding", diag.pins }, { "held", diag.held },
			{ "holdingCloth", diag.pins != 0 && !heldCloth[side].shares.empty() }, { "holdDistance", diag.tension },
			{ "higgsDisabled", higgsHandDisabled[side] }, { "dropped", diag.dropped }, { "hdtHolds", std::move(hdtHolds) }, { "touching", MaterialName(handFeel[side].touched) }, { "touchDistance", handFeel[side].touchDistance },
			{ "lastVibration", { { "start", handFeel[side].last.start }, { "end", handFeel[side].last.end }, { "seconds", handFeel[side].last.seconds } } },
			{ "palmTarget", PalmTargetName(diag.target) } });
	}
	return result;
}

void SmpPhysicsFeature::PlaceCrowdHairAtHand(const json& a_args)
{
	const bool left = a_args.value("hand", std::string("right")) == "left";
	const auto index = static_cast<std::size_t>(std::max(a_args.value("index", 0), 0));
	const float away = Util::ClampFinite(a_args.value("away", 0.0f), -kMaxHandPinOffset, kMaxHandPinOffset, 0.0f);
	auto* task = SKSE::GetTaskInterface();
	if (!task)
		return;
	task->AddTask([this, left, index, away] {
		SmpPhysics::Vec3 middle;
		SmpPhysics::Vec3 normal;
		if (const RE::NiAVObject* handNode = Util::BodyCapsules::GetTracker().GetHandNode(left)) {
			const PalmCastFrame cast = PalmCastOf(*handNode, left);
			middle = cast.middle;
			normal = cast.normal;
		} else if (const auto view = globals::game::isVR ? std::nullopt : ViewLineOf()) {
			middle = view->At(kPlacedViewDistance).translation;
			normal = view->direction;
		} else {
			TestBench::GetCrowd().SetReport("The player's hand nodes were not found, so there is no hand to place hair against.");
			return;
		}
		const std::vector<RE::ObjectRefHandle> standing = TestBench::GetCrowd().Standing();
		auto reference = index < standing.size() ? standing[index].get() : nullptr;
		auto* actor = reference ? reference->As<RE::Actor>() : nullptr;
		if (!actor) {
			TestBench::GetCrowd().SetReport(std::format("There is no test character number {}.", index));
			return;
		}
		std::optional<SmpPhysics::Vec3> strand;
		{
			const std::scoped_lock lock(stateMutex);
			for (const auto& entry : claims) {
				const Claim& claim = entry.second;
				if (claim.actorFormID != actor->GetFormID() || !claim.parsed)
					continue;
				const SmpPhysics::SmpRig& rig = claim.parsed->rig;
				const auto positions = claim.BonePositions();
				for (std::size_t bone = 0; bone < rig.bones.size() && !strand; ++bone) {
					SmpPhysics::Vec3 start;
					SmpPhysics::Vec3 end;
					if (!rig.bones[bone].kinematic && StrandSegmentOf(positions, rig, bone, start, end))
						strand = (start + end) * 0.5f;
				}
				if (strand)
					break;
			}
		}
		if (!strand) {
			TestBench::GetCrowd().SetReport(std::format("Test character {} has no claimed hair to place at the hand.", index));
			return;
		}
		const SmpPhysics::Vec3 aim = middle - *strand;
		RE::NiPoint3 offset{ aim.x, aim.y, aim.z };
		if (away != 0.0f) {
			SmpPhysics::Vec3 side = SmpPhysics::Cross(normal, { 0.0f, 0.0f, 1.0f });
			if (SmpPhysics::Length(side) < kParallelAxisEpsilon)
				side = SmpPhysics::Cross(normal, { 1.0f, 0.0f, 0.0f });
			side = SmpPhysics::Normalized(side) * away;
			offset += RE::NiPoint3{ side.x, side.y, side.z };
		}
		actor->SetPosition(actor->GetPosition() + offset, true);
		actor->Update3DPosition(true);
		TestBench::GetCrowd().SetReport(std::format("Placed test character {}'s hair at the {} hand.", index, left ? "left" : "right"));
	});
}

void SmpPhysicsFeature::SetStrandProbe(const json& a_args)
{
	const std::scoped_lock lock(stateMutex);
	strandProbe = {};
	if (!a_args.value("enabled", true))
		return;
	const RE::FormID actorFormID = a_args.value("actorFormID", 0u);
	const std::size_t wanted = static_cast<std::size_t>(std::clamp(a_args.value("count", 1), 1, static_cast<int>(SmpPhysics::kMaxGrabPinsPerHand)));
	SmpPhysics::Vec3 offset{ kDefaultHandPinOffset, 0.0f, 0.0f };
	if (a_args.contains("offset") && a_args["offset"].is_array() && a_args["offset"].size() == 3) {
		float values[3]{};
		for (std::size_t axis = 0; axis < 3; ++axis)
			values[axis] = a_args["offset"][axis].is_number() ? Util::ClampFinite(a_args["offset"][axis].get<float>(), -kMaxHandPinOffset, kMaxHandPinOffset, 0.0f) : 0.0f;
		offset = { values[0], values[1], values[2] };
	}
	const std::uint64_t token = a_args.value("token", std::uint64_t{ 0 });
	for (const auto& entry : claims) {
		const Claim& claim = entry.second;
		if (claim.actorFormID != actorFormID || (token != 0 && entry.first != token) || !claim.parsed)
			continue;
		const SmpPhysics::SmpRig& rig = claim.parsed->rig;
		std::vector<int> parentOf(rig.bones.size(), -1);
		for (const SmpPhysics::RigJoint& joint : rig.joints) {
			if (joint.child >= 0 && static_cast<std::size_t>(joint.child) < parentOf.size())
				parentOf[static_cast<std::size_t>(joint.child)] = joint.parent;
		}
		struct Reach
		{
			float distance;
			std::size_t bone;
		};
		std::vector<Reach> reach;
		const int requested = a_args.value("bone", -1);
		for (std::size_t bone = 0; bone < rig.bones.size() && bone < claim.nodes.size(); ++bone) {
			if (rig.bones[bone].kinematic || !claim.nodes[bone])
				continue;
			const int rootBone = bone < claim.treeKinematicParent.size() ? claim.treeKinematicParent[bone] : -1;
			if (rootBone < 0 || !claim.nodes[static_cast<std::size_t>(rootBone)])
				continue;
			const float distance = requested == static_cast<int>(bone) ? std::numeric_limits<float>::max() :
			                                                             (claim.nodes[bone]->world.translate - claim.nodes[static_cast<std::size_t>(rootBone)]->world.translate).Length();
			reach.push_back({ distance, bone });
		}
		std::sort(reach.begin(), reach.end(), [](const Reach& a_left, const Reach& a_right) { return a_left.distance > a_right.distance; });
		std::vector<std::uint32_t> taken;
		for (const Reach& candidate : reach) {
			if (strandProbe.grabs.size() >= wanted)
				break;
			const std::uint32_t group = StrandGroupOf(rig, parentOf, candidate.bone);
			if (std::find(taken.begin(), taken.end(), group) != taken.end())
				continue;
			SmpPhysics::Vec3 start;
			SmpPhysics::Vec3 end;
			if (!StrandSegmentOf(claim.BonePositions(), rig, candidate.bone, start, end))
				continue;
			taken.push_back(group);
			const SmpPhysics::Vec3 point = (start + end) * 0.5f;
			const SmpPhysics::Transform boneWorld = claim.BoneWorld(candidate.bone);
			const SmpPhysics::Vec3 held = clothClaims.NearestSampled(entry.first, point).value_or(point);
			if (strandProbe.grabs.empty())
				strandProbe.hand.hand.translation = strandProbe.hand.point = held;
			strandProbe.grabs.push_back({ static_cast<int>(candidate.bone), boneWorld.Inverse().TransformPoint(point), held + offset, SmpPhysics::kGrabStiffness });
		}
		if (!strandProbe.grabs.empty()) {
			strandProbe.active = true;
			strandProbe.token = entry.first;
			return;
		}
	}
}

json SmpPhysicsFeature::PoseCheckJson(const json& a_args) const
{
	const std::uint32_t only = a_args.value("actorFormID", 0u);
	json result = json::array();
	const std::scoped_lock lock(stateMutex);
	for (const auto& entry : claims) {
		const Claim& claim = entry.second;
		if (!claim.parsed || claim.nodes.empty() || (only != 0 && claim.actorFormID != only) || claim.restPose.size() != claim.nodes.size())
			continue;
		const SmpPhysics::SmpRig& rig = claim.parsed->rig;
		float fromRest = 0.0f;
		float fromRestSum = 0.0f;
		float fromSag = 0.0f;
		float fromSagSum = 0.0f;
		float fromNode = 0.0f;
		std::size_t counted = 0;
		for (std::size_t bone = 0; bone < rig.bones.size() && bone < claim.nodes.size(); ++bone) {
			if (rig.bones[bone].kinematic || !claim.nodes[bone] || bone >= claim.treeKinematicParent.size())
				continue;
			const auto root = static_cast<std::size_t>(claim.treeKinematicParent[bone]);
			if (root >= claim.nodes.size() || !claim.nodes[root])
				continue;
			const SmpPhysics::Transform solved = claim.BoneWorld(bone);
			const SmpPhysics::Transform animated = ToSolverTransform(claim.nodes[root]->world) * (claim.restPose[root].Inverse() * claim.restPose[bone]);
			const float rest = SmpPhysics::Length(solved.translation - animated.translation);
			fromRest = std::max(fromRest, rest);
			fromRestSum += rest;
			if (bone < claim.sagPose.size() && root < claim.sagPose.size()) {
				const SmpPhysics::Transform settled = ToSolverTransform(claim.nodes[root]->world) * (claim.sagPose[root].Inverse() * claim.sagPose[bone]);
				const float sag = SmpPhysics::Length(solved.translation - settled.translation);
				fromSag = std::max(fromSag, sag);
				fromSagSum += sag;
			}
			const RE::NiPoint3& at = claim.nodes[bone]->world.translate;
			fromNode = std::max(fromNode, SmpPhysics::Length(solved.translation - SmpPhysics::Vec3{ at.x, at.y, at.z }));
			++counted;
		}
		result.push_back({ { "token", entry.first }, { "actorFormID", claim.actorFormID }, { "dynamicBones", counted }, { "maxSolvedFromRest", fromRest },
			{ "meanSolvedFromRest", counted ? fromRestSum / static_cast<float>(counted) : 0.0f }, { "maxSolvedFromNode", fromNode },
			{ "maxSolvedFromSag", fromSag }, { "meanSolvedFromSag", counted ? fromSagSum / static_cast<float>(counted) : 0.0f } });
	}
	return result;
}

json SmpPhysicsFeature::HeldStrandsJson() const
{
	json result = json::array();
	const auto describe = [this](const char* a_hand, std::uint64_t a_token, int a_bone, const SmpPhysics::Vec3& a_local, const SmpPhysics::Vec3& a_target) {
		json entry = { { "hand", a_hand }, { "token", a_token }, { "bone", a_bone }, { "target", { a_target.x, a_target.y, a_target.z } } };
		const auto found = claims.find(a_token);
		if (found != claims.end() && a_bone >= 0 && static_cast<std::size_t>(a_bone) < found->second.nodes.size() && found->second.nodes[static_cast<std::size_t>(a_bone)]) {
			const SmpPhysics::Vec3 at = ToSolverTransform(found->second.nodes[static_cast<std::size_t>(a_bone)]->world).TransformPoint(a_local);
			entry["position"] = { at.x, at.y, at.z };
			entry["distanceToTarget"] = SmpPhysics::Length(at - a_target);
		}
		return entry;
	};
	if (strandProbe.active) {
		for (const SmpPhysics::Grab& grab : strandProbe.grabs)
			result.push_back(describe("probe", strandProbe.token, grab.bone, grab.local, grab.target));
	}
	for (std::size_t side = 0; side < heldPins.size(); ++side) {
		for (const HeldPin& pin : heldPins[side]) {
			SmpPhysics::Vec3 target{};
			const auto found = claims.find(pin.token);
			if (found != claims.end()) {
				for (const SmpPhysics::Grab& grab : found->second.grabs) {
					if (grab.bone == pin.bone)
						target = grab.target;
				}
			}
			result.push_back(describe(side == 0 ? "left" : "right", pin.token, pin.bone, pin.local, target));
		}
	}
	return result;
}

void SmpPhysicsFeature::UpdateExternalColliders(Claim& a_claim)
{
	// A body capsule moves at most 8 units a frame as the tracker reports it; past this a capsule in a slot is another one.
	constexpr float kExternalProxyMaxMove = 24.0f;
	if (a_claim.externalDriver < 0)
		return;
	a_claim.externalColliders.clear();
	a_claim.externalOwners.clear();
	const auto* node = settings.BodyContacts && a_claim.firstKinematicBone >= 0 ? a_claim.nodes[static_cast<std::size_t>(a_claim.firstKinematicBone)].get() : nullptr;
	if (node) {
		std::array<Util::BodyCapsules::Capsule, Util::BodyCapsules::MaxSelectedCapsules> found;
		float nearestGap = 0.0f;
		const HairBound bound = MeasureHairBound(a_claim.nodes, node->world.translate);
		std::size_t count = Util::BodyCapsules::GetTracker().Select(bound.center, bound.radius, kBodyContactReach,
			a_claim.actorFormID, found, nearestGap, true);
		if (count > SmpPhysics::kExternalColliderSlots) {
			// Slots go to the capsules nearest an actual hair bone: ranking by distance from the hair's middle lets a palm near
			// the face fill every slot and drop the fingertips touching it.
			std::vector<SmpPhysics::Vec3> anchors;
			for (std::size_t bone = 0; bone < a_claim.spheres.size(); ++bone) {
				if (!a_claim.spheres[bone].empty())
					anchors.push_back(a_claim.BoneWorld(bone).TransformPoint(a_claim.spheres[bone].front().centerLocal));
			}
			if (!anchors.empty()) {
				constexpr float kBodyRankPenalty = 1.0e6f;
				std::array<std::pair<float, std::size_t>, Util::BodyCapsules::MaxSelectedCapsules> ranked{};
				for (std::size_t index = 0; index < count; ++index) {
					const Util::BodyCapsules::Capsule& capsule = found[index];
					const SmpPhysics::Vec3 start{ capsule.pointA.x, capsule.pointA.y, capsule.pointA.z };
					const SmpPhysics::Vec3 axis = SmpPhysics::Vec3{ capsule.pointB.x, capsule.pointB.y, capsule.pointB.z } - start;
					const float axisLengthSquared = SmpPhysics::Dot(axis, axis);
					float nearestAnchor = std::numeric_limits<float>::max();
					for (const SmpPhysics::Vec3& anchor : anchors) {
						const float along = axisLengthSquared > 0.0f ? std::clamp(SmpPhysics::Dot(anchor - start, axis) / axisLengthSquared, 0.0f, 1.0f) : 0.0f;
						nearestAnchor = std::min(nearestAnchor, SmpPhysics::Length(anchor - (start + axis * along)));
					}
					ranked[index] = { nearestAnchor - capsule.radius + (capsule.appendage ? 0.0f : kBodyRankPenalty), index };
				}
				std::partial_sort(ranked.begin(), ranked.begin() + SmpPhysics::kExternalColliderSlots, ranked.begin() + count);
				std::array<Util::BodyCapsules::Capsule, SmpPhysics::kExternalColliderSlots> chosen;
				for (std::size_t slot = 0; slot < SmpPhysics::kExternalColliderSlots; ++slot)
					chosen[slot] = found[ranked[slot].second];
				std::copy(chosen.begin(), chosen.end(), found.begin());
				count = SmpPhysics::kExternalColliderSlots;
			}
		}
		const SmpPhysics::Vec3 centre{ node->world.translate.x, node->world.translate.y, node->world.translate.z };
		a_claim.externalCentre = centre;
		if (bodyContactProbe.active && bodyContactProbe.actorFormID == a_claim.actorFormID) {
			SmpPhysics::Collider probe;
			probe.type = SmpPhysics::Collider::Type::Capsule;
			probe.driverIndex = a_claim.externalDriver;
			probe.segmentA = centre + bodyContactProbe.offset;
			probe.segmentB = probe.segmentA - SmpPhysics::Vec3{ 0.0f, 0.0f, bodyContactProbe.length };
			probe.radius = bodyContactProbe.radius;
			a_claim.externalColliders.push_back(probe);
			a_claim.externalOwners.push_back(0);
		}
		int stillTouching = 0;
		const auto capsuleTouchesHair = [&a_claim](const SmpPhysics::Vec3& a_start, const SmpPhysics::Vec3& a_end, float a_radius) {
			const SmpPhysics::Vec3 axis = a_end - a_start;
			const float axisLengthSquared = SmpPhysics::Dot(axis, axis);
			for (std::size_t bone = 0; bone < a_claim.spheres.size(); ++bone) {
				if (a_claim.spheres[bone].empty())
					continue;
				const SmpPhysics::Transform world = a_claim.BoneWorld(bone);
				for (const SmpPhysics::BoneSphere& sphere : a_claim.spheres[bone]) {
					const SmpPhysics::Vec3 centre = world.TransformPoint(sphere.centerLocal);
					const float along = axisLengthSquared > 0.0f ? std::clamp(SmpPhysics::Dot(centre - a_start, axis) / axisLengthSquared, 0.0f, 1.0f) : 0.0f;
					if (SmpPhysics::Length(centre - (a_start + axis * along)) < a_radius + sphere.radius + kReleasedHandClearance)
						return true;
				}
			}
			return false;
		};
		for (std::size_t index = 0; index < count && index < found.size(); ++index) {
			if (found[index].appendage && found[index].side >= 0 && (a_claim.grabSides & (1 << found[index].side)) != 0)
				continue;
			const SmpPhysics::Vec3 segmentA{ found[index].pointA.x, found[index].pointA.y, found[index].pointA.z };
			const SmpPhysics::Vec3 segmentB{ found[index].pointB.x, found[index].pointB.y, found[index].pointB.z };
			if (found[index].appendage && found[index].side >= 0 && (a_claim.releasedSides & (1 << found[index].side)) != 0 &&
				capsuleTouchesHair(segmentA, segmentB, found[index].radius)) {
				stillTouching |= 1 << found[index].side;
				continue;
			}
			SmpPhysics::Collider collider;
			collider.type = SmpPhysics::Collider::Type::Capsule;
			collider.driverIndex = a_claim.externalDriver;
			collider.segmentA = segmentA;
			collider.segmentB = segmentB;
			collider.radius = found[index].radius;
			a_claim.externalColliders.push_back(collider);
			a_claim.externalOwners.push_back(found[index].owner);
		}
		for (std::size_t side = 0; side < a_claim.releasedFrames.size(); ++side) {
			const int bit = 1 << side;
			if ((a_claim.releasedSides & bit) == 0)
				continue;
			if ((stillTouching & bit) == 0 || ++a_claim.releasedFrames[side] > kReleasedHandMaxFrames)
				a_claim.releasedSides &= ~bit;
		}
	}
	if (a_claim.cloth && node) {
		const HairBound bound = MeasureHairBound(a_claim.nodes, node->world.translate);
		for (const Util::BodyCapsules::Capsule& object : Util::HavokObjects::Near(bound.center, bound.radius, kBodyContactReach)) {
			if (a_claim.externalColliders.size() >= SmpPhysics::kExternalColliderSlots)
				break;
			SmpPhysics::Collider collider;
			collider.type = SmpPhysics::Collider::Type::Capsule;
			collider.driverIndex = a_claim.externalDriver;
			collider.segmentA = { object.pointA.x, object.pointA.y, object.pointA.z };
			collider.segmentB = { object.pointB.x, object.pointB.y, object.pointB.z };
			collider.radius = object.radius;
			a_claim.externalColliders.push_back(collider);
			a_claim.externalOwners.push_back(object.owner);
		}
	}
	if (a_claim.firstKinematicBone >= 0) {
		for (const SmpPhysics::ExternalProxy& wall : a_claim.seatBack.Proxies(a_claim.BoneWorld(static_cast<std::size_t>(a_claim.firstKinematicBone)).translation)) {
			SmpPhysics::Collider collider;
			collider.type = SmpPhysics::Collider::Type::Capsule;
			collider.driverIndex = a_claim.externalDriver;
			collider.segmentA = wall.segmentA;
			collider.segmentB = wall.segmentB;
			collider.radius = wall.radius;
			a_claim.externalColliders.insert(a_claim.externalColliders.begin(), collider);
			a_claim.externalOwners.insert(a_claim.externalOwners.begin(), wall.owner);
		}
	}
	a_claim.externalColliders.resize(std::min(a_claim.externalColliders.size(), SmpPhysics::kExternalColliderSlots));
	a_claim.externalOwners.resize(a_claim.externalColliders.size());
	a_claim.externalCount = static_cast<int>(a_claim.externalColliders.size());
	std::array<SmpPhysics::ExternalProxy, SmpPhysics::kExternalColliderSlots> proxies{};
	for (std::size_t index = 0; index < a_claim.externalColliders.size(); ++index)
		proxies[index] = { a_claim.externalOwners[index], a_claim.externalColliders[index].segmentA, a_claim.externalColliders[index].segmentB, a_claim.externalColliders[index].radius };
	const std::uint32_t fresh = SmpPhysics::AssignExternalSlots(a_claim.externalSlots, { proxies.data(), a_claim.externalColliders.size() }, kExternalProxyMaxMove);
	a_claim.externalPacked.assign(SmpPhysics::kExternalColliderSlots, SmpPhysics::GpuRig::PackCollider(SmpPhysics::Collider{}));
	for (std::size_t slot = 0; slot < a_claim.externalSlots.size(); ++slot) {
		const std::size_t driver = static_cast<std::size_t>(a_claim.externalDriver) + 1 + slot;
		if (!a_claim.externalSlots[slot].used || driver >= a_claim.driverWorld.size())
			continue;
		a_claim.driverWorld[driver] = SmpPhysics::ExternalSlotWorld(a_claim.externalSlots[slot]);
		a_claim.externalPacked[slot] = SmpPhysics::GpuRig::PackCollider(SmpPhysics::ExternalSlotCollider(a_claim.externalSlots[slot], static_cast<int>(driver)));
		if ((fresh & (1u << slot)) != 0)
			a_claim.freshDrivers.push_back(static_cast<std::uint32_t>(driver));
	}
}

void SmpPhysicsFeature::StepClaims()
{
	gpuSkinning.SetBatched(settings.BatchSkinPalette);
	gpuSkinning.SetEnabled(linked.load(std::memory_order_acquire) && settings.Enabled && settings.GpuSkinning &&
						   gpuSolver.Available());
	if (!linked.load(std::memory_order_acquire))
		return;
	if (!settings.Enabled) {
		if (!claimsHandedBack) {
			claimsHandedBack = true;
			{
				const std::scoped_lock lock(stateMutex);
				clothClaims.Reset();
				ReleaseGrabState();
			}
			ReevaluateClaimedActors();
		}
		return;
	}
	if (claimsHandedBack) {
		claimsHandedBack = false;
		ReevaluateAllActors();
	}
	if (gamePaused.load(std::memory_order_relaxed))
		return;
	RunWindProbe();
	RunWorldPoolGather();
	{
		const std::scoped_lock lock(stateMutex);
		if (claims.empty()) {
			if (gripService && settings.BodyContacts) {
				Util::BodyCapsules::GetTracker().Update(kBodyContactRange);
				UpdateStrandGrabs(std::clamp(globals::game::deltaTime ? *globals::game::deltaTime : RE::GetSecondsSinceLastFrame(), kMinFrameDelta, kMaxFrameDelta));
				UpdateGrabDebug();
				return;
			}
			ReleaseGrabState();
			debugReachSegments.clear();
			debugGrabBones.clear();
			UpdateGrabDebug();
			return;
		}
	}
	if (settings.BodyContacts)
		Util::BodyCapsules::GetTracker().Update(kBodyContactRange);
	RefreshWorldPool();

	ZoneScopedN("SmpPhysics::Step");

	const auto* camera = globals::game::playerCamera;
	const RE::NiPoint3 cameraPosition = camera ? camera->GetRuntimeData2().pos : RE::NiPoint3{};
	const float frameDelta = std::clamp(globals::game::deltaTime ? *globals::game::deltaTime : RE::GetSecondsSinceLastFrame(),
		kMinFrameDelta, kMaxFrameDelta);

	gpuSolver.CheckDeviceRemoved();
	const bool useGpu = gpuSolver.Available();
	std::vector<RE::FormID> refitActors;
	hdt::PluginInterface* smpInterface = nullptr;

	double totalMicroseconds = 0.0;
	{
		const std::scoped_lock lock(stateMutex);
		UpdateWind(frameDelta);
		ApplyCulling();
		UpdateStrandGrabs(frameDelta);
		UpdateGrabDebug();
		std::vector<SmpPhysics::GpuSolver::ClaimResult> results;
		std::unordered_map<std::uint64_t, std::size_t> resultOfToken;
		{
			ZoneScopedN("SmpPhysics::PollResults");
			if (useGpu && gpuSolver.Poll(results)) {
				for (std::size_t index = 0; index < results.size(); ++index)
					resultOfToken.emplace(results[index].token, index);
			}
		}

		registrationsThisFrame = 0u;
		if (simulatedNodesSerial != claimSetSerial) {
			simulatedNodesSerial = claimSetSerial;
			simulatedNodes.clear();
			for (const auto& entry : claims) {
				for (const auto& node : entry.second.nodes)
					simulatedNodes.insert(node.get());
			}
		}
		std::vector<SmpPhysics::GpuSolver::FrameClaim> submissions;
		{
			ZoneScopedN("SmpPhysics::StepClaims");
			for (auto& entry : claims) {
				const auto found = resultOfToken.find(entry.first);
				const SmpPhysics::GpuSolver::ClaimResult* result = found == resultOfToken.end() ? nullptr : &results[found->second];
				if (!StepClaim(entry.second, cameraPosition, camera != nullptr, frameDelta, result, submissions))
					continue;
				totalMicroseconds += entry.second.stepMicroseconds;
				const RE::FormID formID = entry.second.actorFormID;
				if ((TurnedOutToBeCloth(entry.second) || WornMeshesChanged(entry.second, frameDelta)) &&
					std::find(refitActors.begin(), refitActors.end(), formID) == refitActors.end())
					refitActors.push_back(formID);
			}
		}

		for (auto claim = claims.begin(); claim != claims.end();) {
			if (claim->second.missingActorFrames < kStaleClaimFrames) {
				++claim;
				continue;
			}
			logger::info("{} Dropping the claim for '{}' (token {}): its actor no longer exists", kLogPrefix, claim->second.physicsFile, claim->first);
			gpuSolver.RemoveClaim(claim->first);
			gpuSkinning.RemoveClaim(claim->first);
			clothClaims.Remove(claim->first);
			claim = claims.erase(claim);
			++claimSetSerial;
		}

		for (auto claim = claims.begin(); claim != claims.end();) {
			if (!SmpPhysics::ShouldHandBack(useGpu, claim->second.gpuRegistrationFailed)) {
				++claim;
				continue;
			}
			logger::warn("{} Handing '{}' (token {}) back to hdtSMP64: {}", kLogPrefix, claim->second.physicsFile, claim->first,
				useGpu ? "the GPU solver could not take its rig" : gpuSolver.UnavailableReason());
			if (claim->second.actorFormID != 0) {
				handedBack.insert({ claim->second.actorFormID, Util::ToLowerAscii(claim->second.physicsFile) });
				if (std::find(refitActors.begin(), refitActors.end(), claim->second.actorFormID) == refitActors.end())
					refitActors.push_back(claim->second.actorFormID);
			}
			gpuSolver.RemoveClaim(claim->first);
			gpuSkinning.RemoveClaim(claim->first);
			clothClaims.Remove(claim->first);
			claim = claims.erase(claim);
			++claimSetSerial;
		}
		smpInterface = linkedInterface;

		for (const RE::FormID formID : bodyShapeActors) {
			if (std::find(refitActors.begin(), refitActors.end(), formID) == refitActors.end())
				refitActors.push_back(formID);
		}
		bodyShapeActors.clear();

		bool submitted = false;
		{
			ZoneScopedN("SmpPhysics::Submit");
			gpuSolver.SetFlushAfterSubmit(settings.FlushAfterSubmit);
			submitted = !submissions.empty() && gpuSolver.SubmitFrame(submissions);
			if (const auto stall = submissions.empty() ? std::nullopt : stepWatch.Note(gpuSolver.LastSkip(), frameDelta))
				logger::warn("{} {} of the last {} GPU steps were skipped, the latest because {}; the hair and cloth this plugin simulates look stiff while this lasts",
					kLogPrefix, stall->skipped, stall->frames, SmpPhysics::StepSkipReason(stall->cause));
		}
		const auto poseReady = [&](const Claim& a_claim) {
			return useGpu && a_claim.gpuRegistered && !a_claim.inactive && !a_claim.settling.stopped && !a_claim.culled() && a_claim.missingActorFrames == 0 &&
			       a_claim.lastCameraDistance <= settings.SimulationDistance && gpuSolver.PoseReady(a_claim.token);
		};
		const SmpPhysics::ContactViews clothContacts = submitted ? gpuSolver.ClothContactViews() : SmpPhysics::ContactViews{};
		for (auto& entry : claims) {
			Claim& claim = entry.second;
			if (!claim.parsed || claim.cardGeometries.empty() || claim.steppedFrames == 0)
				continue;
			SmpPhysics::ClothClaims::ClothClaimInputs inputs;
			inputs.restart = std::exchange(claim.clothRestart, false);
			inputs.token = claim.token;
			inputs.actorFormID = claim.actorFormID;
			inputs.rig = &claim.parsed->rig;
			inputs.skins = &claim.skins;
			inputs.geometries = &claim.cardGeometries;
			inputs.wind = claim.wind;
			inputs.windTime = windClock;
			inputs.windFactor = claim.windFactor;
			inputs.gravityScale = settings.GravityScale;
			inputs.dampingScale = settings.DampingScale;
			inputs.cloak = claim.cloth;
			inputs.restColliders = &claim.colliders;
			inputs.driverWorld = &claim.driverWorld;
			inputs.surfaces = &claim.surfaces;
			inputs.treeSlot = submitted && gpuSolver.SubmittedThisFrame(claim.token) ?
			                      gpuSolver.ClothTreeSlot(claim.token) :
			                      SmpPhysics::GpuSolver::kNoTree;
			inputs.active = poseReady(claim);
			inputs.settled = claim.settling.stopped;
			inputs.hands = claim.hands;
			clothClaims.Prepare(inputs);
		}
		clothClaims.Step(frameDelta, clothContacts);
		const auto worldsView = gpuSolver.WorldsView();
		for (auto& entry : claims)
			gpuSkinning.SetClaimState(entry.first, poseReady(entry.second), worldsView, gpuSolver.Frame());
		NoteNodeWriters();
		gpuSkinning.BuildBatch();
		totalStepMicroseconds = totalMicroseconds;
	}

	if (smpInterface) {
		const bool driven = smpInterface->isPlayerBodyCameraDriven();
		if (playerCameraDriven.exchange(driven) != driven)
			ReevaluatePlayer();
	}

	// Asking hdtSMP64 to re-run claiming is what rebuilds the proxies from what the actor now wears, and it
	// re-enters claim() and takes stateMutex, so it cannot be done while the lock above is held.
	for (const RE::FormID formID : refitActors)
		ReevaluateActor(RE::TESForm::LookupByID<RE::Actor>(formID));
}

bool SmpPhysicsFeature::RegisterClaimForGpu(Claim& a_claim)
{
	ZoneScopedN("SmpPhysics::RegisterClaim");
	if (!a_claim.parsed)
		return false;
	std::vector<SmpPhysics::Transform> freshRest;
	std::size_t freshDynamic = 0;
	float freshScale = 1.0f;
	// StepClaims holds stateMutex here and RecordDecline locks it, so this must not go through ResolveRestPose.
	if (ReadRestPose(a_claim.parsed->rig, a_claim.nodes, freshRest, freshDynamic, freshScale) &&
		freshRest.size() == a_claim.restPose.size()) {
		float worstGap = 0.0f;
		for (std::size_t index = 0; index < freshRest.size(); ++index)
			worstGap = std::max(worstGap, SmpPhysics::Length(freshRest[index].translation - a_claim.restPose[index].translation));
		logger::info("{} '{}' rest pose refreshed at registration: worst bone moved {:.2f}, body scale {:.4f} was {:.4f}", kLogPrefix,
			a_claim.physicsFile, worstGap, freshScale, a_claim.solverParams.bodyScale);
		a_claim.restPose = std::move(freshRest);
		if (std::isfinite(freshScale) && freshScale > 0.0f)
			a_claim.solverParams.bodyScale = freshScale;
		a_claim.boneReach = SmpPhysics::GpuRig::BuildBoneReach(a_claim.parsed->rig, a_claim.restPose, kBoneReachSlack, kBoneReachMargin, a_claim.solverParams.bodyScale);
	}
	std::string reason;
	bool retryable = false;
	if (!gpuSolver.AddClaim(a_claim.token, a_claim.parsed->rig, a_claim.restPose, a_claim.solverParams,
			a_claim.gpuCollision, a_claim.surfaces, a_claim.windAreas, reason, retryable)) {
		a_claim.gpuRegistrationRetry = retryable;
		logger::info("{} '{}' stays at the engine's pose{}: {}", kLogPrefix, a_claim.physicsFile, retryable ? " this frame" : "", reason);
		return false;
	}
	a_claim.gpuRegistrationRetry = false;
	a_claim.previousKinematic = a_claim.kinematicInput;
	return true;
}

void SmpPhysicsFeature::MeasureWindAreas(Claim& a_claim)
{
	a_claim.windMeasured = true;
	if (!a_claim.parsed)
		return;
	const SmpPhysics::SmpRig& rig = a_claim.parsed->rig;
	std::vector<SmpPhysics::CardSkin> cards;
	for (std::size_t index = 0; index < a_claim.skins.size() && index < a_claim.cardGeometries.size(); ++index) {
		const RE::NiSkinInstance* skin = a_claim.skins[index].get();
		if (!skin || !skin->skinData || !skin->bones)
			continue;
		SmpPhysics::CardSkin card = SmpPhysics::MakeCardSkin(*skin, a_claim.nodes, rig);
		std::string reason;
		if (SmpPhysics::ReadCardVertices(a_claim.cardGeometries[index].get(), card.vertices, reason) &&
			SmpPhysics::ReadCardTriangles(a_claim.cardGeometries[index].get(), card.triangles, reason))
			cards.push_back(std::move(card));
	}
	if (cards.empty())
		return;
	a_claim.windAreas = SmpPhysics::EstimateBoneWindAreas(rig, cards);
}

void SmpPhysicsFeature::NoteNodeWriters()
{
	const auto alive = [this](std::uint64_t a_token) { return claims.contains(a_token); };
	const auto forEachNode = [this](std::uint64_t a_token, auto&& a_visit) {
		const Claim& claim = claims.find(a_token)->second;
		for (std::size_t index = 0; claim.parsed && index < claim.parsed->rig.bones.size(); ++index) {
			if (!claim.parsed->rig.bones[index].kinematic && claim.nodes[index])
				a_visit(claim.nodes[index].get());
		}
	};
	if (nodeWriter.EndFrame(claimSetSerial, alive, forEachNode))
		++nodeWriterSerial;
}

std::uint64_t SmpPhysicsFeature::SiblingSignature(const Claim& a_claim) const
{
	std::uint64_t signature = 0;
	for (const auto& entry : claims) {
		const Claim& sibling = entry.second;
		if (sibling.token != a_claim.token && sibling.actorFormID == a_claim.actorFormID && sibling.gpuRegistered)
			signature += sibling.token * 0x9E3779B97F4A7C15ull + 1u;
	}
	return signature;
}

void SmpPhysicsFeature::BindClaimSkins(Claim& a_claim)
{
	ZoneScopedN("SmpPhysics::BindClaimSkins");
	const auto bindStart = std::chrono::steady_clock::now();
	a_claim.skinsBound = true;
	a_claim.skinsSiblings = SiblingSignature(a_claim);
	a_claim.skinsWriters = nodeWriterSerial;
	const auto offset = gpuSolver.BoneOffset(a_claim.token);
	if (!offset || !a_claim.parsed)
		return;

	// Registering a skin is what lets GpuSkinning read its bones every frame, so a skin naming a freed bone is left to the engine.
	const RE::Actor* boundActor = RE::TESForm::LookupByID<RE::Actor>(a_claim.actorFormID);
	std::optional<SmpPhysics::LiveSceneScope> liveNodes;
	if (boundActor && boundActor->Get3D(false))
		liveNodes.emplace(SmpPhysics::WalkedNodes({ boundActor->Get3D(false), boundActor->Get3D(true) }));
	std::size_t bound = 0;
	for (std::size_t skinIndex = 0; skinIndex < a_claim.skins.size(); ++skinIndex) {
		RE::NiSkinInstance* skin = a_claim.skins[skinIndex].get();
		if (!skin || !skin->skinData || !skin->bones)
			continue;
		const std::uint32_t count = skin->skinData->GetBoneCount();
		if (!SmpPhysics::LiveSceneScope::AllLive(skin->bones, count))
			continue;
		std::vector<std::uint32_t> slots(count, SmpPhysics::GpuSkinning::kStaticBone);
		std::vector<SmpPhysics::SkinRows> skinToBone(count);
		bool anyDynamic = false;
		std::vector<std::uint64_t> others;
		for (std::uint32_t index = 0; index < count; ++index) {
			// Several of an actor's claims can simulate one node and the last to write it wins, so the bone is drawn from that claim's pose.
			const std::uint64_t* writer = nodeWriter.Find(skin->bones[index]);
			const auto owner = !writer || *writer == a_claim.token ? claims.end() : claims.find(*writer);
			const bool sibling = owner != claims.end() && owner->second.actorFormID == a_claim.actorFormID && owner->second.gpuRegistered && owner->second.parsed;
			const Claim& source = sibling ? owner->second : a_claim;
			const auto sourceOffset = sibling ? gpuSolver.BoneOffset(source.token) : offset;
			for (std::size_t bone = 0; sourceOffset && (sibling || owner == claims.end()) && bone < source.nodes.size(); ++bone) {
				if (source.nodes[bone].get() == skin->bones[index] && !source.parsed->rig.bones[bone].kinematic) {
					slots[index] = *sourceOffset + static_cast<std::uint32_t>(bone);
					anyDynamic = true;
					if (sibling && std::ranges::find(others, source.token) == others.end())
						others.push_back(source.token);
					break;
				}
			}
			const RE::NiTransform transform = skin->skinData->GetBoneDataSkinToBone(index);
			skinToBone[index] = SmpPhysics::PackSkinToBone(transform.rotate.entry, transform.scale,
				transform.translate.x, transform.translate.y, transform.translate.z);
		}
		if (anyDynamic && gpuSkinning.Register(skin, a_claim.token, std::move(slots), std::move(skinToBone), std::move(others)))
			++bound;
	}
	logger::info("{} '{}': {} of {} skinned meshes will be drawn from the GPU solver ({} ms)", kLogPrefix, a_claim.physicsFile, bound, a_claim.skins.size(),
		std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - bindStart).count());
}

void SmpPhysicsFeature::RestartClaim(Claim& a_claim)
{
	a_claim.gpuResetRequested = true;
	a_claim.clothRestart = true;
	a_claim.gpuHasPrevious = false;
	a_claim.gpuLastBones.clear();
	a_claim.settling = {};
	a_claim.seatBack.Clear();
	if (a_claim.ground)
		a_claim.ground->Restart();
}

bool SmpPhysicsFeature::ClaimReady(Claim& a_claim, const RE::Actor* a_actor)
{
	if (a_claim.actorFormID != 0) {
		a_claim.missingActorFrames = a_actor ? 0u : a_claim.missingActorFrames + 1u;
		if (!a_actor || !a_actor->Is3DLoaded()) {
			++a_claim.skippedNotReadyFrames;
			return false;
		}
	}

	const SmpPhysics::SmpRig& rig = a_claim.parsed->rig;
	for (std::size_t index = 0; index < rig.bones.size(); ++index) {
		if (!rig.bones[index].kinematic)
			continue;
		const auto* node = a_claim.nodes[index].get();
		if (!node || !node->parent) {
			++a_claim.skippedNotReadyFrames;
			return false;
		}
	}
	return true;
}

bool SmpPhysicsFeature::UpdateClaimInactive(Claim& a_claim, const RE::Actor* a_actor)
{
	if (!a_actor)
		return false;
	bool inactive = false;
	if (a_claim.headPart && a_claim.hideUnderWig) {
		auto* actor = const_cast<RE::Actor*>(a_actor);
		inactive = actor->GetWornArmor(RE::BIPED_MODEL::BipedObjectSlot::kHair) != nullptr ||
		           actor->GetWornArmor(RE::BIPED_MODEL::BipedObjectSlot::kLongHair) != nullptr;
	}
	if (a_claim.firstPersonOff && a_actor == globals::game::player && globals::game::playerCamera &&
		globals::game::playerCamera->currentState == globals::game::playerCamera->GetRuntimeData().cameraStates[0])
		inactive = true;
	if (SmpPhysics::IdleForActorState(a_claim.stateRules, a_actor == globals::game::player, a_actor->IsDead(),
			Util::HasActiveInvisibility(const_cast<RE::Actor*>(a_actor))))
		inactive = true;
	a_claim.inactive = inactive;
	if (inactive) {
		RestartClaim(a_claim);
	}
	return inactive;
}

bool SmpPhysicsFeature::ClaimInRange(Claim& a_claim, const RE::NiPoint3& a_cameraPosition, bool a_haveCameraPosition)
{
	if (!a_haveCameraPosition || a_claim.firstKinematicBone < 0)
		return true;
	const auto* node = a_claim.nodes[static_cast<std::size_t>(a_claim.firstKinematicBone)].get();
	if (!node) {
		++a_claim.skippedNotReadyFrames;
		return false;
	}
	a_claim.lastCameraDistance = node->world.translate.GetDistance(a_cameraPosition);
	if (a_claim.lastCameraDistance > settings.SimulationDistance) {
		++a_claim.skippedByDistanceFrames;
		RestartClaim(a_claim);
		return false;
	}
	return true;
}

bool SmpPhysicsFeature::ClaimSettled(Claim& a_claim, const RE::Actor* a_actor, float a_frameDelta)
{
	if (!a_actor || !SmpPhysics::ComesToRest(a_claim.stateRules, a_actor == globals::game::player, a_actor->IsDead()) || a_claim.firstKinematicBone < 0 ||
		a_claim.gpuLastBones.size() != a_claim.nodes.size() || !a_claim.hands.empty() || !a_claim.grabs.empty()) {
		a_claim.settling = {};
		return false;
	}
	return SmpPhysics::Settle(a_claim.settling, ToSolverTransform(a_claim.nodes[static_cast<std::size_t>(a_claim.firstKinematicBone)]->world), a_frameDelta);
}

void SmpPhysicsFeature::ReadKinematicInput(Claim& a_claim)
{
	const SmpPhysics::SmpRig& rig = a_claim.parsed->rig;
	for (std::size_t index = 0; index < rig.bones.size(); ++index) {
		if (rig.bones[index].kinematic)
			a_claim.kinematicInput[index] = ToSolverTransform(a_claim.nodes[index]->world);
	}
}

void SmpPhysicsFeature::GatherSolverInput(Claim& a_claim)
{
	const SmpPhysics::SmpRig& rig = a_claim.parsed->rig;
	ReadKinematicInput(a_claim);
	gpuSkinning.RecordStepPoses(a_claim.token);
	if (a_claim.driverAnchor.size() != a_claim.collisionDrivers.size() && a_claim.restPose.size() == a_claim.nodes.size()) {
		const std::vector<int> anchors = SmpPhysics::KinematicAnchors(rig);
		a_claim.driverAnchor.assign(a_claim.collisionDrivers.size(), { -1, -1 });
		for (std::size_t index = 0; index < a_claim.collisionDrivers.size(); ++index) {
			for (std::size_t bone = 0; bone < a_claim.nodes.size(); ++bone) {
				if (rig.bones[bone].kinematic || a_claim.nodes[bone].get() != a_claim.collisionDrivers[index].get())
					continue;
				if (anchors[bone] >= 0)
					a_claim.driverAnchor[index] = { static_cast<int>(bone), anchors[bone] };
				break;
			}
		}
	}
	for (std::size_t index = 0; index < a_claim.collisionDrivers.size(); ++index) {
		const auto* node = a_claim.collisionDrivers[index].get();
		a_claim.driverWorld[index] = node != nullptr ? ToSolverTransform(node->world) : SmpPhysics::Transform{};
		if (index < a_claim.driverAnchor.size() && a_claim.driverAnchor[index].second >= 0) {
			const auto [bone, anchor] = a_claim.driverAnchor[index];
			a_claim.driverWorld[index] = a_claim.gpuLastBones.size() == a_claim.nodes.size() ? a_claim.BoneWorld(static_cast<std::size_t>(bone)) :
			                                                                                   a_claim.kinematicInput[static_cast<std::size_t>(anchor)] * a_claim.restPose[static_cast<std::size_t>(anchor)].Inverse() * a_claim.restPose[static_cast<std::size_t>(bone)];
		}
	}
	a_claim.freshDrivers.clear();
	UpdateExternalColliders(a_claim);

	if (!a_claim.windMeasured)
		MeasureWindAreas(a_claim);
}

bool SmpPhysicsFeature::RootTeleported(const Claim& a_claim) const
{
	const SmpPhysics::SmpRig& rig = a_claim.parsed->rig;
	std::size_t kinematic = 0;
	std::size_t turned = 0;
	for (std::size_t index = 0; index < rig.bones.size(); ++index) {
		if (!rig.bones[index].kinematic)
			continue;
		const SmpPhysics::Vec3 moved = a_claim.kinematicInput[index].translation - a_claim.previousKinematic[index].translation;
		if (SmpPhysics::Dot(moved, moved) > kTeleportDistance * kTeleportDistance)
			return true;
		++kinematic;
		if (SmpPhysics::TurnAngle(a_claim.previousKinematic[index].rotation, a_claim.kinematicInput[index].rotation) > kTeleportTurn)
			++turned;
	}
	// One animated bone can swing this far in a frame; the skeleton turning takes most of them with it.
	return turned * 2 > kinematic;
}

void SmpPhysicsFeature::SubmitGpuFrame(Claim& a_claim, float a_frameDelta, std::vector<SmpPhysics::GpuSolver::FrameClaim>& a_submissions)
{
	SmpPhysics::GpuSolver::FrameClaim submission;
	submission.token = a_claim.token;
	submission.kinematicWorld = &a_claim.kinematicInput;
	submission.driverWorld = &a_claim.driverWorld;
	submission.externalColliders = a_claim.externalDriver >= 0 ? &a_claim.externalPacked : nullptr;
	submission.freshDrivers = &a_claim.freshDrivers;
	submission.hasPreviousInput = a_claim.gpuHasPrevious;
	submission.resetRequested = a_claim.gpuResetRequested;
	submission.deltaTime = a_frameDelta;
	submission.wind = a_claim.wind;
	submission.windTime = windClock;
	submission.windFactor = a_claim.windFactor;
	submission.rigidContacts = settings.RigidContacts;
	submission.grabs = a_claim.grabs;
	submission.ground = a_claim.ground ? a_claim.ground->Ground() : nullptr;
	a_submissions.push_back(submission);
	a_claim.gpuHasPrevious = true;
}

void SmpPhysicsFeature::WriteBackPose(Claim& a_claim)
{
	const SmpPhysics::SmpRig& rig = a_claim.parsed->rig;
	nodeWriter.Wrote(a_claim.token);
	for (std::size_t index = 0; index < rig.bones.size(); ++index) {
		if (rig.bones[index].kinematic)
			continue;
		auto* node = a_claim.nodes[index].get();
		if (!node)
			continue;
		const SmpPhysics::Transform world = a_claim.kinematicInput[static_cast<std::size_t>(a_claim.treeKinematicParent[index])] * a_claim.gpuLastBones[index];
		SmpPhysics::ToRotationMatrix(world.rotation, node->world.rotate.entry);
		node->world.translate = RE::NiPoint3{ world.translation.x, world.translation.y, world.translation.z };
	}

	RE::NiUpdateData updateData{};
	const std::function<void(RE::NiAVObject*)> propagate = [&](RE::NiAVObject* a_node) {
		auto* parent = a_node ? a_node->AsNode() : nullptr;
		if (!parent)
			return;
		for (auto& child : parent->GetChildren()) {
			if (!child || simulatedNodes.contains(child.get()))
				continue;
			child->UpdateWorldData(&updateData);
			propagate(child.get());
		}
	};
	for (std::size_t index = 0; index < rig.bones.size(); ++index) {
		if (!rig.bones[index].kinematic)
			propagate(a_claim.nodes[index].get());
	}
}

bool SmpPhysicsFeature::StepClaim(Claim& a_claim, const RE::NiPoint3& a_cameraPosition, bool a_haveCameraPosition, float a_frameDelta,
	const SmpPhysics::GpuSolver::ClaimResult* a_gpuResult, std::vector<SmpPhysics::GpuSolver::FrameClaim>& a_submissions)
{
	if (!a_claim.parsed)
		return false;

	const std::size_t boneCount = a_claim.parsed->rig.bones.size();
	if (a_claim.nodes.size() != boneCount || a_claim.kinematicInput.size() != boneCount || a_claim.previousKinematic.size() != boneCount)
		return false;

	const auto* actor = a_claim.actorFormID != 0 ? RE::TESForm::LookupByID<RE::Actor>(a_claim.actorFormID) : nullptr;
	if (!ClaimReady(a_claim, actor) || UpdateClaimInactive(a_claim, actor))
		return false;
	if (ClaimSettled(a_claim, actor, a_frameDelta)) {
		ReadKinematicInput(a_claim);
		WriteBackPose(a_claim);
		// What the body moved while the cape was stopped is not a speed.
		a_claim.gpuHasPrevious = false;
		return false;
	}
	if (a_claim.culled()) {
		RestartClaim(a_claim);
		return false;
	}
	if (!ClaimInRange(a_claim, a_cameraPosition, a_haveCameraPosition))
		return false;
	const bool useGpu = gpuSolver.Available();
	const bool registering = useGpu && !a_claim.gpuRegistered && !a_claim.gpuRegistrationFailed;
	if (registering && registrationsThisFrame >= kRegistrationsPerFrame)
		return false;
	++a_claim.steppedFrames;

	const auto start = std::chrono::steady_clock::now();
	GatherSolverInput(a_claim);

	if (registering) {
		++registrationsThisFrame;
		a_claim.gpuRegistered = RegisterClaimForGpu(a_claim);
		// A lock another mod held for the moment is not the solver failing to take the rig.
		a_claim.gpuRegistrationFailed = SmpPhysics::RegistrationFailed(a_claim.gpuRegistered, a_claim.gpuRegistrationRetry);
		if (a_claim.gpuRegistered && !a_claim.skinsBound)
			BindClaimSkins(a_claim);
	} else if (a_claim.gpuRegistered && a_claim.skinsBound && (a_claim.skinsWriters != nodeWriterSerial || a_claim.skinsSiblings != SiblingSignature(a_claim))) {
		BindClaimSkins(a_claim);
	}

	const bool teleported = RootTeleported(a_claim);
	const bool gpuDrives = useGpu && a_claim.gpuRegistered;
	UpdateClaimWindExposure(a_claim, a_frameDelta);
	if (teleported)
		RestartClaim(a_claim);
	UpdateFloor(a_claim, a_frameDelta);

	if (gpuDrives)
		SubmitGpuFrame(a_claim, a_frameDelta, a_submissions);
	a_claim.gpuResetRequested = false;

	a_claim.previousKinematic = a_claim.kinematicInput;

	if (a_gpuResult && a_gpuResult->failed)
		RestartClaim(a_claim);

	const bool applyGpu = gpuDrives && a_gpuResult && a_gpuResult->bones.size() == boneCount;
	if (applyGpu && !a_gpuResult->failed) {
		if (SmpPhysics::GpuRig::PoseIsFinite(a_claim.parsed->rig, a_gpuResult->bones)) {
			a_claim.gpuLastBones = a_gpuResult->bones;
			a_claim.gpuAppliedFrame = a_gpuResult->frame;
		}
	}
	const bool holdGpu = gpuDrives && a_claim.gpuLastBones.size() == boneCount;

	if (holdGpu)
		WriteBackPose(a_claim);

	a_claim.stepMicroseconds = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start).count();
	return true;
}
