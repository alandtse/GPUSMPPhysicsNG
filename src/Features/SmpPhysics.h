#pragma once

#include "Features/SmpPhysics/ClaimOverrides.h"
#include "Features/SmpPhysics/CrowdHairParts.h"
#include "Features/SmpPhysics/CrowdWigs.h"
#include "Features/SmpPhysics/HairTarget.h"
#include "Features/SmpPhysics/HdtSolverConfig.h"
#include "Features/SmpPhysics/WorldGather.h"

#include "Feature.h"
#include "d3d/GpuSolver.h"
#include "engine/ActivateGate.h"
#include "engine/ClothClaims.h"
#include "engine/DebugLines.h"
#include "engine/GpuSkinning.h"
#include "smp/BodyScanPacing.h"
#include "smp/BoundBones.h"
#include "smp/ClaimPolicy.h"
#include "smp/ClaimTally.h"
#include "smp/Collision.h"
#include "smp/CollisionOverride.h"
#include "smp/ExternalSlots.h"
#include "smp/FloorFit.h"
#include "smp/GroundHeights.h"
#include "smp/ItemStats.h"
#include "smp/NodeWriters.h"
#include "smp/PhysicsHealth.h"
#include "smp/RefitGuard.h"
#include "smp/RepairLog.h"
#include "smp/SeatBack.h"
#include "smp/SelfWindShelter.h"
#include "smp/SkinnedSurface.h"
#include "smp/SmpRig.h"
#include "smp/SolverCommon.h"
#include "smp/StrandGrab.h"

#include "hdtSMP64/PluginAPI.h"

#include <array>
#include <atomic>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

struct ViewLine;

namespace Util::BodyCapsules
{
	struct Capsule;
}

/** @brief Bounds of the user-facing settings, shared by the settings page and the feature's own clamping. */
namespace SmpPhysicsLimits
{
	constexpr int kMaxDebugActors = 8;
	constexpr float kMinSimulationDistance = 100.0f;
	constexpr float kMaxSimulationDistance = 20000.0f;
	constexpr int kMinClaims = 1;
	constexpr int kMaxClaims = 256;
	constexpr float kMinScale = 0.0f;
	constexpr float kMaxScale = 10.0f;
	constexpr float kMaxHapticStrength = 2.0f;
	constexpr float kMaxWindStrength = 100.0f;
}

/** @brief An engine node transform as the solver sees it. The engine's scale is dropped: a Skyrim actor is not scaled. */
[[nodiscard]] inline SmpPhysics::Transform ToSolverTransform(const RE::NiTransform& a_transform) noexcept
{
	return { SmpPhysics::FromRotationMatrix(a_transform.rotate.entry),
		{ a_transform.translate.x, a_transform.translate.y, a_transform.translate.z } };
}

/**
 * @brief Simulates hair and cloth meshes that hdtSMP64 hands over, on the GPU.
 *
 * The feature stays inert until hdtSMP64's plugin interface is linked and the user enables it: it takes
 * over only the meshes whose SMP XML describes a bone-pendulum rig it can simulate, and asks hdtSMP64 to
 * re-run claiming as soon as the settings stop covering them, so those meshes fall back to SMP.
 * @note The type carries the Feature suffix because the core module it drives owns the SmpPhysics namespace.
 */
struct SmpPhysicsFeature final : Feature
{
	static constexpr const char* kClaimLimitReason = "the claim limit is reached";

	struct Settings
	{
		bool Enabled = true;  ///< On by default: installing this plugin is the opt-in.
		bool ClaimHeadParts = true;
		bool ClaimArmor = true;
		bool CollisionEnabled = true;        ///< Rigs whose file declares collision shapes are only claimed while this is on.
		float SimulationDistance = 2000.0f;  ///< Game units; claims farther from the camera are not stepped.
		int MaxClaims = SmpPhysicsLimits::kMaxClaims;
		bool CullOffscreen = false;                             ///< Stops simulating a claim that has stayed outside the view for a while, unless it is close to the camera; it restarts from rest when it comes back into view.
		int MaxSimulatedClaims = SmpPhysicsLimits::kMaxClaims;  ///< Test switch, not saved: most claims stepped per frame, nearest to the camera first; the rest are drawn from the engine's pose.
		float GravityScale = 1.0f;
		bool RigidContacts = true;  ///< Pushes rigid-solver bodies out of the collision proxies after every substep.
		float WindStrength = 6.0f;  ///< Scales the weather wind on every claim (hair and cloth): 300 units/s per unit at full sky wind, 0 switches it off. Not hdtSMP64's scale.
		float StiffnessScale = 1.0f;
		float DampingScale = 1.0f;
		bool GpuSkinning = true;         ///< Draws GPU-solved hair from the solver's own pose instead of the staged readback.
		bool BodyContacts = true;        ///< Hair and cloth are pushed by other bodies, hands and held items that come near, and a cape or cloak by loose havok objects too; hdtSMP64 ignores loose objects.
		bool WorldFloor = true;          ///< The ground under a character, sampled from the havok world, stops its hair and capes; hdtSMP64 does not look at the world.
		bool WorldGeometry = false;      ///< Hair and cloth bones collide with the fixed walls and furniture around a character; cloth triangles do not.
		bool DrapeCloth = true;          ///< Turns a cape or cloak authored to hang over armor in toward the body when a claim is built; hdtSMP64 keeps the authored rest.
		int SkipDeadActors = 0;          ///< SmpPhysics::RuleMode: whether a dead non-player actor's meshes stop simulating; the default follows hdtSMP64's skipDeadActors.
		int HideInvisibleHair = 0;       ///< SmpPhysics::RuleMode: whether an invisible actor's hair stops simulating; the default follows hdtSMP64's hideSMPHairWhenInvisible.
		bool ClothCollision = true;      ///< Hair collides with the cloth, such as a cape, that other rigs simulate on the same actor; hdtSMP64 does not.
		int ClothMode = 1;               ///< SmpPhysics::ClothMode: whether vertex cloth runs on the meshes a physics file opts in to; 0 off, 1 opt-in, 2 every mesh of a cloak-slot claim that a simulated and a fixed bone both move.
		bool ShowGrabDebug = false;      ///< Developer mode: draw the strands hands hold, those in reach, and the hair hands push.
		bool ShowClothDebug = false;     ///< Developer mode: draw each vertex-cloth mesh's solver edges and a tick at every pinned particle.
		bool ShowSkeletonDebug = false;  ///< Developer mode: draw the skeletons of nearby actors and the player's hands.
		bool ShowJointDebug = false;     ///< Developer mode: draw each simulated bone from its parent, and flag those stretched or squeezed from rest length.
		int DebugMaxActors = 2;          ///< Most actors the debug overlays draw, nearest to the camera first.
		bool ShowColliderDebug = false;  ///< Developer mode: outline the head, body and armor proxies and other bodies' capsules that hair collides with.
		bool GrabStrands = true;         ///< Closing a VR hand on hair or cloth holds it to the hand; in flat Skyrim holding Activate on it holds it to the view.
		float HapticStrength = 1.0f;     ///< Scales the controller vibration of a hand that takes, pulls or strokes hair, cloth or a banner, whose strengths are read from HIGGS; 0 switches it off.
		bool BatchSkinPalette = true;    ///< Builds every skinned mesh's matrices once per frame after the solver step, instead of one dispatch per draw.
		bool FlushAfterSubmit = false;   ///< Sends the solver's commands to the GPU as soon as they are recorded; otherwise the driver holds them until the game flushes, which left the GPU idle for several milliseconds.
		bool TriangleContacts = true;    ///< Collides a cloth's triangles with the body proxy's vertices as hdtSMP64 does, instead of the cloth's vertices with the proxy's faces; read when a claim is built.
	};

	Settings settings;

	virtual inline std::string GetShortName() override { return "SmpPhysics"; }

	/** @brief Registers the hdtSMP64 startup listener, the only work this feature does before it is enabled. */
	virtual void OnPluginMessage(const SKSE::MessagingInterface::Message* a_message) override;
	virtual void DataLoaded() override;
	/** @brief Drops the compiled skinning and debug line shaders only, leaving the solver running, so edited shader files take effect. */
	void ReloadVisualShaders();
	/** @brief Drops the solver's compute shaders so edited files compile on the next step; claims keep their state. */
	void ReloadSolverShaders();
	/** @brief Fails the GPU solver on purpose so every claim goes back to hdtSMP64, for testing the fallback. */
	void SimulateGpuFailure();
	virtual void RegisterUxActions() override;
	/** @brief Draws the debug overlay's lines into the deferred G-buffer. */
	virtual void OnDeferredGeometryEnd() override;
	/** @brief Rebinds a claimed mesh's skinning matrices to the GPU solver's pose, on the render thread. */
	virtual void OnBoneMatricesUploaded(RE::NiSkinInstance* a_skin) override;
	virtual void LoadSettings(json& a_json) override;
	virtual void SaveSettings(json& a_json) override;

	/** @brief One row of the settings UI's claim table: a claimed physics file, or one switched off for testing. */
	struct ClaimRow
	{
		RE::FormID actorFormID{};
		std::string file;
		int boneCount{};
		bool gpu{};
		bool enabled{};
		std::uint64_t token{};  ///< The live claim's token, zero for a row switched off; makes the row's widget ID unique.
		const char* state{};    ///< Why a live claim is drawn from the engine's pose this frame, or null while it is simulated.
	};

	/** @brief Asks hdtSMP64 to re-run claiming for every loaded actor, so a newly enabled feature picks meshes up. */
	void ReevaluateAllActors();
	/** @brief Puts every setting back to its default and asks hdtSMP64 to offer every actor's meshes again; the saved file is not touched. */
	void ResetSettings();
	/** @brief Asks hdtSMP64 to re-run claiming for the player alone. */
	void ReevaluatePlayer();
	/** @brief Asks hdtSMP64 to re-run claiming for the actors this feature currently holds. */
	void ReevaluateClaimedActors();
	/**
	 * @brief Switches the simulation of one actor's physics file on or off, so a claim can be compared with hdtSMP64 driving the same hair.
	 * @details Off, the file is declined for that actor and hdtSMP64 is asked to offer the actor's meshes again, so it simulates the file itself.
	 * @param a_file The physics file as the claim lists it, compared without regard to case.
	 */
	void SetClaimEnabled(RE::FormID a_actorFormID, const std::string& a_file, bool a_enabled);

	/** @brief How far a saved rule reaches. */
	enum class OverrideScope
	{
		BaseForm,    ///< The file for characters made from the same base form.
		PhysicsFile  ///< The file for every character.
	};
	/**
	 * @brief Saves a rule that keeps one actor's physics file with hdtSMP64, and applies it to the actors that match it now.
	 * @return false when the rule cannot be saved: no file, a duplicate, or a base form scope for an actor made in this session, which has no stable name.
	 */
	bool AddOverride(RE::FormID a_actorFormID, const std::string& a_file, OverrideScope a_scope);
	/** @brief Drops a saved rule and asks hdtSMP64 to offer the meshes it had kept back again. */
	bool RemoveOverride(std::size_t a_index);
	/** @return Each saved rule as a line of text, in the order RemoveOverride counts them. */
	[[nodiscard]] std::vector<std::string> GetOverrideLines() const;
	/** @return Whether a base form rule can name this actor, which an actor made in this session cannot. */
	[[nodiscard]] bool CanRememberBaseForm(RE::FormID a_actorFormID) const;
	void LoadOverrides(const json& a_json);
	void SaveOverrides(json& a_json) const;

	/** @brief What the settings page shows beside the controls. */
	struct UiStatus
	{
		bool linked{};
		std::string linkStatus;
		std::size_t claimCount{};
		double stepMilliseconds{};
	};
	[[nodiscard]] UiStatus GetUiStatus() const;
	/** @brief Sets the test crowd's hair colour from the game thread, or puts back the natural colours when a_color is empty. */
	void ApplyCrowdHairColor(std::string a_color);
	/** @brief The hair-tinted shaders and their colours now on the actor a_formID names, or on each crowd character when it is 0; see CrowdWigs::TintReport. Game thread. */
	[[nodiscard]] json CrowdWigTints(RE::FormID a_formID) const;
	/** @brief Sets the hair target's hair colour (an empty name puts its own back) on the game thread; a worn wig takes it. */
	void ApplyTargetHairColor(std::string a_color);
	/** @brief The live claims and the files switched off for testing, one row each, for the Claims page. */
	[[nodiscard]] std::vector<ClaimRow> GetClaimRows() const;
	/** @brief Offers, takes and declines by mesh kind, and the decline reasons ranked by the (actor, file) pairs they hold back. */
	[[nodiscard]] json ClaimTallyJson() const;
	void ResetClaimTally();
	/** @brief Adds (a_off) or removes a debugging switch that stops a piece colliding with a surface or the body proxies; an empty piece and target clear them all. */
	void SetCollisionOverride(const std::string& a_piece, const std::string& a_target, bool a_off);
	/** @brief Adds or removes a geometry name from the vertex-cloth overrides, so the next frame rebuilds cloth for it. */
	void SetClothShape(const std::string& a_shape, bool a_enabled);
	/** @brief Draws vertex cloth from its simulated particles when a_enabled, otherwise from the bone cloth, keeping the simulation running either way. */
	void SetClothDraw(bool a_enabled);
	/** @brief Applies the ClothMode setting to the vertex cloth claims; a changed mode rebuilds them. */
	void ApplyClothSettings();
	/** @brief Drops every vertex-cloth shape override, so only the XML's cloth entries run. */
	void ClearClothShapes();
	/** @brief The vertex-cloth mode, overrides and every instance's status, for the devbench clothStatus query. */
	[[nodiscard]] json ClothStatusJson();
	/** @brief Up to the first few declined physics files, each as "file: reason". */
	[[nodiscard]] std::vector<std::string> GetDeclinedLines() const;
	/** @brief Each physics file with a problem, as text to paste to its author. */
	[[nodiscard]] std::vector<std::pair<std::string, std::string>> GetRepairReports() const;
	/** @brief Text to send an item's mod author: its name, plugin, physics files and what is wrong with each; empty when the scan found no files. Game thread only. */
	[[nodiscard]] std::string ItemReportText(RE::FormID a_armor);
	/** @brief The text for hovering an item: its plugin, author and form, then ItemStatsText or, before a scan, how to get it. Game thread only. */
	[[nodiscard]] std::string ItemTipText(RE::FormID a_form);
	/** @brief A few short lines for hovering an item: each physics file's health and size, and how many bones its claims kept. Empty before a scan. Game thread only. */
	[[nodiscard]] std::string ItemStatsText(RE::FormID a_armor);
	/** @brief The hover lines for the physics files in a_files, as ItemStatsText gives for an item; empty before a scan. */
	[[nodiscard]] std::string FilesStatsText(const std::vector<std::string>& a_files);
	/** @brief Puts the wig at a_index of CrowdWigs::WigForms() on the crowd and, while it is included, the player; runs on the game thread. */
	void WearWig(int a_index);
	/** @brief Takes the wig off the crowd and, while it is included, the player; runs on the game thread. */
	void TakeOffCrowdWigs();
	/** @brief The hair target as the UI shows it; a_ranking asks for the wigs to be ranked against its hair, which nothing else does. */
	[[nodiscard]] SmpPhysics::HairTargetView HairTargetState(bool a_ranking = false) const { return hairTarget.View(a_ranking); }
	/** @brief A number that changes whenever a physics file's health may have, so the lists recompute theirs only then. */
	[[nodiscard]] std::uint32_t HealthRevision() const noexcept { return healthChanges.load(std::memory_order_relaxed) + repairLog.Revision(); }
	/** @brief Pins a_source as the hair target; false when it has no character. */
	bool PinHairTarget(SmpPhysics::HairTargetSource a_source) { return hairTarget.Pin(a_source); }
	/** @brief Pins one character as the hair target, 0 for the player. */
	void PinHairTargetActor(std::uint32_t a_formID) { hairTarget.PinActor(a_formID); }
	/** @brief Lets the console selection set the hair target again. */
	void UnpinHairTarget() { hairTarget.Unpin(); }
	/** @brief Puts the entry a_index of the lists of a_item (CrowdWigs::WigForms(), TestCrowd::ArmorForms(), CloakForms()) on the target alone; runs on the game thread. */
	void WearOnTarget(SmpPhysics::TargetItem a_item, int a_index);
	/** @brief Takes a_item off the target and puts back what it wore; for a wig, shows its own hair; runs on the game thread. */
	void RestoreTarget(SmpPhysics::TargetItem a_item);
	/** @brief The entry of CrowdHairParts::Parts() given last, or -1 for none. */
	[[nodiscard]] int HairPartIndex() const noexcept { return crowdHairParts.WornIndex(); }
	/** @brief The entry of CrowdWigs::WigForms() worn last, or -1 for none. */
	[[nodiscard]] int WornWigIndex() const noexcept { return crowdWigs.WornIndex(); }
	/** @brief The rigid solver's island size summary, for the devbench islandSizes query. */
	[[nodiscard]] json IslandSizesJson() const;
	/** @brief The scan's armors and cloaks with their worst health, for the devbench physicsHealth query. Game thread only. */
	[[nodiscard]] json PhysicsHealthJson();
	/** @brief The worst health among each item's physics files, parsing any not yet read; None for an item with no files. Game thread only. */
	[[nodiscard]] std::vector<SmpPhysics::Health> ItemHealths(const std::vector<std::vector<std::string>>& a_itemFiles);
	/** @brief Each item's physics bones, summed over its files as written; 0 for an item with none. */
	[[nodiscard]] std::vector<int> ItemBoneCounts(const std::vector<std::vector<std::string>>& a_itemFiles);

	/** @brief Link state, live claims and declined physics files, for the devbench status query. */
	[[nodiscard]] json BuildStatusJson() const;
	/** @brief Per claim of the "actorFormID" arg (all claims when absent): each bone's solver pose in its kinematic root's frame, its reach limit and whether it is past it. */
	[[nodiscard]] json SolverBonesJson(const json& a_args) const;
	/** @brief The last frame's GPU collision-surface pass measured against the CPU reference, for the surfaceCheck query. */
	[[nodiscard]] json SurfaceCheckJson() const;
	/** @brief Reports, in the "reference" node frame, the pose of every actor node whose name starts with the "prefix" arg, whoever simulates it. */
	[[nodiscard]] static json SampleBonesJson(const json& a_args);
	/** @brief Queues shelter-style rays from an actor's head for the next frame, since Havok queries belong on the game thread. */
	json QueueWindProbe(const json& a_args);
	/** @brief The last windProbe's hits, or a pending marker until the game thread has run it. */
	[[nodiscard]] json WindProbeResult() const;
	/** @brief Runs a queued windProbe; called from StepClaims on the game thread. */
	void RunWindProbe();
	/** @brief Queues a gather of the fixed world's triangles around an actor, since Havok reads belong on the game thread. */
	json QueueWorldPool(const json& a_args);
	/** @brief The last worldPool gather, or a pending marker until the game thread has run it. */
	[[nodiscard]] json WorldPoolResult() const;
	/** @brief Runs a queued worldPool gather; called from StepClaims on the game thread. */
	void RunWorldPoolGather();
	/** @brief Gives the solver hdtSMP64's fixed step, substep cap, iteration count and erp, read from its configuration files. */
	void ApplyHdtSolverConfig();
	[[nodiscard]] static json SkinProbeJson(const json& a_args);
	/** @brief Compares the skinning matrices bound for a claimed mesh against the engine's own, bone by bone. Args: actorFormID, mesh. Asks for a fresh capture each call, so the first answer is empty. */
	[[nodiscard]] json SkinPaletteCheckJson(const json& a_args) const;
	/** @brief Measures how well the engine's matrices for the bones the solver does not simulate match ones rebuilt from the world poses recorded at the solver step, which a batched palette would have to use. Args: actorFormID, mesh, arm (true starts a measurement, false reads it). */
	[[nodiscard]] json KinematicCheckJson(const json& a_args) const;
	/** @brief Reports, on demand, the collision proxies this feature built for an actor and how deep its hair mesh sinks into a target mesh. Args: actorFormID, optionally with hairMesh and targetMesh together. */
	[[nodiscard]] json CollisionAuditJson(const json& a_args) const;
	/** @brief Lists a claim's posed collision-surface vertices in world space, as flat x, y, z values. Args: actorFormID, optionally surface (default Colision). */
	[[nodiscard]] json SurfacePointsJson(const json& a_args) const;
	/** @brief Lists, per rig bone whose name matches, the bone's world position and its contact spheres' world centres and radii. Args: actorFormID, optionally bones (a substring of the bone name, default empty for all). */
	[[nodiscard]] json SpherePointsJson(const json& a_args) const;
	/** @brief Moves a test character so a strand of its hair lies in the cast HIGGS makes from a player hand's palm, for grab tests with injected controllers. */
	void PlaceCrowdHairAtHand(const json& a_args);
	/** @brief Arms a per-frame capture of the solver's poses, taken right after the claims are stepped. Args: actorFormID, prefix, frames. */
	void StartBoneRecording(const json& a_args);
	/** @brief The frames captured so far by StartBoneRecording. */
	[[nodiscard]] json RecordedBonesJson() const;

private:
	/** @brief Takes a mesh over from hdtSMP64, or declines so that hdtSMP64 keeps simulating it. */
	class MeshOwner final : public hdt::IMeshOwner
	{
	public:
		explicit MeshOwner(SmpPhysicsFeature& a_feature) noexcept :
			feature(a_feature) {}

		hdt::IMeshClaim* claim(const hdt::IMeshClaimContext& a_context) override;

	private:
		SmpPhysicsFeature& feature;
	};

	/** @brief One accepted claim, which hdtSMP64 releases exactly once; it frees itself there. */
	class ClaimHandle final : public hdt::IMeshClaim
	{
	public:
		ClaimHandle(SmpPhysicsFeature& a_feature, std::uint64_t a_token) noexcept :
			feature(a_feature), token(a_token) {}

		void release() override;

	private:
		SmpPhysicsFeature& feature;
		std::uint64_t token;
	};

	/** @brief Latches whether hdtSMP64 has the game paused. */
	class FrameListener final : public hdt::IFrameListener
	{
	public:
		explicit FrameListener(SmpPhysicsFeature& a_feature) noexcept :
			feature(a_feature) {}

		RE::BSEventNotifyControl ProcessEvent(const hdt::PluginFrameEvent* a_event, RE::BSTEventSource<hdt::PluginFrameEvent>*) override;

	private:
		SmpPhysicsFeature& feature;
	};

	/** @brief Stops claiming meshes once the game is quitting, before hdtSMP64 releases the claims. */
	class ShutdownListener final : public hdt::IShutdownListener
	{
	public:
		explicit ShutdownListener(SmpPhysicsFeature& a_feature) noexcept :
			feature(a_feature) {}

		RE::BSEventNotifyControl ProcessEvent(const hdt::PluginShutdownEvent*, RE::BSTEventSource<hdt::PluginShutdownEvent>*) override;

	private:
		SmpPhysicsFeature& feature;
	};

	/** @brief Steps the claims once hdtSMP64 has joined its simulation and written its own bone transforms. */
	class FrameSyncListener final : public hdt::IFrameSyncListener
	{
	public:
		explicit FrameSyncListener(SmpPhysicsFeature& a_feature) noexcept :
			feature(a_feature) {}

		RE::BSEventNotifyControl ProcessEvent(const hdt::PluginFrameSyncEvent*, RE::BSTEventSource<hdt::PluginFrameSyncEvent>*) override;

	private:
		SmpPhysicsFeature& feature;
	};

	/** @brief Tells the hair target which character the crosshair is on. */
	class CrosshairListener final : public RE::BSTEventSink<SKSE::CrosshairRefEvent>
	{
	public:
		explicit CrosshairListener(SmpPhysicsFeature& a_feature) noexcept :
			feature(a_feature) {}

		RE::BSEventNotifyControl ProcessEvent(const SKSE::CrosshairRefEvent* a_event, RE::BSTEventSource<SKSE::CrosshairRefEvent>*) override;

	private:
		SmpPhysicsFeature& feature;
	};

	/** @brief Wakes the body scan of an actor whose equipment or 3D has just changed. */
	class BodyChangeListener final : public RE::BSTEventSink<RE::TESEquipEvent>, public RE::BSTEventSink<RE::TESObjectLoadedEvent>
	{
	public:
		explicit BodyChangeListener(SmpPhysicsFeature& a_feature) noexcept :
			feature(a_feature) {}

		RE::BSEventNotifyControl ProcessEvent(const RE::TESEquipEvent* a_event, RE::BSTEventSource<RE::TESEquipEvent>*) override;
		RE::BSEventNotifyControl ProcessEvent(const RE::TESObjectLoadedEvent* a_event, RE::BSTEventSource<RE::TESObjectLoadedEvent>*) override;

	private:
		SmpPhysicsFeature& feature;
	};

	/** @brief The collision proxies built for one claim, and how many of them had to fall back on a default. */
	struct ClaimCollision
	{
		/** @brief How one collider was measured, so the audit can tell a fitted proxy from one left at its default. */
		struct ColliderFit
		{
			int vertexCount{};  ///< skinned body vertices the measurement used
			bool fitted{};      ///< false when the collider kept a default radius
		};

		std::vector<std::vector<SmpPhysics::BoneSphere>> spheres;  ///< one list per rig bone
		std::vector<std::uint32_t> boneSurfaceMask;                ///< per rig bone, the first 32 surfaces its spheres may touch; empty when every bone may touch every surface
		SmpPhysics::ClothTriangleSet clothTriangles;               ///< the triangles of the rig's cloth shapes, which collide with its per-vertex surfaces; empty unless TriangleContacts is on
		std::size_t layerExempted{};                               ///< bone and surface pairs left out because the bone's spheres were authored behind that surface
		std::vector<SmpPhysics::Collider> colliders;
		std::vector<ColliderFit> colliderFits;               ///< one per collider, in the same order as colliders
		std::vector<SmpPhysics::SkinnedSurface> surfaces;    ///< the rig's own collision meshes, posed by the drivers
		std::vector<SmpPhysics::RigShape> bodyShapes;        ///< set when the rig has no hair shape: its triangle shapes, for other rigs on the actor
		std::vector<RE::NiPointer<RE::NiAVObject>> drivers;  ///< the nodes the colliders are expressed in
		std::vector<std::string> hairMeshNames;              ///< the meshes the rig's own shapes name, which are never body
		std::uint64_t bodySignature{};                       ///< hashes the worn meshes the colliders were measured from
		std::string modelName;                               ///< the claimed model's root, which the actor has once the meshes are attached
		bool noCollisionGeometry{};                          ///< the rig's meshes gave no collision geometry, so it may run without collision
		int sphereCount{};
		int exemptSpheres{};  ///< of sphereCount, the ones that start inside a collider
		int fitted{};
		int defaulted{};
		int retargetedJoints{};
		float retargetMaxAngle{};
		float retargetMaxBoneMove{};
		float retargetSagMaxMove{};                  ///< how far gravity was predicted to carry a bone from its rest, see RestRetarget.h
		std::vector<SmpPhysics::Transform> sagPose;  ///< where the rest is predicted to settle under gravity, per rig bone
	};

	/** @brief One mesh this feature simulates, with the state rebuilt every frame from its scene-graph nodes. */
	struct Claim
	{
		std::uint64_t token{};
		RE::FormID actorFormID{};  ///< Zero when hdtSMP64 handed over a mesh with no actor.
		std::string physicsFile;
		std::shared_ptr<const SmpPhysics::ParseResult> parsed;
		std::vector<RE::NiPointer<RE::NiAVObject>> nodes;             ///< One per rig bone, owned past the claim call.
		std::vector<RE::NiPointer<RE::NiSkinInstance>> skins;         ///< The skin instances of the claimed model that use at least one rig bone.
		std::vector<RE::NiPointer<RE::NiAVObject>> cardGeometries;    ///< The geometry of each entry of skins, in the same order.
		std::uint64_t skinsWriters{};                                 ///< nodeWriterSerial when the skins were bound.
		std::uint64_t skinsSiblings{};                                ///< SiblingSignature when the skins were bound; a change rebinds them.
		bool skinsBound{};                                            ///< Whether those skin instances were handed to the GPU skinning pass.
		std::vector<std::pair<int, int>> driverAnchor;                ///< Per collision driver, its own dynamic bone and the kinematic bone its joint chain ends at; -1 when the driver is not a dynamic bone of this claim.
		std::vector<SmpPhysics::Transform> kinematicInput;            ///< Rebuilt in place each frame; dynamic entries stay the identity.
		std::vector<SmpPhysics::Transform> previousKinematic;         ///< Last frame's kinematic entries, to detect a teleport.
		std::vector<SmpPhysics::Transform> restPose;                  ///< What Initialize adopted, so the GPU solver can be given the same rest pose.
		std::vector<int> treeKinematicParent;                         ///< Per bone, the kinematic bone the bone's tree hangs from.
		std::vector<RE::NiPointer<RE::NiAVObject>> collisionDrivers;  ///< One per collider driverIndex; rebuilt only at claim time.
		std::vector<SmpPhysics::Collider> colliders;                  ///< The proxies the solver was given, for the audit query.
		std::vector<ClaimCollision::ColliderFit> colliderFits;        ///< How each of them measured, in the same order.
		std::vector<SmpPhysics::SkinnedSurface> surfaces;             ///< The rig's own collision meshes, which boneDriver indexes into collisionDrivers.
		std::vector<std::string> hairMeshNames;                       ///< The meshes the rig's own shapes name, which are never body.
		std::uint64_t bodySignature{};                                ///< Hashes the worn meshes the proxies were measured from.
		double refitCheckElapsed{};                                   ///< Seconds since the worn meshes were last hashed.
		std::string modelName;                                        ///< The claimed model's root; empty when the claim has none.
		bool bodySignatureSettled{};                                  ///< bodySignature was taken with the model attached, so a different scan is a change.
		int settleChecks{};                                           ///< Scans that found the model not attached yet.
		std::vector<SmpPhysics::Transform> driverWorld;               ///< This frame's world transform of each driver.
		SmpPhysics::GpuRig::CollisionData gpuCollision;               ///< The same proxies packed for the compute shader.
		std::vector<std::vector<SmpPhysics::BoneSphere>> spheres;     ///< The collision spheres of each rig bone, in the bone's frame.
		SmpPhysics::SolverParams solverParams;                        ///< The sanitized scales and substep policy the GPU solver was registered with.
		bool collisionActive{};
		int retargetedJoints{};
		float retargetMaxAngle{};
		float retargetMaxBoneMove{};
		float retargetSagMaxMove{};                  ///< How far gravity was predicted to carry a bone from its rest.
		std::vector<SmpPhysics::Transform> sagPose;  ///< Where the rest was predicted to settle under gravity, so poseCheck can compare the solver with it.

		/** @brief The sampled ground under the claim, and the driver of the plane that follows it. */
		SmpPhysics::FloorState floor;
		int floorDriver{ -1 };
		/** @brief For a cape, the heights its ground plane stands for. */
		std::unique_ptr<SmpPhysics::GroundGrid> ground;
		std::uint64_t groundRays{};  ///< Rays cast for it so far.
		SmpPhysics::SeatBack seatBack;
		/** @brief The driver the claim's own ground plane had, used while no floor is sampled, or -1 when sampling added the plane. */
		int floorFallbackDriver{ -1 };
		/** @brief What each reserved proxy held last frame, so one that stays keeps the driver that moved with it. */
		std::array<SmpPhysics::ExternalSlot, SmpPhysics::kExternalColliderSlots> externalSlots{};
		/** @brief This frame's drivers with no earlier pose: slots a proxy is new to, and a floor that moved. */
		std::vector<std::uint32_t> freshDrivers;
		int externalDriver{ -1 };                                        ///< The world-frame entry of collisionDrivers, or -1 for a claim with no reserved proxies; each proxy's own driver follows it.
		std::vector<RE::FormID> externalOwners;                          ///< The actor each proxy of externalColliders belongs to.
		SmpPhysics::Vec3 externalCentre{};                               ///< Where this frame's proxies were gathered around.
		int externalCount{};                                             ///< Proxies in use this frame.
		std::vector<SmpPhysics::Collider> externalColliders;             ///< This frame's world-space proxies for other bodies.
		std::vector<SmpPhysics::Grab> grabs;                             ///< The points hands hold this frame, by rig bone, with where each hand wants them.
		std::vector<SmpPhysics::ClothHand> hands;                        ///< The hands that hold this claim this frame.
		int grabSides{ 0 };                                              ///< Bit 0 when the left hand holds a strand of this claim, bit 1 the right.
		int releasedSides{ 0 };                                          ///< Bit 0 when the left hand let go of this claim's hair and still touches it, bit 1 the right; that hand pushes nothing until it is clear.
		std::array<std::uint32_t, 2> releasedFrames{};                   ///< Per hand: frames since it let go, so a hand that never clears the hair is pushed in again.
		std::vector<SmpPhysics::GpuRig::ColliderPacked> externalPacked;  ///< The same, padded to the reserved slots for the compute shader.
		bool gpuRegistered{};
		bool gpuRegistrationFailed{};  ///< A rig the GPU backend cannot pack stays at the engine's pose for good.
		bool gpuRegistrationRetry{};   ///< The last attempt was refused because another mod held the renderer lock, so it is not a failure.
		bool gpuResetRequested{};
		bool clothRestart{};              ///< Set whenever the claim starts over, until its cloth is told.
		float lastCameraDistance{};       ///< Distance from the camera to the claim's first kinematic bone at the last check.
		bool headPart{};                  ///< Offered as a head part, which hdtSMP64 deactivates under a hair-slot item.
		bool cloth{};                     ///< Worn in a cloak-type slot, so the hair of the same actor collides with its mesh; see IsClothClaim.
		bool vertexCloth{};               ///< Its collision was built for vertex cloth; see IsVertexClothClaim.
		bool awaitsWornPlace{};           ///< Claimed before the game put it in a biped slot, so whether it is a cloak is not known yet; see TurnedOutToBeCloth.
		bool hideUnderWig{};              ///< hdtSMP64's disableSMPHairWhenWigEquipped when this was claimed.
		bool firstPersonOff{};            ///< hdtSMP64's disable1stPersonViewPhysics when this was claimed.
		std::optional<bool> shown;        ///< What ShowsStrands said when the view last aimed near it.
		bool inactive{};                  ///< hdtSMP64 would not simulate it this frame, so neither is it.
		SmpPhysics::Settling settling;    ///< For a cape whose dead wearer hdtSMP64 would not simulate.
		bool culledByBudget{};            ///< Beyond the nearest MaxSimulatedClaims claims this frame, so it is drawn from the engine's pose.
		bool culledOffscreen{};           ///< Out of view for kOffscreenCullFrames frames and beyond the near range, so it is drawn from the engine's pose.
		std::uint32_t offscreenFrames{};  ///< Consecutive frames outside the view.

		SmpPhysics::ActorStateRules stateRules{};  ///< hdtSMP64's skipDeadActors and hideSMPHairWhenInvisible when this was claimed.
		/** @brief What a hand feels on it: hair for a head part or an item worn in a hair slot, cloth for the rest. */
		SmpPhysics::HapticMaterial feel{};
		/** @return Whether the claim is skipped this frame for being over budget or out of view. */
		[[nodiscard]] bool culled() const noexcept { return culledByBudget || culledOffscreen; }
		std::uint32_t missingActorFrames{};       ///< Consecutive frames the claim's actor form did not exist.
		std::uint64_t steppedFrames{};            ///< Frames this claim was stepped.
		std::uint64_t skippedByDistanceFrames{};  ///< Frames skipped because the claim was beyond SimulationDistance.
		std::uint64_t skippedNotReadyFrames{};    ///< Frames skipped because the actor or its nodes were not loaded.
		bool gpuHasPrevious{};                    ///< Whether the GPU has been handed a kinematic input to interpolate from.
		/** @brief Where a bone is this frame: a kinematic bone's animated pose, or a simulated bone's solver pose carried by its tree's current root. */
		[[nodiscard]] SmpPhysics::Transform BoneWorld(std::size_t a_bone) const;
		/** @brief BoneWorld's position of every bone, empty where the bone has no node. */
		[[nodiscard]] std::vector<std::optional<SmpPhysics::Vec3>> BonePositions() const;
		std::uint64_t gpuAppliedFrame{};                  ///< The solver frame the held pose was computed in.
		std::vector<SmpPhysics::Transform> gpuLastBones;  ///< The last pose the GPU returned, held while the next readback is not ready.
		std::vector<float> boneReach;                     ///< Per rig bone, how far from its kinematic root a strand can place it, for diagnostics only; see GpuRig::BuildBoneReach.
		int firstKinematicBone{ -1 };
		int boneCount{};
		int dynamicBoneCount{};
		int sphereCount{};
		int exemptSphereCount{};  ///< of sphereCount, the ones that start inside a collider and ignore it
		int colliderCount{};
		int additionalJointCount{};  ///< Joints SMP applies that a single pivot per bone cannot.
		double stepMicroseconds{};
		SmpPhysics::Vec3 wind{};                                  ///< World wind velocity at the claim's head this frame, Skyrim units per second.
		std::vector<float> windAreas;                             ///< Per rig bone, the mesh surface it drives, or zero where none is measured.
		bool windMeasured{};                                      ///< Whether windAreas has been measured.
		float windFactor{ 1.0f };                                 ///< The actor's smoothed wind exposure.
		float windTarget{ 1.0f };                                 ///< What the last shelter tests said it should be: the world's share times the wearer's.
		float windWorldExposure{ 1.0f };                          ///< The world ray's share of it.
		float windHitDistance{ -1.0f };                           ///< How far upwind the world ray found something, or -1 for a clear ray.
		RE::FormID windHitReference{};                            ///< The reference that owns what it hit, or 0.
		std::array<float, 3> windRayHits{ -1.0f, -1.0f, -1.0f };  ///< Per WindShelter::kRays, how far that ray travelled, or negative when clear.
		float windSelfExposure{ 1.0f };                           ///< The wearer's own head, body and armour's share of it.
		float windProbeTimer{};                                   ///< Seconds until the next shelter test.
	};

	/** @brief Whether the feature is on and has room for the mesh; a refusal other than being off is recorded as a decline. */
	[[nodiscard]] bool PassesClaimGate(const hdt::IMeshClaimContext& a_context, const std::string& a_path);
	/** @brief The bone the game animates for a_node, which hdtSMP64 may have cloned for an armor; see SmpPhysics::AnimatedBone. */
	[[nodiscard]] static RE::NiAVObject* AnimatedBone(RE::NiAVObject* a_node, RE::NiAVObject* a_skeleton);
	/** @brief Finds the node of every rig bone, the one the claim's meshes are skinned to before the skeleton's, and checks the scene graph matches the rig's joints; a failure is recorded as a decline. */
	[[nodiscard]] bool ResolveRigNodes(const hdt::IMeshClaimContext& a_context, RE::NiNode* a_skeleton, const SmpPhysics::SmpRig& a_rig,
		const std::string& a_path, std::vector<RE::NiPointer<RE::NiAVObject>>& a_nodes);
	/** @brief ReadRestPose for a mesh being claimed: a failure is recorded as a decline, which locks stateMutex. */
	[[nodiscard]] bool ResolveRestPose(const SmpPhysics::SmpRig& a_rig, const std::vector<RE::NiPointer<RE::NiAVObject>>& a_nodes,
		const std::string& a_path, std::vector<SmpPhysics::Transform>& a_restPose, std::size_t& a_dynamicCount, float& a_bodyScale);
	/** @brief Rebuilds every bone's rest pose, dynamic bones from their local transforms, and reports the node scale of the first dynamic bone; false when one does not resolve. */
	[[nodiscard]] static bool ReadRestPose(const SmpPhysics::SmpRig& a_rig, const std::vector<RE::NiPointer<RE::NiAVObject>>& a_nodes,
		std::vector<SmpPhysics::Transform>& a_restPose, std::size_t& a_dynamicCount, float& a_bodyScale);
	/** @brief Copies the wig and first-person rules hdtSMP64 is configured with onto the claim. */
	void ReadViewRules(Claim& a_claim);
	/** @brief Hands a claim its collision proxies, reserving the slots other bodies fill each frame. */
	void InstallClaimCollision(Claim& a_claim, ClaimCollision& a_collision);
	/** @brief Gives the claim a ground plane on a driver of its own when the world floor is on. */
	void InstallClaimFloor(Claim& a_claim, ClaimCollision& a_collision) const;
	[[nodiscard]] bool ClaimMesh(const hdt::IMeshClaimContext& a_context, std::uint64_t a_token);
	/** @brief One entry per claim of the actor: sphere probes, the deepest penetrating spheres and the colliders. */
	[[nodiscard]] json DescribeAuditClaims(RE::FormID a_formID) const;
	struct CollisionBuildState;
	[[nodiscard]] bool ResolveCollisionInputs(CollisionBuildState& s, std::string& a_reason) const;
	[[nodiscard]] bool BuildHairSpheres(CollisionBuildState& s, std::string& a_reason) const;
	void BuildBodyProxies(CollisionBuildState& s) const;
	void BuildRigSurfaces(CollisionBuildState& s) const;
	void BuildArmorSurfaces(CollisionBuildState& s) const;
	/** @brief Adds a two-sided surface for each cloth mesh another rig simulates on the actor, which hair collides with whatever its tags say. */
	void BuildClothSurfaces(CollisionBuildState& s) const;
	enum class WornPlace
	{
		Nowhere,   ///< In no biped slot, as while the game is still attaching it.
		Cloth,     ///< In a slot that is neither the body's nor one the hair surfaces skip.
		Elsewhere  ///< Only in other slots.
	};
	/** @brief The kind of biped slot the actor wears a_mesh, or a node above it, in. */
	[[nodiscard]] static WornPlace FindWornPlace(const RE::Actor* a_actor, const RE::NiAVObject* a_mesh);
	/** @brief What wornPlaceGuard knows a claim by. */
	[[nodiscard]] static std::uint32_t WornPlaceKey(const Claim& a_claim);
	/** @brief Whether a claim made before its mesh was in a biped slot is now worn as a cloak, so it must be claimed again; true once. Called with stateMutex held. */
	[[nodiscard]] bool TurnedOutToBeCloth(Claim& a_claim);
	/** @brief Whether a claimed mesh is worn as a cloak or cape: armor in a slot that is neither the body's nor one the hair surfaces skip. */
	[[nodiscard]] static bool IsClothClaim(const hdt::IMeshClaimContext& a_context);
	/** @brief Whether a claimed mesh is hair: a head part, or armor worn in a hair slot. */
	[[nodiscard]] static bool IsHairClaim(const hdt::IMeshClaimContext& a_context);
	/** @brief Whether a cloak's claim runs vertex cloth, which alone also collides with the sheathed weapons, the head and all of the worn armor. */
	[[nodiscard]] bool IsVertexClothClaim(const hdt::IMeshClaimContext& a_context, const SmpPhysics::SmpRig& a_rig) const;
	/** @brief Remembers the meshes a cloth claim simulates, which outlive the claim so a reload builds hair with them. Called with stateMutex held. */
	void RegisterClothMeshes(RE::FormID a_actorFormID, const std::vector<RE::NiPointer<RE::NiAVObject>>& a_geometries);
	/** @brief Folds the actor's remembered cloth mesh names into a body signature. Called with stateMutex held. */
	[[nodiscard]] std::uint64_t HashClothMeshes(RE::FormID a_actorFormID, std::uint64_t a_signature) const;
	/** @brief Turns a cape or cloak's rest pose in toward the body, see DrapeRestOntoSupports; a_restPose is replaced when any joint turned. */
	void DrapeRest(CollisionBuildState& s, std::vector<SmpPhysics::Transform>& a_restPose) const;
	/** @brief Tallies the fits and marks the spheres authored inside a collider, once every proxy and surface is in. */
	void FinishCollision(CollisionBuildState& s) const;
	[[nodiscard]] bool BuildClaimCollision(const hdt::IMeshClaimContext& a_context, const SmpPhysics::SmpRig& a_rig,
		const std::vector<RE::NiPointer<RE::NiAVObject>>& a_boneNodes, std::vector<SmpPhysics::Transform>& a_restPose, ClaimCollision& a_collision, std::string& a_reason) const;
	/**
	 * @brief Whether a_claim's proxies no longer cover the meshes its actor is wearing.
	 * @details hdtSMP64 re-runs claiming for the mesh that was re-attached, not for this feature's other claims,
	 *          so an armour swap leaves the proxies measured against the old cuirass until the actor is reloaded.
	 * @return true once per change of the worn set, and never for a claim with no proxies or no actor.
	 * @note Called with stateMutex held, and it must not call into hdtSMP64.
	 */
	[[nodiscard]] bool WornMeshesChanged(Claim& a_claim, float a_frameDelta);
	/** @brief Every proxy a_claim holds, with what drives it and how it was measured. Called with stateMutex held. */
	[[nodiscard]] static json DescribeClaimColliders(const Claim& a_claim);
	void ReleaseMesh(std::uint64_t a_token);
	/** @brief Marks the claims that stay out of view and those beyond the nearest MaxSimulatedClaims as culled for this frame, measured from the camera the frame is rendered with; call before the claims are stepped. */
	void ApplyCulling();
	/** @brief A test capsule standing in for another body, hung below a claim's first kinematic bone; see the probeBodyContact command. */
	struct BodyContactProbe
	{
		bool active{};
		RE::FormID actorFormID{};
		SmpPhysics::Vec3 offset{};  ///< From the first kinematic bone to the capsule's top end.
		static constexpr float kDefaultLength = 40.0f;
		static constexpr float kDefaultRadius = 6.0f;
		static constexpr float kMaxExtent = 200.0f;  ///< Longest length, radius or offset a command may ask for.
		float length{ kDefaultLength };              ///< How far the capsule reaches straight down from there.
		float radius{ kDefaultRadius };
	};
	BodyContactProbe bodyContactProbe;

	/** @brief One strand a closed hand holds: the claim and bone, and the held point in the bone's frame and in the hand's. */
	struct HeldPin
	{
		std::uint64_t token{};
		int bone{ -1 };
		SmpPhysics::Vec3 local{};   ///< The held point in the bone's own frame.
		SmpPhysics::Vec3 anchor{};  ///< The held point in the hand's own frame.
		SmpPhysics::Vec3 target{};  ///< Where the hand wants the point.
	};
	std::array<float, 2> grabOverreachSeconds{};    ///< Per hand: how long it has been farther from a held strand's root than the strand is long. Guarded by stateMutex.
	std::array<float, 2> grabOverstretchSeconds{};  ///< Per hand: how long its held strands have been too far from it. Guarded by stateMutex.
	std::array<bool, 2> higgsHandDisabled{};        ///< Whether this feature has told HIGGS not to pick things up with a hand, left then right. Guarded by stateMutex.
	/** @brief Lets go of every held strand and gives HIGGS its hands back. Called with stateMutex held. */
	void ReleaseGrabState();
	/** @brief Empties one hand. It pushes nothing it held until it is clear of it, or hair would rest on the fingers that let it go. Called with stateMutex held. */
	void LetGo(std::size_t a_side);
	std::array<std::vector<HeldPin>, 2> heldPins;  ///< Left, then right; empty while the hand holds nothing. Guarded by stateMutex.
	/** @brief A strand hdtSMP64 simulates that a hand holds through its grip service; the held point is the bone's origin when it was caught. */
	struct HdtHold
	{
		std::uint64_t system{};
		std::uint32_t generation{};
		std::uint32_t bone{};
		hdt::StrandKind kind{};
		std::uint32_t handle{};           ///< 0 until hdtSMP64 accepts the hold.
		SmpPhysics::Vec3 anchor{};        ///< The held point in the hand's own frame.
		SmpPhysics::Vec3 target{};        ///< Where the hand wants the point, set by UpdateStrandGrabs and sent by RunHdtGrip.
		SmpPhysics::HeldStrand strand{};  ///< As hdtSMP64 last listed it.
		float tension{};                  ///< Distance of the held point from its target, as hdtSMP64 last reported it.
		bool refused{};                   ///< hdtSMP64 refused the hold or let go of it.
	};
	hdt::IGripService* gripService{};                           ///< hdtSMP64's grip service, or null when its build has none; used on the main thread only.
	std::array<std::vector<hdt::StrandSegment>, 2> hdtStrands;  ///< Left, then right: the hdtSMP64 strands near each palm, queried by RunHdtGrip. Guarded by stateMutex.
	std::array<std::vector<HdtHold>, 2> heldHdt;                ///< Left, then right. Guarded by stateMutex.
	std::array<SmpPhysics::ClothHold, 2> heldCloth;             ///< Left, then right: what a hand took last if that was cloth between strands, with a share for each of its pins and then its holds. Guarded by stateMutex.
	std::vector<std::uint32_t> hdtHandlesToEnd;                 ///< Holds UpdateStrandGrabs let go of, which RunHdtGrip ends outside stateMutex. Guarded by stateMutex.
	/** @brief Lets go of a hand's hdtSMP64 holds. Called with stateMutex held. */
	void EndHdtHolds(std::size_t a_side);
	/** @brief Sets where a hand wants each thing it holds, and returns how far that is from it. Called with stateMutex held. */
	SmpPhysics::HoldStrain AimHolds(std::size_t a_side, const SmpPhysics::Transform& a_hand, float a_frameSeconds);
	/** @brief Makes a hand hold a_picks and a_cloth, which may be null, of the a_candidates StrandsNearHand gave. Called with stateMutex held. */
	void TakeStrands(std::size_t a_side, const SmpPhysics::Transform& a_hand, std::span<const SmpPhysics::GrabCandidate> a_candidates, std::size_t a_ownCount, std::span<const SmpPhysics::GrabPick> a_picks, const SmpPhysics::ClothPick* a_cloth);
	/** @brief Pulls what a hand holds to it, or drops it when it can no longer follow, and tells each claim. Called with stateMutex held. */
	SmpPhysics::HoldStrain PullHolds(std::size_t a_side, const SmpPhysics::Transform& a_hand, float a_frameSeconds);
	/** @brief Finds what the view is on, and takes hold of it when the Activate key asks to. Called with stateMutex held. */
	SmpPhysics::ActivateGate::Target AimView(const ViewLine& a_view, SmpPhysics::PalmTarget a_before);
	/** @brief Whether a mesh the game draws follows a simulated bone of the claim; hair under a wig and collision-only bodies show none. */
	[[nodiscard]] static bool ShowsStrands(const Claim& a_claim);
	/** @brief UpdateStrandGrabs for flat Skyrim. */
	void UpdateViewGrab(float a_frameSeconds);
	/** @brief Names what a hand holds: the physics file of a claimed strand, the kind of one hdtSMP64 simulates. Called with stateMutex held. */
	[[nodiscard]] std::string DescribeHeld(std::size_t a_side) const;
	/** @brief Sends the holds to hdtSMP64 and reads the strands near each hand. Never holds stateMutex across a hdtSMP64 call, which may wait for its simulation lock, the lock claim() runs under. */
	void RunHdtGrip();
	/** @brief What a hand does this frame, as far as its vibration depends on it. */
	struct HandMotion
	{
		SmpPhysics::HandLine line;  ///< Where it is.
		float tension{};            ///< How far what it holds is from it, in game units.
		float overreach{};          ///< How far it is past the length of what it holds.
		bool slipped{};             ///< What it held was pulled out of it this frame.
		bool open{};                ///< It is open and holds nothing, so it can stroke.
	};
	/** @brief What a hand feels, kept from frame to frame. */
	struct HandFeel
	{
		SmpPhysics::HiggsHaptics higgs;  ///< HIGGS's strengths, read again each time the hand takes hold of something or comes to a surface.
		SmpPhysics::BrushStroke stroke;
		SmpPhysics::PullTicks pull;
		float pullShare{};                                  ///< How hard it pulled last frame; see HandPull::share.
		std::optional<SmpPhysics::HapticMaterial> held;     ///< The firmest of what it holds.
		std::optional<SmpPhysics::HapticMaterial> touched;  ///< What it lies on; none in the air and for a hand that cannot stroke.
		float touchDistance{};                              ///< See StrandTouch::distance.
		std::optional<SmpPhysics::Vec3> middle;             ///< Its middle, in world space.
		std::vector<SmpPhysics::GrabCandidate> strands;     ///< The strands near it, to tell how far the one it touches moves.
		SmpPhysics::HapticEvent last;                       ///< The vibration it was last given.
	};
	/** @brief How many vibrations of each kind were started since the game started; a hum counts once a centimetre. */
	struct HapticCounts
	{
		std::uint32_t grabs{};
		std::uint32_t pulls{};
		std::uint32_t slips{};
		std::uint32_t releases{};
		std::uint32_t touches{};
		std::uint32_t brushes{};
	};
	std::array<HandFeel, 2> handFeel;  ///< Left, then right. Guarded by stateMutex.
	HapticCounts hapticCounts;         ///< Guarded by stateMutex.
	float viewGrabDistance{};          ///< In flat Skyrim, how far along the view what it holds was taken. Guarded by stateMutex.
	/** @brief Whether the hands do anything with strands: hold them, or feel them. */
	[[nodiscard]] bool UsesHands() const;
	/** @brief Whether flat Skyrim holds strands with the view and the Activate key. Its state is kept as the right hand's. */
	[[nodiscard]] bool GrabsByView() const;
	/** @brief The strands near a hand: first those of the claims, a_ownCount of them, then hdtSMP64's in the order of hdtStrands. Called with stateMutex held. */
	[[nodiscard]] std::vector<SmpPhysics::GrabCandidate> StrandsNearHand(std::size_t a_side, const SmpPhysics::Vec3& a_middle, float a_reach, std::size_t& a_ownCount) const;
	/** @brief Vibrates a controller for what its hand does with a_strands, those near it. Called with stateMutex held. */
	void FeelHand(std::size_t a_side, const HandMotion& a_motion, std::vector<SmpPhysics::GrabCandidate>&& a_strands, float a_frameSeconds);
	/** @brief The part of FeelHand for a hand that takes hold, pulls and lets go. */
	void FeelHeld(std::size_t a_side, const SmpPhysics::HandPull& a_pull, bool a_slipped);
	/** @brief The part of FeelHand for an open hand on hair or cloth. */
	void FeelStroke(std::size_t a_side, const HandMotion& a_motion, const SmpPhysics::Vec3& a_move, std::span<const SmpPhysics::GrabCandidate> a_strandsBefore, float a_frameSeconds);
	void Vibrate(std::size_t a_side, SmpPhysics::HapticEvent a_event);
	/** @brief What the grip detection saw for one hand last frame, for the status query, the menu and the log. */
	struct GripDiagnostic
	{
		bool handNodes{};                 ///< The player's hand skeleton nodes were found.
		bool closed{};                    ///< The hand's grip button is down.
		std::size_t inReach{};            ///< Strands within reach of the palm to fingertip line.
		float nearest{ -1.0f };           ///< Distance to the nearest of them, or to the cloth, or -1 for none.
		bool cloth{};                     ///< No strand is within reach, but the cloth between strands is.
		SmpPhysics::PalmTarget target{};  ///< What the palm is pointed at: hair, another body part or nothing.
		bool dropped{};                   ///< The strands were let go because they could no longer follow the hand, and stay let go until the grip opens.
		std::size_t pins{};               ///< Strands the hand holds.
		float tension{};                  ///< How far what it holds is from it.
		std::string held;                 ///< What those strands belong to, as DescribeHeld names it.
	};
	struct GripReport
	{
		bool higgs{};  ///< The HIGGS interface was found, so a held object can be told apart from a grip on hair.
		unsigned int higgsBuild{};
		SmpPhysics::HiggsCast cast;           ///< The palm cast its settings gave.
		std::array<GripDiagnostic, 2> hands;  ///< Left, then right.
	};
	GripReport gripReport;  ///< Guarded by stateMutex.
	[[nodiscard]] json GripReportJson() const;
	/** @brief A bone of a strand a hand is about to take or holds, for colouring its joints in the overlay. */
	struct DebugGrabBone
	{
		std::uint64_t token{};
		int bone{ -1 };
		bool held{};
	};
	std::vector<DebugGrabBone> debugGrabBones;                 ///< Rebuilt every frame by UpdateStrandGrabs. Guarded by stateMutex.
	std::vector<SmpPhysics::DebugSegment> debugReachSegments;  ///< The strands within reach of a hand this frame. Guarded by stateMutex.
	/** @brief Collects the lines the grab debug overlay draws from this frame's grabs, reach and hand contacts. Called with stateMutex held. */
	void UpdateGrabDebug();
	/** @brief Appends the skeletons of the actors near the camera, and the player's hand skeletons. */
	static void AppendSkeletonLines(std::vector<SmpPhysics::DebugSegment>& a_out, int a_maxActors);
	/** @brief Draws the meshes hdtSMP64 simulates. Called with stateMutex held. */
	void AppendDeclinedLines(std::vector<SmpPhysics::DebugSegment>& a_out);
	/** @brief Appends each of a claim's joints as a line from its parent bone to the bone, orange where its length is off its rest length. */
	static void AppendJointLines(const Claim& a_claim, std::vector<SmpPhysics::DebugSegment>& a_out, const std::vector<DebugGrabBone>& a_grabBones);
	/** @brief Appends the edges of a claim's collision meshes (worn armor, head) that lie within reach of its hair. */
	static void AppendSurfaceEdgesNearHair(const Claim& a_claim, std::vector<SmpPhysics::DebugSegment>& a_out);
	/** @brief Appends outlines of the proxies a claim's hair collides with; a_drawnExternal keeps a capsule shared by several claims from drawing twice, and a_detailed adds the collision mesh edges and sphere rings. */
	static void AppendColliderOutlines(const Claim& a_claim, std::vector<SmpPhysics::DebugSegment>& a_out,
		std::vector<std::pair<SmpPhysics::Vec3, SmpPhysics::Vec3>>& a_drawnExternal, bool a_detailed, const std::vector<std::uint32_t>& a_shownActors);

	/** @brief Starts, keeps and ends the grabs for this frame and tells each claim what its hand holds. Called with stateMutex held. */
	void UpdateStrandGrabs(float a_frameDelta);
	[[nodiscard]] json HeldStrandsJson() const;
	/** @brief Per claim, how far the simulated hair is from where the animation alone would put it, for checking that the overlays and the grab see the solver's pose. */
	[[nodiscard]] json PoseCheckJson(const json& a_args) const;

	/** @brief A strand held without a hand, for checking the pin from devbench; see the holdStrand command. */
	struct StrandProbe
	{
		bool active{};
		std::uint64_t token{};
		std::vector<SmpPhysics::Grab> grabs;
		SmpPhysics::ClothHand hand{ .id = 2 };  ///< Starts where the strand was and moves to its target, so it can take cloth on the way.
	};
	StrandProbe strandProbe;  ///< Guarded by stateMutex.
	void SetStrandProbe(const json& a_args);
	/** @brief Picks the nearby body capsules a claim's hair collides with this frame and writes them into the claim. Called with stateMutex held. */
	void UpdateExternalColliders(Claim& a_claim);
	/** @brief Samples the ground under a_claim when due and places its floor driver. */
	void UpdateFloor(Claim& a_claim, float a_frameDelta);
	/** @brief Measures the heights under a cape and returns its ground at a point, or nothing while no ray met any. */
	[[nodiscard]] std::optional<SmpPhysics::Transform> UpdateGround(Claim& a_claim, const SmpPhysics::Vec3& a_point, float a_frameDelta);
	/** @brief Places a stand-in capsule beside an actor so the hand contact path can be checked without a hand. Args: enabled, actorFormID, length, radius, offset. */
	void SetBodyContactProbe(const json& a_args);
	/** @brief Sends a claim back to the pose the engine animates and has the next GPU frame restart it from rest. */
	void RestartClaim(Claim& a_claim);
	/** @brief Whether the claim's actor and kinematic nodes are loaded well enough to step it. */
	[[nodiscard]] bool ClaimReady(Claim& a_claim, const RE::Actor* a_actor);
	/** @brief Applies the wig and first-person rules to a claim; true while it is inactive. */
	[[nodiscard]] bool UpdateClaimInactive(Claim& a_claim, const RE::Actor* a_actor);
	[[nodiscard]] bool ClaimInRange(Claim& a_claim, const RE::NiPoint3& a_cameraPosition, bool a_haveCameraPosition);
	/** @brief Lets a cape settle over its dead wearer; true while it has stopped and only follows the body. */
	[[nodiscard]] bool ClaimSettled(Claim& a_claim, const RE::Actor* a_actor, float a_frameDelta);
	/** @brief Reads the animated bones of a claim from its nodes. */
	void ReadKinematicInput(Claim& a_claim);
	void GatherSolverInput(Claim& a_claim);
	[[nodiscard]] bool RootTeleported(const Claim& a_claim) const;
	void SubmitGpuFrame(Claim& a_claim, float a_frameDelta, std::vector<SmpPhysics::GpuSolver::FrameClaim>& a_submissions);
	/** @brief Writes the last pose the GPU returned into the claim's simulated nodes. */
	void WriteBackPose(Claim& a_claim);
	bool StepClaim(Claim& a_claim, const RE::NiPoint3& a_cameraPosition, bool a_haveCameraPosition, float a_frameDelta,
		const SmpPhysics::GpuSolver::ClaimResult* a_gpuResult, std::vector<SmpPhysics::GpuSolver::FrameClaim>& a_submissions);
	/** @brief Registers a_claim with the GPU solver at its rest pose. */
	[[nodiscard]] bool RegisterClaimForGpu(Claim& a_claim);
	/** @brief Maps a_claim's skin instances onto its solver slots and registers them with the skinning pass. */
	void BindClaimSkins(Claim& a_claim);
	/** @brief Identifies the set of the actor's other claims the GPU solver holds, so a change in it is noticed. */
	[[nodiscard]] std::uint64_t SiblingSignature(const Claim& a_claim) const;
	/** @brief Folds this frame's node writes into nodeWriter. Called with stateMutex held. */
	void NoteNodeWriters();
	void StepClaims();
	/** @brief Advances the flutter clock and samples the Wind feature's field at each claim's head, outdoors only. */
	void UpdateWind(float a_frameDelta);
	/** @brief Eases a_claim's exposure toward what a ray from its head against the wind says. */
	void UpdateClaimWindExposure(Claim& a_claim, float a_frameDelta);
	/** @brief Measures the mesh surface each of a_claim's bones drives, for the wind drag. */
	void MeasureWindAreas(Claim& a_claim);
	void RecordBoneFrame();
	struct PatchProbeState;
	/** @brief Starts measuring, once per frame, how far an actor's worn skin shape lies in front of its cloth shape around the hips. */
	json StartPatchProbe(const json& a_args);
	void SamplePatchProbe();
	[[nodiscard]] json PatchProbeRowsJson() const;
	/** @brief Adds the angles of the recording's claim's simulated joints, in the frames the solver limits them in, to a recorded frame. */
	void RecordJointFrame(json& a_frame);
	/** @brief Reuses a cached parse for a_path, or reads and parses the file once. */
	[[nodiscard]] std::shared_ptr<const SmpPhysics::ParseResult> GetParsedRig(const std::string& a_path);
	/** @brief Counts the offer ClaimMesh just answered, with the reason RecordDecline noted if it was declined. */
	void TallyClaim(const hdt::IMeshClaimContext& a_context, bool a_accepted);
	/** @brief Records a declined physics file and logs it the first time that path and reason are seen. */
	void RecordDecline(const std::string& a_file, const std::string& a_reason);
	/** @brief Remembers a declined rig's triangle shapes for the actor, so its hair rigs collide with them; asks for the actor's hair to be offered again when one is new. */
	void RegisterBodyShapes(const hdt::IMeshClaimContext& a_context, const std::string& a_file, const std::vector<SmpPhysics::RigShape>& a_shapes);
	void ReevaluateActor(RE::Actor* a_actor);

	float windClock{};     ///< Flutter clock, seconds.
	float windCooldown{};  ///< Seconds until the outdoor check is repeated.
	bool windOutdoors{};   ///< Whether the player stands in an exterior worldspace.

	std::atomic<float> windClockPin{ -1.0f };  ///< Holds the flutter clock at this many seconds when not negative.

	std::atomic<bool> linked{ false };  ///< Read on the frame path, so it stays outside the mutex.
	std::atomic<bool> gamePaused{ false };

	SmpPhysics::GpuSolver gpuSolver;
	SmpPhysics::StepWatch stepWatch;
	mutable SmpPhysics::DebugLines debugLines;    ///< Has its own lock, because the render thread draws it while the frame sync thread fills it.
	mutable SmpPhysics::GpuSkinning gpuSkinning;  ///< Has its own lock, because the render thread reads it while the frame sync thread registers.

	struct WindProbeRequest
	{
		RE::FormID actor{};
		std::vector<float> elevations;                                    ///< Degrees above the horizontal; negative aims down.
		float azimuthDegrees{ std::numeric_limits<float>::quiet_NaN() };  ///< World heading of the rays, or NaN for toward the wind.
		float reach{ 3000.0f };
	};
	mutable std::mutex windProbeMutex;
	std::optional<WindProbeRequest> windProbeRequest;
	json windProbeResult = json::object();

	struct WorldPoolRequest
	{
		RE::FormID actor{};
		float radius{ 300.0f };
	};
	mutable std::mutex worldPoolMutex;
	std::optional<WorldPoolRequest> worldPoolRequest;
	json worldPoolResult = json::object();
	/** @brief Offers the solver the fixed world around the simulated characters, or nothing when that is switched off. */
	void RefreshWorldPool();
	SmpPhysics::WorldFeed worldFeed;              ///< Frame-sync thread only.
	json worldFeedReport;                         ///< Guarded by stateMutex.
	std::shared_ptr<PatchProbeState> patchProbe;  ///< Guarded by stateMutex.
	SmpPhysics::NodeWriters nodeWriter;           ///< Guarded by stateMutex.
	std::uint64_t claimSetSerial{};               ///< Raised when a claim is added, replaced or removed. Guarded by stateMutex.
	std::uint64_t simulatedNodesSerial{ ~0ull };  ///< claimSetSerial that simulatedNodes was built from.
	std::uint64_t nodeWriterSerial{};             ///< Raised when nodeWriter changes. Guarded by stateMutex.
	mutable std::mutex stateMutex;                ///< Guards everything below, and nothing is called into hdtSMP64 while it is held.
	std::string linkStatus;
	SmpPhysics::BodyScanWindows bodyScanWindows;  ///< The actors an equip or load event has just touched.
	SmpPhysics::RefitGuard refitGuard;            ///< Spaces out the soft reloads each actor asks for.
	SmpPhysics::RefitGuard wornPlaceGuard;        ///< The same for cloaks claimed before they were worn, by actor and physics file.
	hdt::PluginInterface* linkedInterface{};
	hdt::PluginInterface* seenInterface{};  ///< Keeps a repeated startup message from relinking or re-warning.
	hdt::PluginInterface::Version interfaceVersion{};
	std::unordered_map<std::uint64_t, Claim> claims;
	std::unordered_map<std::string, std::shared_ptr<const SmpPhysics::ParseResult>> parsedRigs;
	std::unordered_map<std::string, std::string> declinedFiles;
	std::unordered_map<std::string, SmpPhysics::ClaimTrim> claimTrims;  ///< By normalized file path: how many of its bones its claims kept. Guarded by stateMutex.
	SmpPhysics::ClaimTally claimTally;
	std::vector<SmpPhysics::CollisionOverride> collisionOverrides;          ///< Debugging switches applied to each claim as it is built, guarded by stateMutex.
	SmpPhysics::ClothClaims clothClaims;                                    ///< Vertex-cloth instances of the claims; guarded by stateMutex.
	std::vector<std::string> clothShapeOverrides;                           ///< Mesh names forced into vertex cloth; guarded by stateMutex.
	SmpPhysics::RepairLog repairLog;                                        ///< What was wrong in each physics file and what was done about it.
	bool claimsHandedBack{};                                                ///< Set once the claims were handed back to hdtSMP64 after Enabled went off, so a disable from any path releases them. Frame-sync thread only.
	std::map<std::pair<RE::FormID, std::string>, ClaimRow> disabledClaims;  ///< Actor and lower-case physics file pairs the user switched off, with the row the table keeps showing, guarded by stateMutex.
	SmpPhysics::ClaimOverrides keepRules;                                   ///< Saved rules that keep a physics file with hdtSMP64, guarded by stateMutex.
	std::set<RE::FormID> overrideBlockedActors;                             ///< Actors whose meshes a saved rule declined, so removing the rule can offer them again; guarded by stateMutex.
	/** @brief Asks hdtSMP64 to offer these actors' meshes again; a no-op while it is not linked. */
	void ReloadActors(const std::set<RE::FormID>& a_actorFormIDs);
	/** @brief A triangle shape from a rig that is not a hair rig, such as the body collision mesh, which hair rigs on the same actor collide with. */
	struct BodyShape
	{
		std::string file;
		SmpPhysics::RigShape shape;
	};
	std::unordered_map<RE::FormID, std::vector<BodyShape>> bodyShapes;
	std::unordered_map<RE::FormID, std::vector<std::string>> clothMeshNames;  ///< Per actor, the mesh names its cloth claims simulated, sorted; guarded by stateMutex.
	std::vector<RE::FormID> bodyShapeActors;                                  ///< actors whose hair must be offered again because a body shape appeared
	double totalStepMicroseconds{};
	std::uint32_t registrationsThisFrame{};                    ///< Claims registered with the GPU solver so far this frame, capped at kRegistrationsPerFrame.
	std::unordered_set<const RE::NiAVObject*> simulatedNodes;  ///< Every node a claim simulates; write-back leaves these to their own claim.

	struct BoneRecording
	{
		bool active{};
		RE::FormID actorFormID{};
		std::string prefix;
		int framesRemaining{};
		double elapsedSeconds{};
		bool world{};
		bool joints{};  ///< Also record each simulated joint's angles of the claim whose file contains jointFilter.
		std::string jointFilter;
		std::vector<std::pair<std::size_t, SmpPhysics::JointFrames>> jointFrames;  ///< Per recorded joint, its joint index in the claim's rig and its frames.
		std::uint64_t jointToken{};
		json jointInfo;
		std::vector<std::string> extraNodes;
		json names = json::array();
		json frames = json::array();
	};
	mutable std::mutex recordingMutex;
	BoneRecording recording;

	MeshOwner meshOwner{ *this };
	std::atomic<std::uint64_t> nextClaimToken{ 1 };           ///< Ids this plugin gives its claims.
	std::atomic<bool> playerCameraDriven{};                   ///< Whether hdtSMP64 simulates the player's body in body-local space, polled each frame so claim() need not ask.
	std::set<std::pair<RE::FormID, std::string>> handedBack;  ///< Actor and lower-case physics file pairs the GPU solver could not take, left to hdtSMP64 until the user has every actor re-evaluated, guarded by stateMutex.
	FrameListener frameListener{ *this };
	FrameSyncListener frameSyncListener{ *this };
	ShutdownListener shutdownListener{ *this };
	std::atomic<bool> shuttingDown{};  ///< Set when hdtSMP64 announces the game is quitting; claim() declines from then on.
	std::atomic<std::uint32_t> healthChanges{};
	CrosshairListener crosshairListener{ *this };
	BodyChangeListener bodyChangeListener{ *this };
	SmpPhysics::CrowdHairParts crowdHairParts;  ///< The hairstyles the test crowd and the target were given.
	SmpPhysics::CrowdWigs crowdWigs;            ///< What this feature adds to the test crowd.
	SmpPhysics::HairTarget hairTarget;
};
