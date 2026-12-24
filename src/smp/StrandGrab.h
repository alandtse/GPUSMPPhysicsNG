#pragma once

#include "GripHaptics.h"
#include "Math.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace SmpPhysics
{
	/** @brief How far, in game units, a hair bone may be from the hand's palm-to-fingertip line and still be caught. */
	inline constexpr float kGrabReach = 5.0f;
	/** @brief How far a strand may be from that line and still keep a grip press from drawing the weapon; wider than the reach so a hand closing on hair is covered. */
	inline constexpr float kWeaponGateReach = 14.0f;

	/** @brief Game units in a metre, which HIGGS's selection distances are given in. */
	inline constexpr float kUnitsPerMetre = 69.99125f;
	/** @brief Radius of the sphere HIGGS casts from the palm to pick what a hand will grab (its NearCastRadius default, 5 cm). */
	inline constexpr float kHiggsSelectRadius = 0.05f * kUnitsPerMetre;
	/** @brief How far HIGGS casts that sphere along the palm normal (its NearCastDistance default, 10 cm). */
	inline constexpr float kHiggsSelectDistance = 0.1f * kUnitsPerMetre;
	/** @brief The most taken from HIGGS's own settings for that sphere, so kHdtQueryRadius still covers it. */
	inline constexpr float kMaxHiggsSelectRadius = 0.15f * kUnitsPerMetre;
	inline constexpr float kMaxHiggsSelectDistance = 0.25f * kUnitsPerMetre;

	/** @brief The sphere HIGGS casts from a palm, in game units. */
	struct HiggsCast
	{
		float radius = kHiggsSelectRadius;
		float distance = kHiggsSelectDistance;
	};

	/** @brief The cast HIGGS's settings describe, in metres as it gives them; a missing or unusable one keeps its default. */
	[[nodiscard]] HiggsCast MakeHiggsCast(std::optional<double> a_radiusMetres, std::optional<double> a_distanceMetres) noexcept;

	/** @brief HIGGS's palm normal in hand space, mirrored in x for the left hand (its PalmVector default). */
	inline constexpr Vec3 kHiggsPalmVector{ -0.018f, -0.965f, 0.261f };
	/** @brief Where HIGGS's cast starts, in hand space and game units, mirrored in x for the left hand (its PalmPosition default). */
	inline constexpr Vec3 kHiggsPalmPosition{ 0.0f, -2.4f, 6.0f };
	/** @brief How much closer than a body part a strand may be reached, because hair rests on the surface of the head and body capsules, in game units. */
	inline constexpr float kHairOverBodyMargin = 4.0f;

	/**
	 * @brief Whether a segment lies within what HIGGS would pick from the palm, and how far out along the palm normal.
	 * @param a_palm Where HIGGS's cast starts.
	 * @param a_normal The palm normal, a unit vector.
	 * @param a_extraRadius Added to the cast radius, for a target that is itself thick, such as a body capsule.
	 * @param a_cast The size of HIGGS's cast.
	 * @return The distance from the palm, along the normal, to the nearest point of the segment to the cast axis; none when the segment is outside the cast.
	 */
	[[nodiscard]] std::optional<float> PalmCastHit(const Vec3& a_palm, const Vec3& a_normal, const Vec3& a_start, const Vec3& a_end, float a_extraRadius = 0.0f, const HiggsCast& a_cast = {}) noexcept;

	/** @brief What a palm is pointed at. */
	enum class PalmTarget
	{
		None,  ///< Nothing a grip would take.
		Hair,  ///< A strand, nearer than any body part: the grip is meant for it.
		Other  ///< A body part is as near or nearer, so the grip is left to HIGGS.
	};

	/**
	 * @brief Whether a palm is pointed at hair, something else or nothing.
	 * @param a_hairAlong PalmCastHit of the nearest strand, or none.
	 * @param a_otherAlong PalmCastHit of the nearest body part of another actor, or none.
	 */
	[[nodiscard]] PalmTarget DecidePalmTarget(std::optional<float> a_hairAlong, std::optional<float> a_otherAlong) noexcept;

	/** @brief What to tell HIGGS about one hand this frame. */
	enum class HiggsHandAction
	{
		None,
		Disable,  ///< Stop HIGGS picking things up with the hand, so it leaves the hair to this feature.
		Enable    ///< Give the hand back to HIGGS.
	};

	/**
	 * @brief Whether HIGGS should be kept from picking things up with a hand.
	 * @param a_onHair The hand holds a strand or has one within grab reach.
	 * @param a_holdingObject HIGGS already holds an object in the hand, which is left alone.
	 * @param a_disabled This feature has already disabled the hand.
	 */
	[[nodiscard]] HiggsHandAction DecideHiggsHand(bool a_onHair, bool a_holdingObject, bool a_disabled) noexcept;

	/** @brief How far a held point may be from where the hand wants it before the strand has slipped from the hand, in game units. */
	inline constexpr float kGrabDropDistance = 14.0f;
	/** @brief How long a held strand may stay beyond kGrabDropDistance before it is dropped, in seconds. */
	inline constexpr float kGrabDropSeconds = 0.15f;

	/**
	 * @brief Whether a held strand can no longer follow the hand and should be let go.
	 * @param a_tension The largest distance between a held point and where the hand wants it, in game units.
	 * @param a_seconds How long the strand has been beyond kGrabDropDistance; updated here, and reset while it is not.
	 */
	[[nodiscard]] bool ShouldDropGrab(float a_tension, float a_frameSeconds, float& a_seconds) noexcept;

	/** @brief How far out from the palm, along its normal, a closing hand's curl catches hair, in game units. */
	inline constexpr float kGrabCurlDepth = 3.5f;
	/** @brief How far along the open fingers hair is caught, in game units. */
	inline constexpr float kGrabFingerLength = 6.0f;
	/** @brief How far the finger line sits off the palm plane toward the inside of the fingers, in game units. */
	inline constexpr float kGrabFingerLift = 1.0f;
	/** @brief How far behind the palm plane hair still counts, in game units: the thickness of the fingers, so hair clipping through them is caught. */
	inline constexpr float kGrabFingerThickness = 1.0f;
	/** @brief The same for cloth between strands. More, because the drawn cloth can lie some units to either side of what is simulated; the back of the hand is at 3.85. */
	inline constexpr float kGrabClothThickness = 3.0f;
	/** @brief How far past the fingertips hair still counts, in game units. */
	inline constexpr float kGrabTipSlack = 1.0f;
	/** @brief How far back toward the wrist from the palm point hair still counts, in game units. */
	inline constexpr float kGrabWristSlack = 1.0f;

	/** @brief The region of a hand that catches hair: up to two segments, and with palmSideOnly the slab of space the palm side and fingers cover. */
	struct GrabHandShape
	{
		std::array<std::array<Vec3, 2>, 2> segments{};  ///< Segment start and end, in world space.
		std::size_t segmentCount = 0;
		Vec3 palm{};
		Vec3 normal{};              ///< Unit palm normal; the inside of the hand is the side it points to.
		Vec3 fingerDirection{};     ///< Unit vector along the open fingers.
		bool palmSideOnly = false;  ///< Only hair in front of the palm plane (less behindPalm) and between the wrist and the fingertips counts.
		float behindPalm = kGrabFingerThickness;
	};

	/**
	 * @brief The region the inside of a hand catches hair in: the curl between the palm and the closing fingers, and the fingers themselves.
	 * @details A hand slides its fingers between the hair and the head and closes, so hair along the fingers or already in the curl is taken.
	 *          Only the palm side collects hair: hair behind the hand, or beyond the fingertips, never counts, and hair that clips the fingers does.
	 * @param a_palm Where the palm is.
	 * @param a_normal Unit vector out of the palm.
	 * @param a_fingerDirection Unit vector along the open fingers.
	 * @param a_curlDepth How far out from the palm the curl reaches.
	 */
	[[nodiscard]] GrabHandShape MakeHandGrabShape(const Vec3& a_palm, const Vec3& a_normal, const Vec3& a_fingerDirection, float a_curlDepth = kGrabCurlDepth) noexcept;

	/** @brief How far past the strand's own length from its root the hand may reach before the strand can no longer follow, in game units. */
	inline constexpr float kGrabOverreachSlack = 6.0f;
	/**
	 * @brief How far the hand is past the length of the strand it holds; negative while the strand still reaches.
	 * @param a_restLength Rest length from the root to the held point; 0 for a bone with no root to measure from, such as a banner's, which is never overreached.
	 */
	[[nodiscard]] float HoldOverreach(const Vec3& a_hand, const Vec3& a_root, float a_restLength) noexcept;
	/** @brief How long a hand may stay past that before the strand is dropped, in seconds. */
	inline constexpr float kGrabOverreachSeconds = 0.1f;

	/**
	 * @brief Whether a strand pulled taut by a hand beyond its own length should be let go.
	 * @details A strand cannot stretch, so a hand farther from the strand's root than the strand is long only drags its joints past their limits.
	 * @param a_overreach The hand's distance from the strand's root minus the strand's length, in game units.
	 * @param a_seconds How long the hand has been beyond kGrabOverreachSlack; updated here, and reset while it is not.
	 */
	[[nodiscard]] bool ShouldDropOverreach(float a_overreach, float a_frameSeconds, float& a_seconds) noexcept;

	/** @brief Most strands one hand holds at once. */
	inline constexpr std::size_t kMaxGrabPinsPerHand = 6;

	/** @brief A stretch of hair a hand could catch: the part of a bone's strand between its origin and the next bone's. */
	struct GrabCandidate
	{
		std::uint64_t claim{};      ///< Token of the claim the bone belongs to.
		std::uint32_t group{};      ///< Stretches of one claim that share a group belong to one strand, so a hand holds only the nearest of them.
		int bone{ -1 };             ///< Rig bone within the claim.
		Vec3 start{};               ///< World position of the strand's start.
		Vec3 end{};                 ///< World position of its end.
		bool external{};            ///< The strand is simulated by hdtSMP64; claim then holds its system id, not a claim token.
		HapticMaterial material{};  ///< What a hand stroking it feels.
		Vec3 root{};                ///< World position of the point the strand hangs from.
		Vec3 origin{};              ///< World position of the bone itself: the start of a claim's stretch, and the end of one hdtSMP64 lists.
		bool worn{};                ///< It is the player's own hair or gear, which a hand does not feel.
	};

	/** @brief How far from the hand's palm hdtSMP64 is asked for strands, in game units, so that a hand on cloth is given the strands on both sides of it. */
	inline constexpr float kHdtQueryRadius = kWidestSheet;
	static_assert(kHdtQueryRadius >= kMaxHiggsSelectDistance * 0.5f + kMaxHiggsSelectRadius);

	/** @brief How hard a hand pulls a strand hdtSMP64 simulates, in 1/s^2; its default of 400 leaves the strand behind the hand. */
	inline constexpr float kHdtHoldStiffness = 3600.0f;
	/** @brief The most a hand pulls cloth hdtSMP64 simulates with, in game units/s^2; its default of 8000 lets no bone move faster than 67 units/s, and a hand does. */
	inline constexpr float kHdtClothPull = 32000.0f;
	/** @brief The most a hand pulls a strand hdtSMP64 simulates with, in game units/s^2; 0 for its default. */
	[[nodiscard]] constexpr float HdtPull(HapticMaterial a_material) noexcept { return a_material == HapticMaterial::Hair ? 0.0f : kHdtClothPull; }

	/** @brief What the hand catches: which candidate, and the point of its strand nearest the hand. */
	struct GrabPick
	{
		std::size_t index{};
		Vec3 point{};
		float distance{};
	};

	/**
	 * @brief The strands inside the grip: the nearest stretch of each strand within a_reach of the hand's shape, limited to the palm side when the shape says so.
	 * @details Nearest first, then by claim token and bone, so the result does not depend on the order candidates are listed. A strand is
	 *          a group of one claim; a hand closing on a lock of hair therefore catches each strand once, not each segment of it.
	 * @return At most a_maxCount picks; empty when nothing is in reach or a point is not finite.
	 */
	[[nodiscard]] std::vector<GrabPick> PickGrabCandidates(std::span<const GrabCandidate> a_candidates, const GrabHandShape& a_hand, float a_reach, std::size_t a_maxCount);

	/** @brief A strand that holds up a point of the cloth between strands. */
	struct ClothSupport
	{
		std::size_t index{};  ///< The candidate.
		Vec3 point{};         ///< Where it is held: anywhere on a claim's stretch, but only at the bone of one hdtSMP64 simulates.
		float weight{};       ///< Its share of the held point; all of them add up to 1.
	};

	/** @brief The cloth a hand catches between strands. */
	struct ClothPick
	{
		Vec3 point{};                        ///< The point of the cloth nearest to the hand.
		float distance{};                    ///< Of that from the hand's shape.
		std::vector<ClothSupport> supports;  ///< The weighted sum of their points is held: point, or near it where a strand is held only at its bones.
	};

	/**
	 * @brief The cloth between strands nearest to a closing hand, for a hand that has no strand itself within reach.
	 * @details The bones of a banner are up to 86 game units apart and the strands of a cape about 24, so most of their cloth is out of reach of any.
	 * @return Nothing when there is no clothing or banner within a_reach on the palm side of the hand.
	 */
	[[nodiscard]] std::optional<ClothPick> PickCloth(std::span<const GrabCandidate> a_candidates, const GrabHandShape& a_hand, float a_reach);

	/** @brief Where a held strand is now. */
	struct HeldStrand
	{
		Vec3 point{};        ///< The held point of it.
		Vec3 root{};         ///< What it hangs from.
		float restLength{};  ///< How long it is from there to the held point at rest, or 0 when that is not known; see HoldOverreach.
	};

	/** @brief Cloth a hand holds by a point between strands. */
	struct ClothHold
	{
		struct Share
		{
			float weight{};  ///< See ClothSupport.
			Vec3 offset{};   ///< Where the hand pulls the strand to, from the held point's place in the hand.
			Vec3 next{};     ///< What offset is on its way to.
		};
		Vec3 anchor{};              ///< The held point in the hand's own frame.
		std::vector<Share> shares;  ///< One for each support; empty when the hand took strands and no cloth.
	};

	/** @brief The hold of a hand that closes on some cloth where it hangs. */
	[[nodiscard]] ClothHold TakeCloth(const ClothPick& a_cloth, const Transform& a_hand);

	/** @brief How far a hand is from what it holds, and how far past its length; see ShouldDropGrab and ShouldDropOverreach. */
	struct HoldStrain
	{
		float tension{};
		float overreach{};
	};

	/** @brief How long each of the two steps takes that smooth the pulls on held cloth, in seconds. */
	inline constexpr float kClothEaseSeconds = 0.25f;

	/**
	 * @brief Sets where to pull each strand that holds up the held point of some cloth, so that the point comes to the hand and the cloth hangs from it.
	 * @details Each is pulled from where it is by its part of the way the point has to go, so the cloth is free to turn. The weighted sum of the pulls is
	 *          always the hand, so it does not matter to the point that the strands' places are some frames old. It does to how the strands swing against
	 *          each other: pulls that follow old places at once, or smoothed only once, make that grow.
	 * @param a_strands The strand of each share.
	 * @param a_hand Where the hand has the held point.
	 */
	HoldStrain PullCloth(ClothHold& a_hold, std::span<const HeldStrand> a_strands, const Vec3& a_hand, float a_frameSeconds) noexcept;

	/** @brief A hand as a thick line down its middle, in world space and game units. */
	struct HandLine
	{
		Vec3 wrist{};
		Vec3 tip{};      ///< At the fingertips.
		float radius{};  ///< Half its thickness.
	};
	/** @brief How far the fingertips of an open hand are from its bone, in game units. */
	inline constexpr float kHandLength = kHiggsPalmPosition.z + kGrabFingerLength;

	/** @brief What a hand touches: the nearest strand of it, and how far the skin of the hand is from the surface, less than 0 when the surface is in the hand. */
	struct StrandTouch
	{
		std::size_t index{};
		float distance{};
	};

	/**
	 * @brief The hair or cloth a hand lies on or in, if any.
	 * @details The bones of cloth are far apart, 24 game units across a cape and 50 across a banner, so the hand is measured to what is between
	 *          neighbouring strands as well as to the strands.
	 * @param a_touching What the hand touched a frame ago, which it has to move farther off to leave.
	 */
	[[nodiscard]] std::optional<StrandTouch> FindTouch(std::span<const GrabCandidate> a_candidates, const HandLine& a_hand, std::optional<HapticMaterial> a_touching);
}
