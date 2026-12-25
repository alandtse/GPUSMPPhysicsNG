// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

#include "Utils/TestBench/CrowdRecipe.h"
#include "Utils/TestBench/GearSample.h"
#include "Utils/TestBench/TestCrowd.h"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace SmpPhysics
{
	/** @brief Which physics gear a sample or a sweep picks from. */
	struct GearChoice
	{
		std::size_t characters = 10;
		std::uint32_t seed = 1;
		std::array<bool, TestBench::kGearKinds> kinds{ true, true, true, true, true, true };  ///< By TestBench::GearKind.
		std::string match;                                                                    ///< Only gear whose name, plugin or physics file contains this, ignoring case.
		std::size_t limit = 0;                                                                ///< A sweep stops after this many pieces; 0 covers them all.
		bool animate = false;                                                                 ///< They play the crowd's idle, looped.
	};

	/**
	 * @brief Test crowds dressed in the installed physics gear: a wide sample, a saved recipe, or a sweep over every piece.
	 * @details The functions that start something queue it for the game thread, so they are safe from any thread, and Tick carries it on frame by frame.
	 */
	class CrowdGear final : public TestBench::CrowdHooks
	{
	public:
		/** @brief Spawns a crowd whose gear differs as much as possible; the same seed and mods give the same crowd. */
		void SpawnSample(GearChoice a_choice);
		/** @brief Puts every piece of physics gear on a character once, batch by batch, and records what became of it. */
		void StartSweep(GearChoice a_choice);
		/** @brief Stops what is running; a stopped sweep keeps its report. */
		void Stop();
		/** @brief Writes the crowd standing now to Crowds/<name>.json beside the plugin's settings. */
		void SaveRecipe(std::string a_name);
		/** @brief Replaces the crowd by a saved one, where it stood when the player is there, else ahead of the player. */
		void LoadRecipe(std::string a_name, bool a_aheadOfPlayer = false);
		/** @brief Gives one character, a test character or not, the gear, hair and hair colour of a_look on top of what it wears; restoring puts all of it back. */
		void DressActor(RE::FormID a_actor, TestBench::RecipeCharacter a_look);
		/** @brief The saved recipes, by name. Safe from any thread. */
		[[nodiscard]] static std::vector<std::string> RecipeNames();

		/** @brief What is running or what the last run did, in a sentence. Safe from any thread. */
		[[nodiscard]] std::string Status() const;
		[[nodiscard]] bool Busy() const;
		/** @brief The outcome of each piece of the last sample, recipe or sweep. Safe from any thread. */
		[[nodiscard]] json Report() const;
		/** @brief The crowd standing now as a recipe. Game thread only. */
		[[nodiscard]] TestBench::CrowdRecipe Capture(std::string a_name) const;

		/** @brief Carries on what is running, once per frame. Game thread only. */
		void Tick();
		void Forget() override;

	private:
		using Clock = std::chrono::steady_clock;
		enum class Job
		{
			None,
			Sample,
			Sweep,
			Recipe
		};
		enum class Step
		{
			Scan,     ///< Wait for the physics scan.
			Measure,  ///< Read the physics files, a few a frame.
			Clear,    ///< Wait for the last crowd to go.
			Settle    ///< Wait for the claims of the characters just placed.
		};
		/** @brief A piece on a placed character, to be judged. */
		struct Worn
		{
			std::string key;
			std::string name;
			std::string kind;
			std::vector<std::string> files;  ///< Normalized; empty for gear without physics.
			std::size_t character = 0;       ///< Its place in the recipe, until the actor is known.
			RE::FormID actor = 0;
			std::size_t variants = 1;
		};
		struct Outcome
		{
			std::string key;
			std::string name;
			std::string kind;
			std::string result;
			std::string detail;
			std::size_t variants = 1;
		};

		void Begin(Job a_job, GearChoice a_choice);
		void Finish(std::string a_status);
		void SetStatus(std::string a_text);
		void AddOutcome(Outcome a_outcome);
		void Survey();
		/** @return Whether every piece is measured. */
		bool MeasureSome();
		void PlanFirst();
		/** @return The next batch of the sweep, or the sample, as a recipe to place; none when nothing is left. */
		std::optional<TestBench::CrowdRecipe> NextBatch();
		void Place(const TestBench::CrowdRecipe& a_recipe, bool a_whereItStood);
		/** @return Whether the base's hairstyle or hair colour was changed. */
		bool GiveHair(RE::TESNPC& a_base, const TestBench::RecipeCharacter& a_character);
		void TakeHairBack();
		/** @return Whether everything worn is judged, or a_last forced it to be. */
		bool Judge(bool a_last);

		mutable std::mutex mutex;
		std::string status = "Nothing was started yet.";  ///< Guarded by mutex.
		std::vector<Outcome> outcomes;                    ///< Guarded by mutex.
		std::map<std::string, std::size_t> totals;        ///< Guarded by mutex.

		Job job = Job::None;  ///< This and all below: game thread only, but job is written under mutex.
		Step step = Step::Scan;
		GearChoice choice;
		std::vector<TestBench::GearPiece> pieces;
		std::size_t measured = 0;
		std::vector<TestBench::Wearer> wearers;
		std::map<std::uint64_t, std::pair<RE::TESRace*, bool>> bodies;  ///< Race and whether female, by Wearer::body.
		std::vector<std::size_t> left;                                  ///< Pieces still to place, in order.
		std::set<std::string> triedAgain;                               ///< Pieces of the sweep that went back to left because the claim limit was reached.
		std::size_t batches = 0;
		std::size_t judgedPieces = 0;
		TestBench::CrowdRecipe recipe;  ///< The recipe being loaded.
		bool aheadOfPlayer = false;
		std::map<RE::FormID, std::size_t> placedAs;  ///< Each placed actor's character in recipe.
		std::vector<Worn> worn;
		std::vector<RE::FormID> hairBases;  ///< Bases given a hairstyle or hair colour by the last placement.
		Clock::duration waited{};           ///< How long the last placement has stood while the game ran.
		Clock::time_point lastTick;
	};

	[[nodiscard]] CrowdGear& GetCrowdGear();

	/** @brief Registers the devbench commands and queries that drive CrowdGear, under the test crowd's owner. */
	void RegisterCrowdGearActions();
}
