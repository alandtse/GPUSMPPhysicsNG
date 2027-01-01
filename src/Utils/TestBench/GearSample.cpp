#include "GearSample.h"

#include "Utils/MathUtils.h"

#include <algorithm>
#include <array>
#include <map>
#include <tuple>

namespace TestBench
{
	namespace
	{
		constexpr std::array<std::string_view, kGearKinds> kKindNames{ "hair", "wig", "cloak", "armor", "accessory", "bodyPart" };
		constexpr std::array<std::size_t, 5> kBoneBuckets{ 0, 8, 24, 64, 128 };

		std::uint64_t SeededHash(std::string_view a_text, std::uint32_t a_seed)
		{
			std::uint64_t hash = Util::Fnv1a64(a_text, Util::kFnv1a64Basis ^ (a_seed * 0x9e3779b97f4a7c15ull));
			hash = (hash ^ (hash >> 30)) * 0xbf58476d1ce4e5b9ull;
			hash = (hash ^ (hash >> 27)) * 0x94d049bb133111ebull;
			return hash ^ (hash >> 31);
		}

		std::string PluginOf(const std::string& a_key)
		{
			return a_key.substr(0, a_key.find('|'));
		}

		std::vector<std::string> TraitsOf(const GearPiece& a_piece)
		{
			std::vector<std::string> traits;
			for (const std::string& file : a_piece.files)
				traits.push_back("file:" + file);
			traits.push_back("kind:" + std::string(GearKindName(a_piece.kind)));
			traits.push_back("slots:" + std::to_string(a_piece.slots));
			traits.push_back("plugin:" + PluginOf(a_piece.key));
			traits.push_back("size:" + std::to_string(std::ranges::lower_bound(kBoneBuckets, a_piece.bones) - kBoneBuckets.begin()));
			std::string fit = "fit:";
			for (const std::uint64_t body : a_piece.bodies)
				fit += std::to_string(body) + ",";
			traits.push_back(std::move(fit));
			return traits;
		}
	}

	std::string_view GearKindName(GearKind a_kind)
	{
		return kKindNames[static_cast<std::size_t>(a_kind)];
	}

	std::vector<std::size_t> CoverOrder(std::span<const CoverItem> a_items, std::uint32_t a_seed, std::size_t a_limit)
	{
		struct Candidate
		{
			std::size_t index = 0;
			std::uint64_t hash = 0;
			std::vector<std::size_t> traits;
		};
		std::map<std::string, std::size_t> traitIds;
		for (const CoverItem& item : a_items) {
			for (const std::string& trait : item.traits)
				traitIds.try_emplace(trait, 0);
		}
		std::size_t next = 0;
		for (auto& [trait, id] : traitIds)
			id = next++;

		std::vector<Candidate> candidates;
		for (std::size_t index = 0; index < a_items.size(); ++index) {
			Candidate candidate{ index, SeededHash(a_items[index].key, a_seed), {} };
			for (const std::string& trait : a_items[index].traits)
				candidate.traits.push_back(traitIds[trait]);
			std::ranges::sort(candidate.traits);
			candidates.push_back(std::move(candidate));
		}
		std::ranges::sort(candidates, [&](const Candidate& a_left, const Candidate& a_right) {
			return std::tie(a_left.hash, a_items[a_left.index].key) < std::tie(a_right.hash, a_items[a_right.index].key);
		});

		std::vector<std::size_t> seen(traitIds.size(), 0);
		std::vector<std::size_t> order;
		while (order.size() < a_limit && !candidates.empty()) {
			std::size_t best = 0;
			double bestScore = -1.0;
			for (std::size_t index = 0; index < candidates.size(); ++index) {
				double score = 0.0;
				for (const std::size_t trait : candidates[index].traits)
					score += 1.0 / static_cast<double>(1 + seen[trait]);
				if (!candidates[index].traits.empty())
					score /= static_cast<double>(candidates[index].traits.size());
				if (score > bestScore) {
					bestScore = score;
					best = index;
				}
			}
			for (const std::size_t trait : candidates[best].traits)
				++seen[trait];
			order.push_back(candidates[best].index);
			candidates.erase(candidates.begin() + static_cast<std::ptrdiff_t>(best));
		}
		return order;
	}

	std::vector<std::size_t> SampleOrder(std::span<const GearPiece> a_pieces, std::uint32_t a_seed)
	{
		std::vector<CoverItem> items;
		items.reserve(a_pieces.size());
		for (const GearPiece& piece : a_pieces)
			items.push_back({ piece.key, TraitsOf(piece) });
		return CoverOrder(items, a_seed, items.size());
	}

	std::vector<GearPiece> MergeVariants(std::vector<GearPiece> a_pieces)
	{
		std::ranges::sort(a_pieces, {}, &GearPiece::key);
		std::map<std::tuple<GearKind, std::uint32_t, std::vector<std::string>, std::vector<std::uint64_t>>, std::size_t> kept;
		std::vector<GearPiece> merged;
		for (GearPiece& piece : a_pieces) {
			std::vector<std::string> files = piece.files;
			std::ranges::sort(files);
			const auto [found, added] = kept.try_emplace({ piece.kind, piece.slots, std::move(files), piece.bodies }, merged.size());
			if (added)
				merged.push_back(std::move(piece));
			else
				merged[found->second].variants += piece.variants;
		}
		return merged;
	}

	bool FitsAnyone(const GearPiece& a_piece, std::span<const Wearer> a_wearers)
	{
		return std::ranges::any_of(a_wearers, [&a_piece](const Wearer& a_wearer) { return std::ranges::binary_search(a_piece.bodies, a_wearer.body); });
	}

	CrowdPlan PlanCrowd(std::span<const GearPiece> a_pieces, std::span<const std::size_t> a_order, std::span<const Wearer> a_wearers, std::size_t a_maxCharacters, std::size_t a_maxPieces)
	{
		CrowdPlan plan;
		std::vector<std::uint32_t> taken;
		std::vector<bool> used(a_wearers.size(), false);
		for (const std::size_t index : a_order) {
			const GearPiece& piece = a_pieces[index];
			const auto fits = [&piece, a_wearers](std::size_t a_wearer) { return std::ranges::binary_search(piece.bodies, a_wearers[a_wearer].body); };
			std::size_t place = 0;
			while (place < plan.characters.size() && !(plan.characters[place].pieces.size() < a_maxPieces && (taken[place] & piece.slots) == 0 && fits(plan.characters[place].wearer)))
				++place;
			if (place == plan.characters.size()) {
				std::size_t wearer = 0;
				while (wearer < a_wearers.size() && (used[wearer] || !fits(wearer)))
					++wearer;
				if (wearer == a_wearers.size() || plan.characters.size() >= a_maxCharacters || a_maxPieces == 0) {
					plan.left.push_back(index);
					continue;
				}
				used[wearer] = true;
				plan.characters.push_back({ wearer, {} });
				taken.push_back(0);
			}
			plan.characters[place].pieces.push_back(index);
			taken[place] |= piece.slots;
		}
		return plan;
	}
}
