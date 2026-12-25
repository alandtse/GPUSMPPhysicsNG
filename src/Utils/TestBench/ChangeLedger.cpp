#include "ChangeLedger.h"

#include <algorithm>
#include <cstring>
#include <type_traits>
#include <utility>

namespace TestBench
{
	namespace
	{
		constexpr std::uint32_t kMaxRecordEntries = 4096;  ///< More than any inventory wears; a larger count means damaged bytes.

		template <class T>
		void Append(std::vector<std::uint8_t>& a_bytes, const T& a_value)
		{
			static_assert(std::is_arithmetic_v<T>);
			const auto* raw = reinterpret_cast<const std::uint8_t*>(&a_value);
			a_bytes.insert(a_bytes.end(), raw, raw + sizeof(T));
		}

		class Reader
		{
		public:
			explicit Reader(std::span<const std::uint8_t> a_bytes) :
				bytes(a_bytes) {}

			template <class T>
			[[nodiscard]] bool Read(T& a_value)
			{
				static_assert(std::is_arithmetic_v<T>);
				if (bytes.size() < sizeof(T))
					return false;
				std::memcpy(&a_value, bytes.data(), sizeof(T));
				bytes = bytes.subspan(sizeof(T));
				return true;
			}

			[[nodiscard]] bool ReadCount(std::uint32_t& a_count) { return Read(a_count) && a_count <= kMaxRecordEntries; }

		private:
			std::span<const std::uint8_t> bytes;
		};

		void AppendIds(std::vector<std::uint8_t>& a_bytes, const std::set<std::uint32_t>& a_ids)
		{
			Append(a_bytes, static_cast<std::uint32_t>(a_ids.size()));
			for (const std::uint32_t id : a_ids)
				Append(a_bytes, id);
		}

		using Resolve = std::function<std::optional<std::uint32_t>(std::uint32_t)>;

		[[nodiscard]] bool ReadIds(Reader& a_reader, std::set<std::uint32_t>& a_ids, const Resolve& a_resolve)
		{
			std::uint32_t count = 0;
			if (!a_reader.ReadCount(count))
				return false;
			for (std::uint32_t index = 0; index < count; ++index) {
				std::uint32_t id = 0;
				if (!a_reader.Read(id))
					return false;
				if (const auto resolved = a_resolve(id))
					a_ids.insert(*resolved);
			}
			return true;
		}

		[[nodiscard]] bool ReadWorn(Reader& a_reader, std::vector<WornItem>& a_worn, const Resolve& a_resolve)
		{
			std::uint32_t count = 0;
			if (!a_reader.ReadCount(count))
				return false;
			for (std::uint32_t index = 0; index < count; ++index) {
				WornItem worn;
				std::uint8_t left = 0;
				if (!a_reader.Read(worn.item) || !a_reader.Read(left) || !a_reader.Read(worn.instance.health) || !a_reader.Read(worn.instance.enchantment) || !a_reader.Read(worn.instance.uniqueId))
					return false;
				worn.leftHand = left != 0;
				if (worn.instance.enchantment)
					worn.instance.enchantment = a_resolve(worn.instance.enchantment).value_or(0);
				if (const auto resolved = a_resolve(worn.item)) {
					worn.item = *resolved;
					a_worn.push_back(worn);
				}
			}
			return true;
		}

		/** @return a_from without one entry for each entry of a_without. */
		std::vector<WornItem> Without(std::vector<WornItem> a_from, const std::vector<WornItem>& a_without)
		{
			for (const WornItem& worn : a_without) {
				if (const auto found = std::ranges::find(a_from, worn); found != a_from.end())
					a_from.erase(found);
			}
			return a_from;
		}
	}

	RestorePlan PlanActorRestore(const ActorRecord& a_record, const GearView& a_now)
	{
		RestorePlan plan;
		std::map<std::uint32_t, std::int32_t> left = a_now.counts;
		for (const std::uint32_t item : a_record.added) {
			if (const auto found = left.find(item); found != left.end() && found->second > 0) {
				plan.remove.push_back(item);
				--found->second;
			}
		}
		for (const WornItem& worn : Without(a_now.worn, a_record.worn)) {
			if (a_record.added.contains(worn.item) || a_record.putOn.contains(worn.item))
				plan.takeOff.push_back(worn);
		}
		const std::vector<WornItem> off = Without(a_record.worn, a_now.worn);
		for (const WornItem& worn : Without(a_record.worn, off))
			--left[worn.item];
		for (const WornItem& worn : off) {
			if (--left[worn.item] >= 0)
				plan.putOn.push_back(worn);
			else
				plan.missing.push_back(worn.item);
		}
		return plan;
	}

	bool RestorePlan::OnlyCopiesDiffer() const
	{
		const auto places = [](const std::vector<WornItem>& a_worn) {
			std::multiset<std::pair<std::uint32_t, bool>> found;
			for (const WornItem& worn : a_worn)
				found.emplace(worn.item, worn.leftHand);
			return found;
		};
		return remove.empty() && places(takeOff) == places(putOn);
	}

	void ChangeLedger::NoteActor(std::uint32_t a_actor, const std::function<std::vector<WornItem>()>& a_readWorn)
	{
		if (const auto found = actors.find(a_actor); found != actors.end()) {
			found->second.due = false;
			return;
		}
		actors[a_actor].worn = a_readWorn();
	}

	void ChangeLedger::NoteAdded(std::uint32_t a_actor, std::uint32_t a_item)
	{
		actors[a_actor].added.insert(a_item);
	}

	void ChangeLedger::NotePutOn(std::uint32_t a_actor, std::uint32_t a_item)
	{
		actors[a_actor].putOn.insert(a_item);
	}

	bool ChangeLedger::TakeAdded(std::uint32_t a_actor, std::uint32_t a_item)
	{
		const auto found = actors.find(a_actor);
		return found != actors.end() && found->second.added.erase(a_item) > 0;
	}

	void ChangeLedger::MarkDue(std::uint32_t a_actor)
	{
		if (const auto found = actors.find(a_actor); found != actors.end())
			found->second.due = true;
	}

	void ChangeLedger::ForgetActor(std::uint32_t a_actor)
	{
		actors.erase(a_actor);
	}

	const ActorRecord* ChangeLedger::FindActor(std::uint32_t a_actor) const
	{
		const auto found = actors.find(a_actor);
		return found == actors.end() ? nullptr : &found->second;
	}

	std::vector<std::uint32_t> ChangeLedger::Actors() const
	{
		std::vector<std::uint32_t> ids;
		for (const auto& entry : actors)
			ids.push_back(entry.first);
		return ids;
	}

	void ChangeLedger::NoteHeadParts(std::uint32_t a_base, std::vector<std::uint32_t> a_parts, bool a_faceInSave)
	{
		const auto [found, fresh] = bases.try_emplace(a_base);
		if (fresh)
			found->second.faceInSave = a_faceInSave;
		if (!found->second.headParts)
			found->second.headParts = std::move(a_parts);
	}

	void ChangeLedger::NoteHairColor(std::uint32_t a_base, std::uint32_t a_color, bool a_faceInSave)
	{
		const auto [found, fresh] = bases.try_emplace(a_base);
		if (fresh)
			found->second.faceInSave = a_faceInSave;
		if (!found->second.hairColor)
			found->second.hairColor = a_color;
	}

	const BaseRecord* ChangeLedger::FindBase(std::uint32_t a_base) const
	{
		const auto found = bases.find(a_base);
		return found == bases.end() ? nullptr : &found->second;
	}

	std::vector<std::uint32_t> ChangeLedger::Bases() const
	{
		std::vector<std::uint32_t> ids;
		for (const auto& entry : bases)
			ids.push_back(entry.first);
		return ids;
	}

	std::optional<BaseRecord> ChangeLedger::ForgetHeadParts(std::uint32_t a_base)
	{
		if (const auto found = bases.find(a_base); found != bases.end())
			found->second.headParts.reset();
		return DropIfUnchanged(a_base);
	}

	std::optional<BaseRecord> ChangeLedger::ForgetHairColor(std::uint32_t a_base)
	{
		if (const auto found = bases.find(a_base); found != bases.end())
			found->second.hairColor.reset();
		return DropIfUnchanged(a_base);
	}

	std::optional<BaseRecord> ChangeLedger::DropIfUnchanged(std::uint32_t a_base)
	{
		const auto found = bases.find(a_base);
		if (found == bases.end() || found->second.headParts || found->second.hairColor)
			return std::nullopt;
		BaseRecord record = std::move(found->second);
		bases.erase(found);
		return record;
	}

	std::map<std::uint32_t, std::uint16_t> ChangeLedger::TakeDeaths()
	{
		return std::exchange(deaths, {});
	}

	void ChangeLedger::Clear()
	{
		actors.clear();
		bases.clear();
		deaths.clear();
	}

	std::vector<std::uint8_t> ChangeLedger::EncodeDue() const
	{
		std::vector<std::uint8_t> bytes;
		const auto due = static_cast<std::uint32_t>(std::ranges::count_if(actors, [](const auto& a_entry) { return a_entry.second.due; }));
		if (!due)
			return bytes;
		Append(bytes, due);
		for (const auto& [actor, record] : actors) {
			if (!record.due)
				continue;
			Append(bytes, actor);
			Append(bytes, static_cast<std::uint32_t>(record.worn.size()));
			for (const WornItem& worn : record.worn) {
				Append(bytes, worn.item);
				Append(bytes, static_cast<std::uint8_t>(worn.leftHand));
				Append(bytes, worn.instance.health);
				Append(bytes, worn.instance.enchantment);
				Append(bytes, worn.instance.uniqueId);
			}
			AppendIds(bytes, record.added);
			AppendIds(bytes, record.putOn);
		}
		return bytes;
	}

	std::optional<std::size_t> ChangeLedger::DecodeDue(std::span<const std::uint8_t> a_bytes, const Resolve& a_resolve)
	{
		if (a_bytes.empty())
			return 0;
		Reader reader(a_bytes);
		std::uint32_t count = 0;
		if (!reader.ReadCount(count))
			return std::nullopt;
		std::size_t read = 0;
		for (std::uint32_t index = 0; index < count; ++index) {
			std::uint32_t actor = 0;
			ActorRecord record;
			record.due = true;
			if (!reader.Read(actor) || !ReadWorn(reader, record.worn, a_resolve) || !ReadIds(reader, record.added, a_resolve) || !ReadIds(reader, record.putOn, a_resolve))
				return std::nullopt;
			if (const auto resolved = a_resolve(actor)) {
				actors.insert_or_assign(*resolved, std::move(record));
				++read;
			}
		}
		return read;
	}
}
