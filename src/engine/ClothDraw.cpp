#include "engine/ClothDraw.h"

#include "smp/ClothDrawRetire.h"
#include "smp/GpuViews.h"

#include "RE/B/BSGeometry.h"
#include "RE/N/NiSkinPartition.h"

#include <atomic>
#include <exception>
#include <memory>
#include <mutex>
#include <shared_mutex>
#include <unordered_map>
#include <utility>
#include <wrl/client.h>

namespace
{
	constexpr std::size_t kDrawPartitionVirtual = 0x25;

	struct Substitute
	{
		Microsoft::WRL::ComPtr<ID3D11Buffer> buffer;
		RE::BSGraphics::TriShape shape{};
	};

	struct State
	{
		std::shared_mutex mutex;
		std::unordered_map<const RE::BSGeometry*, std::unique_ptr<Substitute>> bound;
		SmpPhysics::RetiredItems<std::unique_ptr<Substitute>> retired;
		std::uint64_t frame{};
	};

	State& StateOf()
	{
		static State state;
		return state;
	}

	std::atomic<std::size_t> g_boundCount{ 0 };

	RE::BSGraphics::TriShape* Lookup(const RE::BSGeometry* a_geometry)
	{
		State& state = StateOf();
		const std::shared_lock lock(state.mutex);
		const auto found = state.bound.find(a_geometry);
		return found == state.bound.end() ? nullptr : &found->second->shape;
	}

	struct DrawPartitionHook
	{
		static bool thunk(RE::NiSkinPartition* a_this, RE::NiSkinPartition::DrawContext* a_context, std::uint32_t a_index)
		{
			if (g_boundCount.load(std::memory_order_relaxed) > 0 && a_this && a_this->numPartitions > 0 && a_index == 0 && a_context && a_context->geometry) {
				RE::BSGraphics::TriShape* replacement = nullptr;
				try {
					replacement = Lookup(a_context->geometry);
				} catch (const std::exception& error) {
					logger::error("{} the cloth draw hook failed: {}", SmpPhysics::kLogPrefix, error.what());
				}
				if (replacement) {
					RE::NiSkinPartition::Partition& partition = a_this->partitions[a_index];
					RE::BSGraphics::TriShape* const original = partition.buffData;
					partition.buffData = replacement;
					const bool result = func(a_this, a_context, a_index);
					partition.buffData = original;
					return result;
				}
			}
			return func(a_this, a_context, a_index);
		}

		static inline REL::Relocation<decltype(thunk)> func;
	};
}

namespace ClothDraw
{
	bool Install()
	{
		static std::once_flag once;
		try {
			std::call_once(once, [] {
				stl::write_vfunc<kDrawPartitionVirtual, DrawPartitionHook>(RE::VTABLE_NiSkinPartition[0]);
				logger::info("{} Hooked NiSkinPartition::DrawPartition for cloth drawing", SmpPhysics::kLogPrefix);
			});
			return true;
		} catch (const std::exception& error) {
			logger::error("{} the cloth draw hook could not be installed: {}", SmpPhysics::kLogPrefix, error.what());
			return false;
		}
	}

	bool Bind(const RE::BSGeometry* a_geometry, const RE::BSGraphics::TriShape& a_original, ID3D11Buffer* a_vertexBuffer, std::string& a_reason)
	{
		if (!a_geometry || !a_vertexBuffer) {
			a_reason = "the cloth draw has no geometry or vertex buffer";
			return false;
		}
		if (!Install()) {
			a_reason = "the cloth draw hook could not be installed";
			return false;
		}
		try {
			auto substitute = std::make_unique<Substitute>();
			substitute->buffer = a_vertexBuffer;
			substitute->shape = a_original;
			substitute->shape.vertexBuffer = reinterpret_cast<REX::W32::ID3D11Buffer*>(a_vertexBuffer);
			substitute->shape.refCount = 1;

			State& state = StateOf();
			const std::unique_lock lock(state.mutex);
			const auto existing = state.bound.find(a_geometry);
			if (existing != state.bound.end()) {
				state.retired.Retire(std::move(existing->second), state.frame);
				existing->second = std::move(substitute);
			} else {
				state.bound.emplace(a_geometry, std::move(substitute));
			}
			g_boundCount.store(state.bound.size(), std::memory_order_relaxed);
			return true;
		} catch (const std::exception& error) {
			a_reason = std::string("the cloth draw substitute could not be created: ") + error.what();
			return false;
		}
	}

	void Unbind(const RE::BSGeometry* a_geometry)
	{
		if (!a_geometry)
			return;
		try {
			State& state = StateOf();
			const std::unique_lock lock(state.mutex);
			const auto found = state.bound.find(a_geometry);
			if (found == state.bound.end())
				return;
			state.retired.Retire(std::move(found->second), state.frame);
			state.bound.erase(found);
			g_boundCount.store(state.bound.size(), std::memory_order_relaxed);
		} catch (const std::exception& error) {
			logger::warn("{} the cloth draw could not unbind a mesh: {}", SmpPhysics::kLogPrefix, error.what());
		}
	}

	void UnbindAll()
	{
		try {
			State& state = StateOf();
			const std::unique_lock lock(state.mutex);
			for (auto& [geometry, substitute] : state.bound)
				state.retired.Retire(std::move(substitute), state.frame);
			state.bound.clear();
			g_boundCount.store(0, std::memory_order_relaxed);
		} catch (const std::exception& error) {
			logger::warn("{} the cloth draw could not unbind every mesh: {}", SmpPhysics::kLogPrefix, error.what());
		}
	}

	void Tick()
	{
		try {
			State& state = StateOf();
			const std::unique_lock lock(state.mutex);
			++state.frame;
			state.retired.Purge(state.frame);
		} catch (const std::exception& error) {
			logger::warn("{} the cloth draw retirement failed: {}", SmpPhysics::kLogPrefix, error.what());
		}
	}

	std::size_t BoundCount()
	{
		return g_boundCount.load(std::memory_order_relaxed);
	}
}
