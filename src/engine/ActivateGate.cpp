#include "engine/ActivateGate.h"

#include "engine/ActivateGateLogic.h"

#include "Globals.h"

#include <atomic>
#include <chrono>

namespace SmpPhysics::ActivateGate
{
	namespace
	{
		constexpr float kGameHoldSeconds = 0.2f;  ///< The game's default for fZKeyDelay.

		std::atomic<Target> target{};
		std::atomic<bool> installed{ false };
		HoldLatch latch;

		std::uint64_t Now()
		{
			return static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now().time_since_epoch()).count());
		}

		float GameHoldSeconds()
		{
			const auto* setting = RE::GetINISetting("fZKeyDelay:Controls");
			return setting ? setting->GetFloat() : kGameHoldSeconds;
		}

		/** @brief What a held key may take: nothing while the game holds an object, or offers to use something else than what the strands belong to. */
		Aim AimForHold()
		{
			const Target aimed = target.load(std::memory_order_relaxed);
			if (aimed.aim == Aim::None || (globals::game::player && globals::game::player->IsGrabbing()))
				return Aim::None;
			const auto* crosshair = RE::CrosshairPickData::GetSingleton();
			const auto offered = crosshair ? crosshair->GetActiveTarget().get() : nullptr;
			return offered && offered->GetFormID() != aimed.owner ? Aim::None : aimed.aim;
		}

		HoldLatch::Answer Follow(const RE::ButtonEvent& a_event)
		{
			if (a_event.IsDown())
				return latch.Press(Now());
			if (a_event.IsUp())
				return latch.Release();
			return latch.Hold(Now(), a_event.HeldDuration(), GameHoldSeconds(), AimForHold());
		}

		struct ProcessButtonHook
		{
			static void thunk(RE::ActivateHandler* a_this, RE::ButtonEvent* a_event, RE::PlayerControlsData* a_data)
			{
				const auto answer = a_event ? Follow(*a_event) : HoldLatch::Answer::Pass;
				if (answer == HoldLatch::Answer::Swallow)
					return;
				if (answer == HoldLatch::Answer::Finish)
					a_this->SetHeldButtonActionSuccess(true);
				func(a_this, a_event, a_data);
			}
			static inline REL::Relocation<decltype(thunk)> func;
		};
	}

	void Install()
	{
		if (globals::game::isVR || installed.exchange(true))
			return;
		REL::Relocation<std::uintptr_t> table{ RE::VTABLE_ActivateHandler[0] };
		ProcessButtonHook::func = table.write_vfunc(REL::VersionShift(0x4, RE::PlayerInputHandler::kAE1799AddedVFuncCount, SKSE::RUNTIME_SSE_1_7_99), ProcessButtonHook::thunk);
		logger::info("[GPU SMP Physics] Activate gate installed, so holding the key on hair or cloth takes hold of it");
	}

	void SetTarget(const Target& a_target) noexcept
	{
		target.store(a_target, std::memory_order_relaxed);
	}

	bool IsDown() noexcept
	{
		return latch.IsDown(Now());
	}

	bool IsClosed() noexcept
	{
		return latch.IsClosed();
	}

	void LetGo() noexcept
	{
		latch.LetGo();
	}
}
