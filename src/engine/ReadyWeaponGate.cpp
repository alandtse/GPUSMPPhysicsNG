#include "engine/ReadyWeaponGate.h"

#include "engine/ReadyWeaponGateLogic.h"

#include "Globals.h"

#include <atomic>
#include <optional>

namespace SmpPhysics::ReadyWeaponGate
{
	namespace
	{
		std::atomic<std::uint32_t> heldHands{ 0 };
		std::atomic<std::uint32_t> swallowed{ 0 };
		std::atomic<bool> installed{ false };
		PressTracker pressTracker;
		GripLatch gripLatch;

		/** ReadyWeaponHandler::ProcessButton in VR, where slot 4 takes thumbstick events. */
		constexpr std::size_t kProcessButtonSlotVR = 0x6;

		/** The right controller is the one the game calls primary; left-handed mode swaps the roles inside the game, not the devices. */
		std::optional<std::size_t> HandOf(RE::INPUT_DEVICE a_device)
		{
			switch (a_device) {
			case RE::INPUT_DEVICE::kVivePrimary:
			case RE::INPUT_DEVICE::kOculusPrimary:
			case RE::INPUT_DEVICE::kWMRPrimary:
				return 1;
			case RE::INPUT_DEVICE::kViveSecondary:
			case RE::INPUT_DEVICE::kOculusSecondary:
			case RE::INPUT_DEVICE::kWMRSecondary:
				return 0;
			default:
				return std::nullopt;
			}
		}

		bool ShouldSwallow(const RE::ButtonEvent& a_event)
		{
			const auto hand = HandOf(a_event.GetDevice());
			if (!hand)
				return false;
			if (a_event.IsDown()) {
				const bool swallow = pressTracker.Press(*hand, heldHands.load(std::memory_order_relaxed));
				logger::info("[GPU SMP Physics] {} grip pressed, {}", *hand == 0 ? "left" : "right", swallow ? "kept from the weapon" : "passed to the game");
				return swallow;
			}
			return pressTracker.Follow(*hand, a_event.IsUp(), heldHands.load(std::memory_order_relaxed));
		}

		/** Every raw controller event, before the game maps it, so the grip is known whatever it is mapped to. */
		class GripSink final : public RE::BSTEventSink<RE::InputEvent*>
		{
		public:
			RE::BSEventNotifyControl ProcessEvent(RE::InputEvent* const* a_events, RE::BSTEventSource<RE::InputEvent*>*) override
			{
				for (const RE::InputEvent* event = a_events ? *a_events : nullptr; event; event = event->next) {
					const auto* button = event->AsButtonEvent();
					if (!button || !RE::BSOpenVRControllerDevice::IsGripButton(button->GetIDCode()))
						continue;
					if (const auto hand = HandOf(button->GetDevice()))
						gripLatch.Set(*hand, button->IsPressed());
				}
				return RE::BSEventNotifyControl::kContinue;
			}
		};

		GripSink gripSink;

		struct ProcessButtonHook
		{
			static void thunk(RE::ReadyWeaponHandler* a_this, RE::ButtonEvent* a_event, RE::PlayerControlsData* a_data)
			{
				if (a_event && ShouldSwallow(*a_event)) {
					swallowed.fetch_add(1, std::memory_order_relaxed);
					return;
				}
				func(a_this, a_event, a_data);
			}
			static inline REL::Relocation<decltype(thunk)> func;
		};
	}

	void Install()
	{
		if (!globals::game::isVR || installed.exchange(true))
			return;
		stl::write_vfunc<kProcessButtonSlotVR, ProcessButtonHook>(RE::VTABLE_ReadyWeaponHandler[0]);
		if (auto* devices = RE::BSInputDeviceManager::GetSingleton())
			devices->AddEventSink(&gripSink);
		else
			logger::warn("[GPU SMP Physics] No input device manager, so a grip on hair cannot be seen");
		logger::info("[GPU SMP Physics] Ready Weapon gate installed, so a grip on hair does not draw or sheathe the weapon");
	}

	void SetHeldHands(std::uint32_t a_mask) noexcept
	{
		heldHands.store(a_mask, std::memory_order_relaxed);
	}

	bool IsGripDown(bool a_isLeft) noexcept
	{
		auto* ui = RE::UI::GetSingleton();
		return gripLatch.IsClosed(a_isLeft ? 0 : 1, ui && ui->GameIsPaused());
	}

	std::uint32_t SwallowedCount() noexcept
	{
		return swallowed.load(std::memory_order_relaxed);
	}
}
