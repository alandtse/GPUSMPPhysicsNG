// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception

#pragma once

namespace SettingsUi
{
	/** @brief A button that acts only on a second press soon after the first, for actions that cannot be undone. */
	class PressTwice
	{
	public:
		/** @brief Takes a press at a_now, in seconds; true when it is the second one in time, which also starts over. */
		[[nodiscard]] bool Press(double a_now) noexcept
		{
			const bool confirmed = Armed(a_now);
			armedUntil = confirmed ? 0.0 : a_now + kSecondsToConfirm;
			return confirmed;
		}

		/** @brief Whether a press at a_now would act. */
		[[nodiscard]] bool Armed(double a_now) const noexcept { return a_now < armedUntil; }

		static constexpr double kSecondsToConfirm = 4.0;

	private:
		double armedUntil{};
	};
}
