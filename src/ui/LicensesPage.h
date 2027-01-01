// SPDX-License-Identifier: GPL-3.0-or-later WITH LicenseRef-Modding-Exception
#pragma once

#include <EmbedLicenses/MenuPage.h>

namespace SettingsUi
{
	inline void AddLicensesPage()
	{
		EmbedLicenses::AddMenuPage({ "GPU SMP Physics NG is licensed under the GPL-3.0, without any warranty.", "Source: https://github.com/alandtse/GPUSMPPhysicsNG" });
	}
}
