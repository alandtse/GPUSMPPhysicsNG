#include "Features/Wind/Wind.h"

#include "Features/Wind/CsBuild.h"
#include "Features/Wind/GuardedCall.h"
#include "OSAPI/OSInterface001.h"
#include "VRAPI/CSinterface001.h"
#include "VRAPI/OSWindTypes.h"

#include <atomic>
#include <cmath>
#include <numbers>
#include <string>
#include <vector>

CSPluginAPI::ICSInterface001* g_CSInterface = nullptr;

namespace
{
	std::atomic_bool g_publishedWindFaulted{ false };

	OSPluginAPI::IOSWindService001* g_osWindService = nullptr;

	/** @brief Asks Open Shaders for the os.wind service; returns null when it is missing or the call faults. */
	OSPluginAPI::IOSWindService001* FetchOsWind() noexcept
	{
		auto* os = OSPluginAPI::GetOSInterface001();
		if (!os)
			return nullptr;
		struct Call
		{
			OSPluginAPI::IOSInterface001* os;
			void* service;
		} call{ os, nullptr };
		bool faulted = false;
		static_cast<void>(GuardedCall::Invoke([](void* a_context) {
			auto& c = *static_cast<Call*>(a_context);
			c.service = c.os->GetService(OSPluginAPI::WindServiceName, OSPluginAPI::WindServiceRevision001);
			return c.service != nullptr;
		},
			&call, faulted));
		if (faulted) {
			logger::warn("[GPU SMP Physics] Open Shaders' os.wind lookup faulted; checking its older wind interface.");
			return nullptr;
		}
		return static_cast<OSPluginAPI::IOSWindService001*>(call.service);
	}

	std::string CommunityShadersFileVersion()
	{
		char path[MAX_PATH]{};
		const auto module = GetModuleHandleA("CommunityShaders.dll");
		if (!module || !GetModuleFileNameA(module, path, MAX_PATH))
			return {};
		const DWORD size = GetFileVersionInfoSizeA(path, nullptr);
		if (!size)
			return {};
		std::vector<char> data(size);
		void* value = nullptr;
		UINT length = 0;
		if (!GetFileVersionInfoA(path, 0, size, data.data()) || !VerQueryValueA(data.data(), "\\StringFileInfo\\040904b0\\FileVersion", &value, &length) || !value)
			return {};
		return static_cast<const char*>(value);
	}
}

CSPluginAPI::ICSInterface001* CSPluginAPI::GetCSInterface001()
{
	if (g_CSInterface)
		return g_CSInterface;
	if (CsBuild::IsExpanded(CommunityShadersFileVersion()))
		return nullptr;
	const auto* messaging = SKSE::GetMessagingInterface();
	CSMessage message;
	if (!messaging || !messaging->Dispatch(CSMessage::kMessage_GetInterface, &message, sizeof(CSMessage), CSPluginName) || !message.GetApiFunction)
		return nullptr;
	g_CSInterface = static_cast<ICSInterface001*>(message.GetApiFunction(CSInterfaceRevision));
	return g_CSInterface;
}

void Wind::ConnectCommunityShaders()
{
	g_osWindService = FetchOsWind();

	const auto version = CommunityShadersFileVersion();
	if (!CsBuild::HasLegacyWind(version) || !CSPluginAPI::GetCSInterface001())
		g_CSInterface = nullptr;

	source = WindSource::Select(g_osWindService != nullptr, g_CSInterface != nullptr);
	switch (source) {
	case WindSource::Kind::kOsWind:
		logger::info("[GPU SMP Physics] Wind comes from Open Shaders' os.wind service.");
		break;
	case WindSource::Kind::kLegacy:
		logger::info("[GPU SMP Physics] Wind comes from Open Shaders' revision-4 wind, which precedes its os.wind service.");
		break;
	case WindSource::Kind::kWeather:
		logger::info("[GPU SMP Physics] Open Shaders' wind is not available (not installed, or Community Shaders Expanded); wind comes from the weather.");
		break;
	}
}

bool Wind::SamplePublishedWind(std::span<const float3> a_worldPositions, std::span<PublishedWindSample> a_samples) const noexcept
{
	if (source != WindSource::Kind::kWeather && !g_publishedWindFaulted && a_samples.size() >= a_worldPositions.size() && a_worldPositions.size() <= CSPluginAPI::CSWindMaximumBatchSize) {
		thread_local std::vector<CSPluginAPI::WindSampleWithHavokExclusion> published;
		published.resize(a_worldPositions.size());
		static_assert(sizeof(float3) == sizeof(CSPluginAPI::WindVector));
		struct Call
		{
			OSPluginAPI::IOSWindService001* osWind;
			CSPluginAPI::ICSInterface001* legacy;
			const CSPluginAPI::WindVector* positions;
			CSPluginAPI::WindSampleWithHavokExclusion* samples;
			std::uint32_t count;
		} call{ g_osWindService, g_CSInterface, reinterpret_cast<const CSPluginAPI::WindVector*>(a_worldPositions.data()), published.data(), static_cast<std::uint32_t>(published.size()) };
		bool faulted = false;
		const bool sampled = GuardedCall::Invoke([](void* a_context) {
			const auto& c = *static_cast<Call*>(a_context);
			if (c.osWind)
				return c.osWind->SampleWindExcludingHavokImpulses(c.positions, c.samples, c.count);
			return c.legacy->SampleWindExcludingHavokImpulses(c.positions, c.samples, c.count);
		},
			&call, faulted);
		if (faulted) {
			g_publishedWindFaulted = true;
			logger::warn("[GPU SMP Physics] Open Shaders' wind function faulted; wind comes from the weather.");
		}
		if (sampled) {
			for (std::size_t index = 0; index < published.size(); ++index) {
				const auto& wind = published[index].windExcludingHavokImpulses;
				a_samples[index].windExcludingHavokImpulses = { wind.x, wind.y, wind.z };
			}
			return true;
		}
	}
	const auto* sky = RE::Sky::GetSingleton();
	const auto* player = RE::PlayerCharacter::GetSingleton();
	if (!sky || !player || !player->loadedData || a_samples.size() < a_worldPositions.size())
		return false;
	const auto* cell = player->parentCell;
	if (!cell || cell->IsInteriorCell())
		return false;

	constexpr float kWindAngleUnitsPerHalfTurn = 256.0f;  ///< The game stores a wind angle as 0..256 over a half turn.
	constexpr float kWindHeadingOffsetDegrees = 90.0f;
	const float degrees = (sky->currentWeather ? sky->currentWeather->data.windDirection : sky->windAngle) * 180.0f / kWindAngleUnitsPerHalfTurn;
	const float heading = (degrees - kWindHeadingOffsetDegrees) * std::numbers::pi_v<float> / 180.0f;
	const float3 wind{ -std::sin(heading) * sky->windSpeed, std::cos(heading) * sky->windSpeed, 0.0f };
	for (std::size_t index = 0; index < a_worldPositions.size(); ++index)
		a_samples[index].windExcludingHavokImpulses = wind;
	return true;
}
