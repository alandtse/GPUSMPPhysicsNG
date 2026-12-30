#pragma once

#include "Buffer.h"
#include "smp/GpuViews.h"
#include "smp/Math.h"

#include <algorithm>
#include <cstdint>
#include <memory>
#include <vector>

namespace SmpPhysics
{
	inline std::uint32_t GroupsAtLeastOne(std::uint32_t a_threads) noexcept
	{
		return std::max(1u, DispatchGroups(a_threads, kThreadsPerGroup));
	}

	/** @brief Takes the first a_Views and a_Targets registers, the constants and the shader off the compute stage. */
	template <std::uint32_t a_Views, std::uint32_t a_Targets>
	inline void UnbindCompute(ID3D11DeviceContext* a_context)
	{
		ID3D11ShaderResourceView* noViews[a_Views] = {};
		ID3D11UnorderedAccessView* noTargets[a_Targets] = {};
		ID3D11Buffer* noConstant = nullptr;
		a_context->CSSetShaderResources(0, a_Views, noViews);
		a_context->CSSetUnorderedAccessViews(0, a_Targets, noTargets, nullptr);
		a_context->CSSetConstantBuffers(0, 1, &noConstant);
		a_context->CSSetShader(nullptr, nullptr, 0);
	}

	/** @brief A byte range of a buffer, which is how a D3D11 box addresses one. */
	inline D3D11_BOX ByteRange(std::uint32_t a_offset, std::uint32_t a_bytes) noexcept
	{
		D3D11_BOX box{};
		box.left = a_offset;
		box.right = a_offset + a_bytes;
		box.top = 0;
		box.bottom = 1;
		box.front = 0;
		box.back = 1;
		return box;
	}

	template <typename T>
	inline std::unique_ptr<Buffer> MakeStatic(const std::vector<T>& a_data, const char* a_name)
	{
		const std::uint32_t count = std::max<std::uint32_t>(1u, static_cast<std::uint32_t>(a_data.size()));
		std::vector<T> padded = a_data;
		padded.resize(count);
		D3D11_SUBRESOURCE_DATA init{ padded.data(), 0, 0 };
		auto buffer = std::make_unique<Buffer>(StructuredBufferDesc<T>(count, false, false), &init, a_name);
		buffer->CreateSRV(StructuredSrvDesc(count));
		return buffer;
	}

	template <typename T>
	inline std::unique_ptr<Buffer> MakeWritable(const std::vector<T>* a_initial, std::uint32_t a_count, const char* a_name, bool a_srv)
	{
		const std::uint32_t count = std::max(1u, a_count);
		std::unique_ptr<Buffer> buffer;
		if (a_initial && !a_initial->empty()) {
			D3D11_SUBRESOURCE_DATA init{ a_initial->data(), 0, 0 };
			buffer = std::make_unique<Buffer>(StructuredBufferDesc<T>(count, true, false), &init, a_name);
		} else {
			buffer = std::make_unique<Buffer>(StructuredBufferDesc<T>(count, true, false), nullptr, a_name);
		}
		buffer->CreateUAV(StructuredUavDesc(count));
		if (a_srv)
			buffer->CreateSRV(StructuredSrvDesc(count));
		return buffer;
	}
}
