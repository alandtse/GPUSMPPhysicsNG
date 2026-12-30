// Checks that the shipped contact shader matches what the plugin writes and binds, which a compile alone cannot show.

#include "Utils/D3D.h"
#include "d3d/GpuSolver.h"
#include "shader_cache_dir.h"

#include <catch2/catch_test_macros.hpp>

#include <filesystem>
#include <iostream>
#include <utility>
#include <vector>

namespace
{
	using Defines = std::vector<std::pair<const char*, const char*>>;

	std::optional<Util::ShaderContract> Reflect(const wchar_t* a_path, Defines a_defines, const char* a_entry)
	{
		const auto blob = Util::CompileShaderBlob(a_path, a_defines, "cs_5_0", a_entry);
		return Util::ReflectShaderContract(blob.get());
	}
}

TEST_CASE("Every contact entry point reads only the constants and views the plugin supplies", "[d3d][shader_contract]")
{
	logger::GetSink() = [](logger::Level, const std::string& a_message) { std::cerr << a_message << std::endl; };
	Util::SetShaderRoot(std::filesystem::path(SMPPHYSICS_SHADER_DIR).wstring());
	Util::SetShaderCacheDir(TestShaderCacheDir());

	for (const char* entry : { "ContactCull", "ContactSpheres", "ContactReduce", "ClothVertices", "ClothTriangles", "ClothFold" }) {
		const std::optional<Util::ShaderContract> contract = Reflect(L"SmpPhysics/ContactCS.hlsl", {}, entry);
		REQUIRE(contract);
		INFO(entry << " constant bytes " << contract->constantBytes);
		CHECK(contract->constantBytes <= sizeof(SmpPhysics::GpuSolverConstants));
		CHECK(contract->viewCount <= SmpPhysics::kStepViewCount);
	}
}

TEST_CASE("The cloth solve shader matches the claim record and views the plugin binds", "[d3d][shader_contract]")
{
	logger::GetSink() = [](logger::Level, const std::string& a_message) { std::cerr << a_message << std::endl; };
	Util::SetShaderRoot(std::filesystem::path(SMPPHYSICS_SHADER_DIR).wstring());
	Util::SetShaderCacheDir(TestShaderCacheDir());

	const auto blob = Util::CompileShaderBlob(L"SmpPhysics/ClothXpbdCS.hlsl", {}, "cs_5_0", "ClothSolveFrame");
	REQUIRE(blob);
	const std::optional<Util::ShaderContract> contract = Util::ReflectShaderContract(blob.get());
	REQUIRE(contract);
	INFO("cloth views " << contract->viewCount);
	CHECK(contract->viewCount <= SmpPhysics::kClothSourceCount);
	const std::optional<std::uint32_t> stride = Util::StructuredBufferStride(blob.get(), SmpPhysics::kClothClaimRecordsRegister);
	REQUIRE(stride);
	INFO("claim record stride " << *stride << ", plugin " << sizeof(SmpPhysics::ClothGpu::ClothClaimRecord));
	CHECK(*stride == sizeof(SmpPhysics::ClothGpu::ClothClaimRecord));
	CHECK(Util::StructuredBufferStride(blob.get(), SmpPhysics::kClothPinsRegister) == sizeof(SmpPhysics::ClothGpu::Pin));
}

TEST_CASE("A shader contract that does not match the plugin is named", "[d3d][shader_contract]")
{
	Util::ShaderContract constantsOnly{};
	constantsOnly.constantBytes = 32;
	constantsOnly.viewCount = 20;
	CHECK(Util::ShaderContractMismatch(constantsOnly, 16, 18).find("declares 32 constant bytes where this plugin writes 16") != std::string::npos);
	CHECK(Util::ShaderContractMismatch(constantsOnly, 32, 18).find("reads 20 views where this plugin binds 18") != std::string::npos);
	CHECK(Util::ShaderContractMismatch(constantsOnly, 32, 20).empty());

	Util::ShaderContract fewerViews{};
	fewerViews.constantBytes = 16;
	fewerViews.viewCount = 9;
	CHECK(Util::ShaderContractMismatch(fewerViews, 16, 18).empty());
}
