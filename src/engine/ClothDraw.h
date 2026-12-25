#pragma once

#include <cstddef>
#include <d3d11.h>
#include <string>

namespace RE
{
	class BSGeometry;
	namespace BSGraphics
	{
		struct TriShape;
	}
}

namespace ClothDraw
{
	// Hooks NiSkinPartition::DrawPartition (vtable slot 0x25) once; safe to call repeatedly. Called lazily by the first Bind so a session with no cloth never hooks anything.
	bool Install();
	// Draw a_geometry's first partition from a_vertexBuffer (a copy of the partition's TriShape with the buffer replaced) until Unbind.
	bool Bind(const RE::BSGeometry* a_geometry, const RE::BSGraphics::TriShape& a_original, ID3D11Buffer* a_vertexBuffer, std::string& a_reason);
	void Unbind(const RE::BSGeometry* a_geometry);
	void UnbindAll();
	// Called once per frame; frees retired substitutes four frames after they were unbound (the render thread may still be inside a draw that read one).
	void Tick();
	[[nodiscard]] std::size_t BoundCount();
}
