#pragma once
#include "Input.h"

struct Editor;

// The app owns the ImGui platform/renderer backends (OpenGL or DirectX 12)
namespace EditorUI
{
	void Init();       // before the ImGui backends
	void Shutdown();   // after the ImGui backends

	void Draw(Editor& ed, const HoverInfo& hover, double evalMicroseconds);
}
