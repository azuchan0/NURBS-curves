#pragma once
#include "Input.h"

struct GLFWwindow;
struct Editor;

namespace EditorUI
{
	void Init(GLFWwindow* window);   // after Input::Install
	void Shutdown();

	void BeginFrame();
	void Draw(Editor& ed, const HoverInfo& hover, double evalMicroseconds);
	void EndFrame();
}
