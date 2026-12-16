#pragma once
#include "Gizmo.h"

struct GLFWwindow;
struct Editor;

enum class DragAction { None, ClickOrPan, Pan, MovePoints, Gizmo };

struct HoverInfo
{
	GizmoHandle handle = GizmoHandle::None;
	bool        overPoint = false;
};

// Mouse handled here, keys forwarded to scripts/input.lua
namespace Input
{
	void Install(GLFWwindow* window, Editor& editor);   // before ImGui init
	void Shutdown();

	HoverInfo   ComputeHover(GLFWwindow* window);
	void        UpdateCursor(GLFWwindow* window, const HoverInfo& hover);

	DragAction  CurrentAction();
	GizmoHandle ActiveHandle();
}
