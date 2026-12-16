#include "Input.h"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <string>
#include <glfw/glfw3.h>
#include <imgui.h>
#include "Editor.h"
#include "Cursors.h"
#include "ScriptEngine.h"
#include "Transform2D.h"

static const float kDragThreshold = 3.0f;   // pixels, click vs drag

static Editor*     s_ed = nullptr;
static Cursors     s_cursors;

static DragAction  s_action = DragAction::None;
static GizmoHandle s_activeHandle = GizmoHandle::None;
static bool        s_moved = false;
static glm::vec2   s_pressScreen;
static glm::vec2   s_lastScreen;
static glm::vec2   s_startWorld;
static Box         s_startBox;
static std::vector<glm::vec2> s_originalPoints;

static glm::vec2 MouseScreen(GLFWwindow* window)
{
	double x, y;
	glfwGetCursorPos(window, &x, &y);
	return { (float)x, (float)y };
}

static void StartGizmoDrag(GizmoHandle handle)
{
	s_action = DragAction::Gizmo;
	s_activeHandle = handle;
	s_startBox = s_ed->CurrentBox();
	s_originalPoints = s_ed->selected->curve->controlPoints;
}

static void OnMouseButton(GLFWwindow* window, int button, int action, int mods)
{
	Editor& ed = *s_ed;
	glm::vec2 screen = MouseScreen(window);
	glm::vec2 world = ed.camera.ScreenToWorld(screen);

	// Always handle releases so a drag never gets stuck
	if (action == GLFW_RELEASE) {
		if (button == GLFW_MOUSE_BUTTON_RIGHT) return;
		if (button == GLFW_MOUSE_BUTTON_LEFT && !s_moved &&
			(s_action == DragAction::ClickOrPan || (s_action == DragAction::Gizmo && s_activeHandle == GizmoHandle::Body)))
			ed.AddPoint(s_startWorld);
		s_action = DragAction::None;
		s_activeHandle = GizmoHandle::None;
		return;
	}

	if (ImGui::GetIO().WantCaptureMouse) return;

	if (ed.editWindow) {
		if (button == GLFW_MOUSE_BUTTON_LEFT) ed.clipWindow.push_back(world);
		if (button == GLFW_MOUSE_BUTTON_RIGHT && !ed.clipWindow.empty()) ed.clipWindow.pop_back();
		return;
	}

	s_pressScreen = s_lastScreen = screen;
	s_startWorld = world;
	s_moved = false;

	if (button == GLFW_MOUSE_BUTTON_MIDDLE) {
		s_action = DragAction::Pan;
		return;
	}

	int hit = (ed.selected && ed.selected->curve)
		? FindPointAt(ed.selected->curve->controlPoints, world, kPickRadius * ed.PixelSize())
		: -1;

	if (button == GLFW_MOUSE_BUTTON_RIGHT) {
		if (hit >= 0) {
			ed.selectedPoints = { hit };
			ed.DeleteSelectedPoints();
		}
		return;
	}

	if (button != GLFW_MOUSE_BUTTON_LEFT) return;

	// Gizmo handles
	GizmoHandle handle = ed.HasGizmo() ? Gizmo::HitTest(ed.CurrentBox(), world, ed.PixelSize()) : GizmoHandle::None;
	if (handle != GizmoHandle::None && handle != GizmoHandle::Body) {
		StartGizmoDrag(handle);
		return;
	}

	// Control points
	if (hit >= 0) {
		auto it = std::find(ed.selectedPoints.begin(), ed.selectedPoints.end(), hit);
		if (mods & GLFW_MOD_CONTROL) {
			if (it != ed.selectedPoints.end()) ed.selectedPoints.erase(it);
			else                               ed.selectedPoints.push_back(hit);
			return;
		}
		if (it == ed.selectedPoints.end()) ed.selectedPoints = { hit };
		s_action = DragAction::MovePoints;
		return;
	}

	// Inside the box: drag = move, click = add a point
	if (handle == GizmoHandle::Body) {
		StartGizmoDrag(GizmoHandle::Body);
		return;
	}

	// Empty space: drag = pan, click = add a point
	s_action = DragAction::ClickOrPan;
}

static void OnCursorPos(GLFWwindow* window, double x, double y)
{
	Editor& ed = *s_ed;
	glm::vec2 screen((float)x, (float)y);
	glm::vec2 world = ed.camera.ScreenToWorld(screen);

	if (glm::length(screen - s_pressScreen) > kDragThreshold) s_moved = true;

	switch (s_action) {
	case DragAction::ClickOrPan:
		if (s_moved) s_action = DragAction::Pan;
		break;

	case DragAction::Pan:
		ed.camera.pan += screen - s_lastScreen;
		break;

	case DragAction::MovePoints:
		if (ed.selected && ed.selected->curve) {
			NurbsCurve& c = *ed.selected->curve;
			glm::vec2 delta = (screen - s_lastScreen) / ed.camera.zoom;
			for (int i : ed.selectedPoints)
				c.controlPoints[i] += delta;

			// Only the p+1 affected spans
			if (ed.useLocalUpdate && c.Kind() != CurveKind::Bezier)
				c.UpdateLocalForPoints(ed.selectedPoints, ed.numPoints);
			else
				c.InvalidateCache();
		}
		break;

	case DragAction::Gizmo:
		if (s_activeHandle == GizmoHandle::Body && !s_moved) break;
		if (ed.selected && ed.selected->curve && ed.selected->curve->controlPoints.size() == s_originalPoints.size()) {
			bool uniform = glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS;
			// Restart from the original points: no drift
			ed.selected->curve->controlPoints = s_originalPoints;
			Transform2D::Apply(Gizmo::BuildTransform(s_activeHandle, s_startBox, s_startWorld, world, uniform),
				ed.selected->curve->controlPoints);
			ed.selected->curve->InvalidateCache();
		}
		break;

	default:
		break;
	}

	s_lastScreen = screen;
}

static void OnScroll(GLFWwindow* window, double /*xoffset*/, double yoffset)
{
	if (ImGui::GetIO().WantCaptureMouse) return;
	s_ed->camera.ZoomAt(MouseScreen(window), std::pow(1.1f, (float)yoffset));
}

static const char* SpecialKeyName(int key)
{
	switch (key) {
	case GLFW_KEY_DELETE:    return "delete";
	case GLFW_KEY_ESCAPE:    return "escape";
	case GLFW_KEY_ENTER:
	case GLFW_KEY_KP_ENTER:  return "enter";
	case GLFW_KEY_HOME:      return "home";
	case GLFW_KEY_BACKSPACE: return "backspace";
	case GLFW_KEY_TAB:       return "tab";
	case GLFW_KEY_UP:        return "up";
	case GLFW_KEY_DOWN:      return "down";
	case GLFW_KEY_LEFT:      return "left";
	case GLFW_KEY_RIGHT:     return "right";
	}
	static const char* fKeys[] = { "f1", "f2", "f3", "f4", "f5", "f6", "f7", "f8", "f9", "f10", "f11", "f12" };
	if (key >= GLFW_KEY_F1 && key <= GLFW_KEY_F12) return fKeys[key - GLFW_KEY_F1];
	return nullptr;
}

// F5 is handled here so broken scripts can still be reloaded
static void OnKey(GLFWwindow* /*window*/, int key, int /*scancode*/, int action, int /*mods*/)
{
	if (action != GLFW_PRESS || ImGui::GetIO().WantCaptureKeyboard) return;
	if (key == GLFW_KEY_F5) {
		Scripting::Reload();
		return;
	}
	if (const char* name = SpecialKeyName(key)) Scripting::OnKey(name);
}

// Char callback: '+' and '-' work on AZERTY
static void OnChar(GLFWwindow* /*window*/, unsigned int codepoint)
{
	if (ImGui::GetIO().WantCaptureKeyboard) return;
	if (codepoint >= 128) return;
	Scripting::OnKey(std::string(1, (char)std::tolower((int)codepoint)));
}

namespace Input
{
	void Install(GLFWwindow* window, Editor& editor)
	{
		s_ed = &editor;
		s_cursors.Init();
		glfwSetMouseButtonCallback(window, OnMouseButton);
		glfwSetCharCallback(window, OnChar);
		glfwSetCursorPosCallback(window, OnCursorPos);
		glfwSetScrollCallback(window, OnScroll);
		glfwSetKeyCallback(window, OnKey);
	}

	void Shutdown()
	{
		s_cursors.Shutdown();
	}

	HoverInfo ComputeHover(GLFWwindow* window)
	{
		const Editor& ed = *s_ed;
		glm::vec2 mouseWorld = ed.camera.ScreenToWorld(MouseScreen(window));
		HoverInfo h;
		if (ed.HasGizmo())
			h.handle = Gizmo::HitTest(ed.CurrentBox(), mouseWorld, ed.PixelSize());
		h.overPoint = ed.selected && ed.selected->curve &&
			FindPointAt(ed.selected->curve->controlPoints, mouseWorld, kPickRadius * ed.PixelSize()) >= 0;
		return h;
	}

	static CursorType CursorForHandle(GizmoHandle h)
	{
		switch (h) {
		case GizmoHandle::Body:        return CursorType::Move;
		case GizmoHandle::Rotate:      return CursorType::Crosshair;
		case GizmoHandle::ScaleTL:
		case GizmoHandle::ScaleBR:     return CursorType::ResizeNWSE;
		case GizmoHandle::ScaleTR:
		case GizmoHandle::ScaleBL:     return CursorType::ResizeNESW;
		case GizmoHandle::ShearTop:
		case GizmoHandle::ShearBottom: return CursorType::ResizeEW;
		case GizmoHandle::ShearLeft:
		case GizmoHandle::ShearRight:  return CursorType::ResizeNS;
		default:                       return CursorType::Arrow;
		}
	}

	void UpdateCursor(GLFWwindow* window, const HoverInfo& hover)
	{
		CursorType type;
		switch (s_action) {
		case DragAction::ClickOrPan:
		case DragAction::Pan:
		case DragAction::MovePoints: type = CursorType::Move; break;
		case DragAction::Gizmo:      type = CursorForHandle(s_activeHandle); break;
		default:
			if (ImGui::GetIO().WantCaptureMouse) type = CursorType::Arrow;
			else if (s_ed->editWindow)           type = CursorType::Crosshair;
			else if (hover.overPoint)            type = CursorType::Pointer;
			else                                 type = CursorForHandle(hover.handle);
			break;
		}
		s_cursors.Set(window, type);
	}

	DragAction  CurrentAction() { return s_action; }
	GizmoHandle ActiveHandle()  { return s_activeHandle; }
}
