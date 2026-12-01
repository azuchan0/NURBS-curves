#include <glad/glad.h>
#include <glfw/glfw3.h>
#include <vector>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>
#include <functional>
#include <cstdio>
#include <filesystem>
#include <glm/gtc/matrix_transform.hpp>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include "LineRenderer.h"
#include "Camera2D.h"
#include "Cursors.h"
#include "Gizmo.h"
#include "Bezier.h"
#include "CurveList.h"
#include "Transform2D.h"
#include "Polygon2D.h"

static CurveList g_curves;                       // every curve (linked list)
static CurveNode* g_selected = nullptr;          // curve being edited (nullptr = none)
static int  g_numPoints = 100;                   // number of computed curve points (step = 1 / (numPoints - 1))
static bool g_useCasteljau = true;               // false = direct formula (Bernstein + Pascal)
static bool g_showPolygon = true;                // show control polygon and control points
static bool g_showGizmo = true;                  // show the transform box around the selected curve
static std::vector<int> g_selectedPoints;        // indices of selected control points in the selected curve
static std::vector<glm::vec2> g_clipWindow;      // convex clipping window (world space)
static bool g_editWindow = false;                // clicks add window vertices instead of curve points
static bool g_clipEnabled = false;
static bool g_fillEnabled = false;
static bool g_showHulls = false;                 // bonus: Jarvis convex hull of each control polygon
static bool g_showIntersections = false;         // bonus: intersections between the selected curve and the others
static std::vector<glm::vec2> g_intersections;
static int  g_hullOverlaps = 0;

static Camera2D g_camera;
static Cursors  g_cursors;

// What the left / middle mouse button is currently doing
enum class DragAction { None, ClickOrPan, Pan, MovePoints, Gizmo };
static DragAction  g_action = DragAction::None;
static GizmoHandle g_activeHandle = GizmoHandle::None;
static bool        g_moved = false;              // mouse moved more than a few pixels since the press
static glm::vec2   g_pressScreen;                // screen position of the press
static glm::vec2   g_lastScreen;                 // screen position at the previous move
static glm::vec2   g_startWorld;                 // world position of the press
static Box         g_startBox;                   // gizmo box when the drag started
static std::vector<glm::vec2> g_originalPoints;  // control points when the gizmo drag started

static const float kPickRadius = 8.0f;           // pixels
static const float kGizmoPadding = 12.0f;        // pixels between the curve and its box
static const float kDragThreshold = 3.0f;        // pixels: below this, a press + release is a click
static const float kSidebarWidth = 320.0f;
static const float kStatusBarHeight = 28.0f;

static glm::vec2 MouseScreen(GLFWwindow* window)
{
	double x, y;
	glfwGetCursorPos(window, &x, &y);
	return { (float)x, (float)y };
}

static int FindPointAt(const std::vector<glm::vec2>& ctrl, glm::vec2 mouse, float radius)
{
	int best = -1;
	float bestDist2 = radius * radius;
	for (int i = 0; i < (int)ctrl.size(); ++i)
	{
		glm::vec2 d = ctrl[i] - mouse;
		float dist2 = glm::dot(d, d);
		if (dist2 < bestDist2) {          // strict: on stacked points, the first one wins
			bestDist2 = dist2;
			best = i;
		}
	}
	return best;
}

static void DeleteSelectedPoints()
{
	if (!g_selected) return;
	auto& ctrl = g_selected->curve.controlPoints;
	// Erase from the highest index down, otherwise erasing shifts the remaining indices
	std::sort(g_selectedPoints.begin(), g_selectedPoints.end(), std::greater<int>());
	for (int i : g_selectedPoints)
		ctrl.erase(ctrl.begin() + i);

	g_selectedPoints.clear();
}

// Inserts a copy of every selected point right after it (point 8: multiplicity)
static void DuplicateSelectedPoints()
{
	if (!g_selected || g_selectedPoints.empty()) return;
	auto& ctrl = g_selected->curve.controlPoints;

	// Same trick as delete: from the highest index down, so lower indices stay valid
	std::vector<int> sorted = g_selectedPoints;
	std::sort(sorted.begin(), sorted.end(), std::greater<int>());
	for (int i : sorted)
		ctrl.insert(ctrl.begin() + i + 1, ctrl[i]);

	// Each original point moved right by the number of copies inserted before it
	for (int& i : g_selectedPoints)
		i += (int)std::count_if(sorted.begin(), sorted.end(), [&](int j) { return j < i; });
}

// Re-applies every C0/C1/C2 join, from the first curve to the last: a change propagates forward
static void ApplyJoins()
{
	for (CurveNode* n = g_curves.Head(); n; n = n->next)
	{
		if (n->prev && n->curve.continuity >= 0)
			Bezier::JoinToPrevious(n->prev->curve.controlPoints, n->curve.controlPoints, n->curve.continuity);
		if (n->curve.closure >= 0)
			Bezier::Close(n->curve.controlPoints, n->curve.closure);
	}
}

// Center of the drawing area (the screen minus the sidebar), in world space
static glm::vec2 CanvasCenterWorld()
{
	ImVec2 size = ImGui::GetIO().DisplaySize;
	return g_camera.ScreenToWorld({ (kSidebarWidth + size.x) * 0.5f, (size.y - kStatusBarHeight) * 0.5f });
}

// Point 10 demo: 8 cubic curves joined C2, centered on the canvas
static void CreateC2Demo()
{
	glm::vec2 center = CanvasCenterWorld();
	float w = 120.0f / g_camera.zoom, amp = 80.0f / g_camera.zoom;

	for (int k = 0; k < 8; ++k) {
		CurveNode* node = g_curves.PushBack();
		float x0 = center.x + (k - 4) * w;
		for (int i = 0; i <= 3; ++i) {
			float x = x0 + i * w / 3.0f;
			node->curve.controlPoints.push_back({ x, center.y + amp * std::sin(x / w * 1.7f) });
		}
		if (k > 0) node->curve.continuity = 2;
		g_selected = node;
	}
	g_selectedPoints.clear();
	ApplyJoins();
}

static bool WindowIsValid()
{
	return g_clipWindow.size() >= 3 && Polygon2D::IsConvex(g_clipWindow);
}

static void SetDefaultWindow()
{
	ImVec2 size = ImGui::GetIO().DisplaySize;
	glm::vec2 half = glm::vec2((size.x - kSidebarWidth) * 0.25f, size.y * 0.25f) / g_camera.zoom;
	glm::vec2 a = CanvasCenterWorld() - half, b = CanvasCenterWorld() + half;
	g_clipWindow = { a, { b.x, a.y }, b, { a.x, b.y } };
}

static bool HasGizmo()
{
	return g_showGizmo && g_selected && !g_selected->curve.controlPoints.empty();
}

static Box CurrentBox()
{
	float pixel = 1.0f / g_camera.zoom;
	return Gizmo::ComputeBox(g_selected->curve.controlPoints, kGizmoPadding * pixel);
}

static void AddPoint(glm::vec2 world)
{
	if (!g_selected) g_selected = g_curves.PushBack();
	g_selected->curve.controlPoints.push_back(world);
	g_selectedPoints.clear();
}

static void OnMouseButton(GLFWwindow* window, int button, int action, int mods)
{
	glm::vec2 screen = MouseScreen(window);
	glm::vec2 world = g_camera.ScreenToWorld(screen);
	float pixel = 1.0f / g_camera.zoom;

	// Releases are always handled, even over the panel, so a drag never gets stuck
	if (action == GLFW_RELEASE) {
		if (button == GLFW_MOUSE_BUTTON_RIGHT) return;
		if (button == GLFW_MOUSE_BUTTON_LEFT && !g_moved &&
			(g_action == DragAction::ClickOrPan || (g_action == DragAction::Gizmo && g_activeHandle == GizmoHandle::Body)))
			AddPoint(g_startWorld);   // it was a click, not a drag
		g_action = DragAction::None;
		g_activeHandle = GizmoHandle::None;
		return;
	}

	if (ImGui::GetIO().WantCaptureMouse) return;

	if (g_editWindow) {
		if (button == GLFW_MOUSE_BUTTON_LEFT) g_clipWindow.push_back(world);
		if (button == GLFW_MOUSE_BUTTON_RIGHT && !g_clipWindow.empty()) g_clipWindow.pop_back();
		return;
	}

	g_pressScreen = g_lastScreen = screen;
	g_startWorld = world;
	g_moved = false;

	if (button == GLFW_MOUSE_BUTTON_MIDDLE) {
		g_action = DragAction::Pan;
		return;
	}

	int hit = g_selected ? FindPointAt(g_selected->curve.controlPoints, world, kPickRadius * pixel) : -1;

	if (button == GLFW_MOUSE_BUTTON_RIGHT) {
		if (hit >= 0) {
			g_selectedPoints = { hit };
			DeleteSelectedPoints();
		}
		return;
	}

	if (button != GLFW_MOUSE_BUTTON_LEFT) return;

	// 1) Gizmo handles first, they sit outside the curve
	GizmoHandle handle = HasGizmo() ? Gizmo::HitTest(CurrentBox(), world, pixel) : GizmoHandle::None;
	if (handle != GizmoHandle::None && handle != GizmoHandle::Body) {
		g_action = DragAction::Gizmo;
		g_activeHandle = handle;
		g_startBox = CurrentBox();
		g_originalPoints = g_selected->curve.controlPoints;
		return;
	}

	// 2) Control points: select / multi-select, then drag
	if (hit >= 0) {
		auto it = std::find(g_selectedPoints.begin(), g_selectedPoints.end(), hit);
		if (mods & GLFW_MOD_CONTROL) {
			if (it != g_selectedPoints.end()) g_selectedPoints.erase(it);
			else                              g_selectedPoints.push_back(hit);
			return;
		}
		if (it == g_selectedPoints.end()) g_selectedPoints = { hit };
		g_action = DragAction::MovePoints;
		return;
	}

	// 3) Inside the box: drag = move the whole curve, click = add a point
	if (handle == GizmoHandle::Body) {
		g_action = DragAction::Gizmo;
		g_activeHandle = GizmoHandle::Body;
		g_startBox = CurrentBox();
		g_originalPoints = g_selected->curve.controlPoints;
		return;
	}

	// 4) Empty space: drag = pan the view, click = add a point
	g_action = DragAction::ClickOrPan;
}

static void OnCursorPos(GLFWwindow* window, double x, double y)
{
	glm::vec2 screen((float)x, (float)y);
	glm::vec2 world = g_camera.ScreenToWorld(screen);

	if (glm::length(screen - g_pressScreen) > kDragThreshold) g_moved = true;

	switch (g_action) {
	case DragAction::ClickOrPan:
		if (g_moved) g_action = DragAction::Pan;
		break;

	case DragAction::Pan:
		g_camera.pan += screen - g_lastScreen;
		break;

	case DragAction::MovePoints:
		if (g_selected) {
			glm::vec2 delta = (screen - g_lastScreen) / g_camera.zoom;   // screen pixels -> world units
			for (int i : g_selectedPoints)
				g_selected->curve.controlPoints[i] += delta;
		}
		break;

	case DragAction::Gizmo:
		if (g_activeHandle == GizmoHandle::Body && !g_moved) break;
		if (g_selected && g_selected->curve.controlPoints.size() == g_originalPoints.size()) {
			bool uniform = glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS;
			// Always restart from the original points: no error accumulation from frame to frame
			g_selected->curve.controlPoints = g_originalPoints;
			Transform2D::Apply(Gizmo::BuildTransform(g_activeHandle, g_startBox, g_startWorld, world, uniform),
				g_selected->curve.controlPoints);
		}
		break;

	default:
		break;
	}

	g_lastScreen = screen;
}

static void OnScroll(GLFWwindow* window, double xoffset, double yoffset)
{
	if (ImGui::GetIO().WantCaptureMouse) return;
	g_camera.ZoomAt(MouseScreen(window), std::pow(1.1f, (float)yoffset));
}

static void SelectCurve(CurveNode* node)
{
	g_selected = node;
	g_selectedPoints.clear();   // point indices belong to the previous curve
}

static void DeleteSelectedCurve()
{
	if (!g_selected) return;
	CurveNode* toDelete = g_selected;
	SelectCurve(toDelete->next ? toDelete->next : toDelete->prev);   // pick the new selection BEFORE Remove
	g_curves.Remove(toDelete);
}

static void OnKey(GLFWwindow* window, int key, int scancode, int action, int mods)
{
	if (action != GLFW_PRESS || ImGui::GetIO().WantCaptureKeyboard) return;
	switch (key) {
	case GLFW_KEY_DELETE:   DeleteSelectedPoints(); break;
	case GLFW_KEY_ESCAPE:   if (g_editWindow) g_editWindow = false; else g_selectedPoints.clear(); break;
	case GLFW_KEY_ENTER:
	case GLFW_KEY_KP_ENTER: g_editWindow = false; break;
	case GLFW_KEY_HOME:     g_camera = Camera2D(); break;
	}
}

// Character keys: layout independent, so '+' and '-' work on an AZERTY keyboard
static void OnChar(GLFWwindow* window, unsigned int codepoint)
{
	if (ImGui::GetIO().WantCaptureKeyboard) return;   // typing into an ImGui field

	switch (codepoint) {
	case '+': g_numPoints += 10; break;                               // smaller step: smoother curve
	case '-': g_numPoints = std::max(2, g_numPoints - 10); break;     // bigger step: at least 2 points
	case 'd': case 'D': DuplicateSelectedPoints(); break;
	case 'n': case 'N': SelectCurve(g_curves.PushBack()); break;
	}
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

// Picks the cursor from what is being dragged, or from what is under the mouse
static void UpdateCursor(GLFWwindow* window, GizmoHandle hovered, bool overPoint)
{
	CursorType type;
	switch (g_action) {
	case DragAction::ClickOrPan:
	case DragAction::Pan:        type = CursorType::Move; break;
	case DragAction::MovePoints: type = CursorType::Move; break;
	case DragAction::Gizmo:      type = CursorForHandle(g_activeHandle); break;
	default:
		if (ImGui::GetIO().WantCaptureMouse) type = CursorType::Arrow;
		else if (g_editWindow)               type = CursorType::Crosshair;
		else if (overPoint)                  type = CursorType::Pointer;
		else                                 type = CursorForHandle(hovered);
		break;
	}
	g_cursors.Set(window, type);
}

static void HelpMarker(const char* text)
{
	ImGui::SameLine();
	ImGui::TextDisabled("(?)");
	ImGui::SetItemTooltip("%s", text);
}

static void DrawExactTransform()
{
	static glm::vec2 translate(50.0f, 0.0f);
	static float     angleDeg = 15.0f;
	static glm::vec2 scale(1.2f, 1.2f);
	static glm::vec2 shear(0.2f, 0.0f);

	auto& ctrl = g_selected->curve.controlPoints;
	glm::vec2 pivot = Transform2D::Centroid(ctrl);
	glm::mat3 m(1.0f);
	bool apply = false;

	ImGui::PushItemWidth(150.0f);
	ImGui::DragFloat2("##t", &translate.x, 1.0f);   ImGui::SameLine();
	if (ImGui::Button("Translate", ImVec2(-FLT_MIN, 0))) { m = Transform2D::Translation(translate); apply = true; }
	ImGui::DragFloat("##r", &angleDeg, 0.5f, -360.0f, 360.0f, "%.1f deg"); ImGui::SameLine();
	if (ImGui::Button("Rotate", ImVec2(-FLT_MIN, 0))) { m = Transform2D::AroundPivot(Transform2D::Rotation(glm::radians(angleDeg)), pivot); apply = true; }
	ImGui::DragFloat2("##s", &scale.x, 0.01f);      ImGui::SameLine();
	if (ImGui::Button("Scale", ImVec2(-FLT_MIN, 0))) { m = Transform2D::AroundPivot(Transform2D::Scale(scale), pivot); apply = true; }
	ImGui::DragFloat2("##sh", &shear.x, 0.01f);     ImGui::SameLine();
	if (ImGui::Button("Shear", ImVec2(-FLT_MIN, 0))) { m = Transform2D::AroundPivot(Transform2D::Shear(shear.x, shear.y), pivot); apply = true; }
	ImGui::PopItemWidth();

	if (apply) Transform2D::Apply(m, ctrl);
	ImGui::TextDisabled("Rotate / scale / shear around the curve center");
}

static void DrawCurvesSection()
{
	ImGui::SeparatorText("Curves");
	if (ImGui::Button("New (N)")) SelectCurve(g_curves.PushBack());
	ImGui::SameLine();
	ImGui::BeginDisabled(!g_selected);
	if (ImGui::Button("Delete")) DeleteSelectedCurve();
	ImGui::EndDisabled();
	ImGui::SameLine();
	ImGui::BeginDisabled(g_curves.Size() == 0);
	if (ImGui::Button("Clear all")) ImGui::OpenPopup("Clear all?");
	ImGui::EndDisabled();

	if (ImGui::BeginPopupModal("Clear all?", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
		ImGui::Text("Delete all %d curves?", g_curves.Size());
		if (ImGui::Button("Delete all")) {
			g_curves.Clear();
			SelectCurve(nullptr);
			ImGui::CloseCurrentPopup();
		}
		ImGui::SameLine();
		if (ImGui::Button("Cancel")) ImGui::CloseCurrentPopup();
		ImGui::EndPopup();
	}

	if (g_curves.Size() == 0) {
		ImGui::TextDisabled("Click in the canvas to start a curve");
		return;
	}

	int rows = std::min(g_curves.Size(), 6);
	if (ImGui::BeginListBox("##curves", ImVec2(-FLT_MIN, (rows + 0.25f) * ImGui::GetTextLineHeightWithSpacing()))) {
		int index = 0;
		for (CurveNode* n = g_curves.Head(); n; n = n->next, ++index) {
			const BezierCurve& c = n->curve;
			char label[96];
			int len = std::snprintf(label, sizeof(label), "Curve %d  -  %d pts", index, (int)c.controlPoints.size());
			if (c.closure >= 0) len += std::snprintf(label + len, sizeof(label) - len, ", closed");
			if (c.continuity >= 0 && n->prev) std::snprintf(label + len, sizeof(label) - len, ", joined C%d", c.continuity);

			ImGui::PushID(index);
			if (ImGui::Selectable(label, n == g_selected)) SelectCurve(n);
			ImGui::PopID();
		}
		ImGui::EndListBox();
	}
}

static void DrawSelectedCurveSection()
{
	if (!g_selected) return;
	BezierCurve& c = g_selected->curve;

	ImGui::SeparatorText("Selected curve");
	ImGui::Text("%d control points, %d selected", (int)c.controlPoints.size(), (int)g_selectedPoints.size());

	ImGui::BeginDisabled(g_selectedPoints.empty());
	if (ImGui::Button("Duplicate (D)")) DuplicateSelectedPoints();
	ImGui::SetItemTooltip("Repeat the selected points: the curve gets closer to them");
	ImGui::SameLine();
	if (ImGui::Button("Delete points (Del)")) DeleteSelectedPoints();
	ImGui::EndDisabled();

	const char* shapes[] = { "Open", "Closed, corner (C0)", "Closed, smooth (C1)", "Closed, smooth (C2)" };
	int shape = c.closure + 1;
	ImGui::BeginDisabled(c.controlPoints.size() < 3);
	if (ImGui::Combo("Shape", &shape, shapes, IM_ARRAYSIZE(shapes))) {
		if (c.closure < 0 && shape > 0) c.controlPoints.push_back(c.controlPoints.front());   // new last point Pn = P0
		c.closure = shape - 1;
	}
	ImGui::EndDisabled();
	HelpMarker("Closed: the last control point is the first one.\nC1 needs 4+ points, C2 needs 6+.");

	const char* joins[] = { "None", "C0 - touch", "C1 - same tangent", "C2 - same curvature" };
	int join = g_selected->prev ? c.continuity + 1 : 0;
	ImGui::BeginDisabled(!g_selected->prev);
	if (ImGui::Combo("Join previous", &join, joins, IM_ARRAYSIZE(joins))) c.continuity = join - 1;
	ImGui::EndDisabled();
	HelpMarker(g_selected->prev
		? "Moves the first points (purple) so this curve continues the previous curve of the list."
		: "The first curve of the list has no previous curve.");

	if (!c.controlPoints.empty() && ImGui::TreeNode("Exact transform")) {
		DrawExactTransform();
		ImGui::TreePop();
	}
}

static void DrawSidebar(double computeMicroseconds)
{
	ImVec2 display = ImGui::GetIO().DisplaySize;
	ImGui::SetNextWindowPos(ImVec2(0, 0));
	ImGui::SetNextWindowSize(ImVec2(kSidebarWidth, display.y - kStatusBarHeight));
	ImGui::Begin("Bezier editor", nullptr,
		ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings);
	ImGui::PushItemWidth(-125.0f);   // widgets fill the width, leaving room for the label and its (?)

	DrawCurvesSection();
	DrawSelectedCurveSection();
	ImGui::Spacing();

	if (ImGui::CollapsingHeader("Display", ImGuiTreeNodeFlags_DefaultOpen)) {
		int method = g_useCasteljau ? 0 : 1;
		if (ImGui::Combo("Method", &method, "De Casteljau\0Direct (Bernstein + Pascal)\0")) g_useCasteljau = (method == 0);
		ImGui::SliderInt("Curve points", &g_numPoints, 2, 2000);
		HelpMarker("+ / - keys: change by 10.\nStep = 1 / (points - 1).");
		ImGui::TextDisabled("Step %.4f  |  computed in %.0f us", 1.0f / (g_numPoints - 1), computeMicroseconds);
		ImGui::Checkbox("Control polygon", &g_showPolygon);
		ImGui::SameLine();
		ImGui::Checkbox("Transform box", &g_showGizmo);
	}

	if (ImGui::CollapsingHeader("Clipping and filling")) {
		ImGui::TextDisabled("Applies to closed curves (see Shape)");
		ImGui::Checkbox("Fill (scanline)", &g_fillEnabled);
		ImGui::SameLine();
		if (ImGui::Checkbox("Clip", &g_clipEnabled) && g_clipEnabled && g_clipWindow.empty()) SetDefaultWindow();
		if (ImGui::Button(g_editWindow ? "Done (Enter)" : "Draw window")) {
			g_editWindow = !g_editWindow;
			if (g_editWindow) { g_clipWindow.clear(); g_clipEnabled = true; }
		}
		ImGui::SameLine();
		if (ImGui::Button("Default window")) { SetDefaultWindow(); g_clipEnabled = true; g_editWindow = false; }
		if ((g_clipEnabled || g_editWindow) && !WindowIsValid())
			ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.35f, 1.0f), "The window must be convex (3+ vertices)");
	}

	if (ImGui::CollapsingHeader("Convex hulls and intersections")) {
		ImGui::Checkbox("Show convex hulls (Jarvis)", &g_showHulls);
		ImGui::Checkbox("Intersections with selected", &g_showIntersections);
		if (g_showIntersections) {
			if (g_selected) ImGui::Text("%d hulls overlap, %d intersection points", g_hullOverlaps, (int)g_intersections.size());
			else            ImGui::TextDisabled("Select a curve first");
		}
	}

	if (ImGui::CollapsingHeader("Demos")) {
		if (ImGui::Button("8 cubic curves joined C2", ImVec2(-FLT_MIN, 0))) CreateC2Demo();
		ImGui::TextWrapped("Move the last point of one curve: every following curve moves too (no local control).");
	}

	if (ImGui::CollapsingHeader("Controls")) {
		if (ImGui::BeginTable("controls", 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp)) {
			const char* rows[][2] = {
				{ "Click empty space", "Add a point" },
				{ "Drag empty space", "Pan the view" },
				{ "Wheel", "Zoom on the cursor" },
				{ "Drag a point", "Move it" },
				{ "Ctrl + click", "Select several points" },
				{ "Right click a point", "Delete it" },
				{ "Del / D", "Delete / duplicate selected" },
				{ "+ / -", "More / fewer curve points" },
				{ "N", "New curve" },
				{ "Esc", "Deselect points" },
				{ "Home", "Reset the view" },
			};
			for (auto& r : rows) {
				ImGui::TableNextRow();
				ImGui::TableNextColumn(); ImGui::TextUnformatted(r[0]);
				ImGui::TableNextColumn(); ImGui::TextDisabled("%s", r[1]);
			}
			ImGui::EndTable();
		}
	}

	ImGui::PopItemWidth();
	ImGui::End();
}

// One line telling what the mouse will do right now
static const char* ContextHint(GizmoHandle hovered, bool overPoint)
{
	if (g_editWindow) return "Clipping window: click to add a vertex  |  right click: undo  |  Enter: done";

	switch (g_action) {
	case DragAction::ClickOrPan:
	case DragAction::Pan:        return "Panning the view";
	case DragAction::MovePoints: return "Moving the selected points";
	case DragAction::Gizmo:      hovered = g_activeHandle; break;
	default:
		if (ImGui::GetIO().WantCaptureMouse) return "";
		if (overPoint) return "Drag: move  |  Ctrl+click: multi-select  |  right click: delete  |  D: duplicate";
		break;
	}

	switch (hovered) {
	case GizmoHandle::Body:        return "Drag: move the curve  |  click: add a point";
	case GizmoHandle::Rotate:      return "Drag: rotate around the center";
	case GizmoHandle::ScaleTL: case GizmoHandle::ScaleTR:
	case GizmoHandle::ScaleBL: case GizmoHandle::ScaleBR:
		return "Drag: scale from the opposite corner  |  Shift: keep proportions";
	case GizmoHandle::ShearTop: case GizmoHandle::ShearBottom:
	case GizmoHandle::ShearLeft: case GizmoHandle::ShearRight:
		return "Drag: shear (the opposite edge stays fixed)";
	default:
		return g_selected ? "Click: add a point to the selected curve  |  drag: pan  |  wheel: zoom"
		                  : "Click: start a new curve  |  drag: pan  |  wheel: zoom";
	}
}

static void DrawStatusBar(const char* hint, double computeMicroseconds)
{
	ImVec2 display = ImGui::GetIO().DisplaySize;
	ImGui::SetNextWindowPos(ImVec2(0, display.y - kStatusBarHeight));
	ImGui::SetNextWindowSize(ImVec2(display.x, kStatusBarHeight));
	ImGui::Begin("##status", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove |
		ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav);

	ImGui::TextUnformatted(hint);

	char right[96];
	std::snprintf(right, sizeof(right), "%d curves   |   zoom %.0f%%   |   %.0f us",
		g_curves.Size(), g_camera.zoom * 100.0f, computeMicroseconds);
	ImGui::SameLine(display.x - ImGui::CalcTextSize(right).x - 12.0f);
	ImGui::TextDisabled("%s", right);

	ImGui::End();
}

int main() {
	if (!glfwInit()) {
		return -1;
	}

	glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
	glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
	glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);

	GLFWwindow* window = glfwCreateWindow(1280, 720, "Bezier editor", nullptr, nullptr);
	if (!window) {
		glfwTerminate();
		return -1;
	}
	glfwMakeContextCurrent(window);
	glfwSwapInterval(1);

	if (!gladLoadGLLoader((GLADloadproc)glfwGetProcAddress)) {
		glfwTerminate();
		return -1;
	}

	// Our callbacks must be set BEFORE ImGui: ImGui then chains them after its own
	glfwSetMouseButtonCallback(window, OnMouseButton);
	glfwSetCharCallback(window, OnChar);
	glfwSetCursorPosCallback(window, OnCursorPos);
	glfwSetScrollCallback(window, OnScroll);
	glfwSetKeyCallback(window, OnKey);

	IMGUI_CHECKVERSION();
	ImGui::CreateContext();
	ImGui::GetIO().ConfigFlags |= ImGuiConfigFlags_NoMouseCursorChange;   // we choose the cursor ourselves
	ImGui::StyleColorsDark();
	ImGuiStyle& style = ImGui::GetStyle();
	style.FrameRounding = 4.0f;
	style.GrabRounding = 4.0f;
	style.WindowRounding = 0.0f;
	style.FramePadding = ImVec2(8.0f, 4.0f);
	style.ItemSpacing = ImVec2(8.0f, 6.0f);
	ImGui_ImplGlfw_InitForOpenGL(window, true);
	ImGui_ImplOpenGL3_Init("#version 330");

	g_cursors.Init();

	LineRenderer renderer;
	if (!renderer.Init()) return -1;

	while (!glfwWindowShouldClose(window)) {
		glfwPollEvents();

		ImGui_ImplOpenGL3_NewFrame();
		ImGui_ImplGlfw_NewFrame();
		ImGui::NewFrame();

		glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
		glClear(GL_COLOR_BUFFER_BIT);

		ApplyJoins();
		double totalUs = 0.0;
		float pixel = 1.0f / g_camera.zoom;

		// Bonus: test the selected curve against every other curve
		g_intersections.clear();
		g_hullOverlaps = 0;
		if (g_showIntersections && g_selected && g_selected->curve.controlPoints.size() >= 2) {
			const auto& a = g_selected->curve.controlPoints;
			std::vector<glm::vec2> hullA = Polygon2D::ConvexHullJarvis(a);
			for (CurveNode* n = g_curves.Head(); n; n = n->next) {
				const auto& b = n->curve.controlPoints;
				if (n == g_selected || b.size() < 2) continue;
				if (!Polygon2D::ConvexPolygonsIntersect(hullA, Polygon2D::ConvexHullJarvis(b))) continue;
				++g_hullOverlaps;   // hulls overlap: the curves MAY intersect, subdivide to find out
				for (glm::vec2 p : Bezier::Intersect(a, b, 0.5f * pixel)) g_intersections.push_back(p);
			}
		}

		// What is under the mouse (for the cursor and the handle highlight)
		glm::vec2 mouseWorld = g_camera.ScreenToWorld(MouseScreen(window));
		GizmoHandle hovered = HasGizmo() ? Gizmo::HitTest(CurrentBox(), mouseWorld, pixel) : GizmoHandle::None;
		bool overPoint = g_selected && FindPointAt(g_selected->curve.controlPoints, mouseWorld, kPickRadius * pixel) >= 0;
		UpdateCursor(window, hovered, overPoint);

		int fbW, fbH, winW, winH;
		glfwGetFramebufferSize(window, &fbW, &fbH);
		glfwGetWindowSize(window, &winW, &winH);
		if (winW > 0 && winH > 0) {                              // window minimized: skip
			glViewport(0, 0, fbW, fbH);
			// Projection: pixels -> OpenGL screen space (Y down like the mouse); view: world -> pixels
			renderer.SetProjection(glm::ortho(0.0f, (float)winW, (float)winH, 0.0f) * g_camera.ViewMatrix());

			for (CurveNode* n = g_curves.Head(); n; n = n->next) {
				const auto& ctrl = n->curve.controlPoints;
				bool isSelected = (n == g_selected);

				auto t0 = std::chrono::high_resolution_clock::now();
				auto curve = g_useCasteljau
					? Bezier::computeCasteljauCurve(ctrl, g_numPoints)
					: Bezier::computeBezierCurve(ctrl, g_numPoints);
				auto t1 = std::chrono::high_resolution_clock::now();
				totalUs += std::chrono::duration<double, std::micro>(t1 - t0).count();

				// Closed curve: the sampled curve is a polygon that can be clipped and filled
				bool closed = n->curve.closure >= 0 && curve.size() >= 3;
				bool clipped = closed && g_clipEnabled && WindowIsValid();
				std::vector<glm::vec2> polygon;
				if (closed) {
					polygon.assign(curve.begin(), curve.end() - 1);   // last point == first point
					if (clipped) polygon = Polygon2D::ClipSutherlandHodgman(polygon, g_clipWindow);
					if (g_fillEnabled)
						renderer.Draw(Polygon2D::ScanlineFill(polygon, pixel), GL_LINES,
							isSelected ? glm::vec3(0.1f, 0.3f, 0.45f) : glm::vec3(0.08f, 0.18f, 0.25f));
				}

				// Only the selected curve shows its control polygon
				if (isSelected && g_showPolygon) {
					renderer.Draw(ctrl, GL_LINE_STRIP, { 0.5f, 0.5f, 0.5f });
					renderer.Draw(ctrl, GL_POINTS, { 1.0f, 0.8f, 0.2f });

					std::vector<glm::vec2> picked;
					for (int i : g_selectedPoints) picked.push_back(ctrl[i]);
					renderer.Draw(picked, GL_POINTS, { 1.0f, 0.2f, 0.2f });   // selected points in red

					if (n->prev && n->curve.continuity >= 0) {
						int forced = std::min((int)ctrl.size(), n->curve.continuity + 1);
						std::vector<glm::vec2> joined(ctrl.begin(), ctrl.begin() + forced);
						renderer.Draw(joined, GL_POINTS, { 0.8f, 0.3f, 1.0f });   // points set by the join in purple
					}

					// Label repeated points with their multiplicity ("x2", "x3"...)
					for (int i = 0; i < (int)ctrl.size(); ++i) {
						bool firstOccurrence = true;
						int count = 0;
						for (int j = 0; j < (int)ctrl.size(); ++j) {
							if (ctrl[j] != ctrl[i]) continue;
							if (j < i) firstOccurrence = false;
							++count;
						}
						if (count > 1 && firstOccurrence) {
							glm::vec2 sp = g_camera.WorldToScreen(ctrl[i]) + glm::vec2(8.0f, -18.0f);
							std::string label = "x" + std::to_string(count);
							ImGui::GetBackgroundDrawList()->AddText(ImVec2(sp.x, sp.y), IM_COL32(255, 200, 50, 255), label.c_str());
						}
					}
				}
				glm::vec3 curveColor = isSelected ? glm::vec3(0.2f, 0.8f, 1.0f) : glm::vec3(0.25f, 0.4f, 0.5f);
				if (clipped) {
					renderer.Draw(curve, GL_LINE_STRIP, { 0.2f, 0.2f, 0.25f });   // part outside the window, dimmed
					renderer.Draw(polygon, GL_LINE_LOOP, curveColor);
				}
				else {
					renderer.Draw(curve, GL_LINE_STRIP, curveColor);
				}
			}

			if (g_showHulls) {
				for (CurveNode* n = g_curves.Head(); n; n = n->next)
					renderer.Draw(Polygon2D::ConvexHullJarvis(n->curve.controlPoints), GL_LINE_LOOP,
						n == g_selected ? glm::vec3(1.0f, 0.55f, 0.2f) : glm::vec3(0.55f, 0.35f, 0.15f));
			}
			renderer.Draw(g_intersections, GL_POINTS, { 1.0f, 1.0f, 1.0f });   // intersection points in white

			if (g_clipEnabled || g_editWindow) {
				glm::vec3 windowColor = WindowIsValid() ? glm::vec3(0.3f, 0.9f, 0.4f) : glm::vec3(1.0f, 0.4f, 0.3f);
				renderer.Draw(g_clipWindow, g_editWindow ? GL_LINE_STRIP : GL_LINE_LOOP, windowColor);
				renderer.Draw(g_clipWindow, GL_POINTS, windowColor);
			}

			if (HasGizmo()) {
				Box box = CurrentBox();
				std::vector<glm::vec2> frame, handles, highlight;
				Gizmo::AppendFrame(box, pixel, frame);
				for (int h = (int)GizmoHandle::Rotate; h <= (int)GizmoHandle::ShearRight; ++h)
					Gizmo::AppendHandle((GizmoHandle)h, box, pixel, handles);
				GizmoHandle lit = g_action == DragAction::Gizmo ? g_activeHandle : hovered;
				Gizmo::AppendHandle(lit, box, pixel, highlight);

				renderer.Draw(frame, GL_LINES, { 0.35f, 0.45f, 0.6f });
				renderer.Draw(handles, GL_LINES, { 0.9f, 0.9f, 0.9f });
				renderer.Draw(highlight, GL_LINES, { 1.0f, 0.8f, 0.2f });   // hovered / dragged handle
			}
		}

		DrawSidebar(totalUs);
		DrawStatusBar(ContextHint(hovered, overPoint), totalUs);
		ImGui::Render();
		ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());   // UI drawn last, on top of the curves

		glfwSwapBuffers(window);
	}

	renderer.Shutdown();
	g_cursors.Shutdown();
	ImGui_ImplOpenGL3_Shutdown();
	ImGui_ImplGlfw_Shutdown();
	ImGui::DestroyContext();

	glfwDestroyWindow(window);
	glfwTerminate();
	return 0;
}
