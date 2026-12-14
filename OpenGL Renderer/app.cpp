#include <glad/glad.h>
#include <glfw/glfw3.h>
#include <vector>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>
#include <functional>
#include <cstdio>
#include <cstring>
#include <memory>
#include <glm/gtc/matrix_transform.hpp>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include "LineRenderer.h"
#include "Camera2D.h"
#include "Cursors.h"
#include "Gizmo.h"
#include "NurbsCurve.h"
#include "BSplineCurve.h"
#include "Bezier.h"
#include "Conics.h"
#include "CurveList.h"
#include "Transform2D.h"
#include "Polygon2D.h"

static CurveList  g_curves;                        // every curve (doubly linked list)
static CurveNode* g_selected = nullptr;            // curve being edited (nullptr = none)
static CurveKind  g_newCurveKind = CurveKind::BSpline;
static int        g_numPoints = 150;               // sampled curve points (step = (tMax - tMin) / (numPoints - 1))
static BezierEvalMethod g_bezierMethod = BezierEvalMethod::Casteljau;
static bool       g_showPolygon = true;            // show control polygon and control points
static bool       g_showGizmo = true;              // show the transform box around the selected curve
static bool       g_useLocalUpdate = true;         // bonus: recompute only the p+1 affected spans on point move
static bool       g_highlightLocalSpans = true;    // draw the recomputed p+1 spans in green
static bool       g_showBasisPlot = false;         // plot Cox-de-Boor basis functions B_{i,p}(t)
static std::vector<int> g_selectedPoints;          // indices of selected control points in the selected curve
static std::vector<glm::vec2> g_clipWindow;        // convex clipping window (world space)
static bool       g_editWindow = false;            // clicks add window vertices instead of curve points
static bool       g_clipEnabled = false;
static bool       g_fillEnabled = false;
static bool       g_showHulls = false;             // bonus Part 1: Jarvis convex hull of each control polygon
static bool       g_showIntersections = false;     // bonus Part 1: intersections between Bezier curves
static std::vector<glm::vec2> g_intersections;
static int        g_hullOverlaps = 0;

// Knot vector text editor state
static char        g_knotBuffer[1024] = "";
static CurveNode*  g_knotBufferCurve = nullptr;
static std::string g_knotBufferSnapshot;
static std::string g_knotError;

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
static const float kSidebarWidth = 350.0f;
static const float kStatusBarHeight = 28.0f;
static const float kPi = 3.14159265358979323846f;

static BezierCurve* AsBezier(CurveNode* node)
{
	if (!node || !node->curve) return nullptr;
	return dynamic_cast<BezierCurve*>(node->curve.get());
}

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

static void SyncKnotEditorBuffer(bool force = false)
{
	if (!g_selected || !g_selected->curve) {
		g_knotBuffer[0] = '\0';
		g_knotBufferCurve = nullptr;
		g_knotBufferSnapshot.clear();
		g_knotError.clear();
		return;
	}
	g_selected->curve->SyncParameters();
	std::string formatted = g_selected->curve->FormatKnotString();
	if (force || g_knotBufferCurve != g_selected || formatted != g_knotBufferSnapshot) {
		std::snprintf(g_knotBuffer, sizeof(g_knotBuffer), "%s", formatted.c_str());
		g_knotBufferCurve = g_selected;
		g_knotBufferSnapshot = formatted;
		g_knotError.clear();
	}
}

static void SelectCurve(CurveNode* node)
{
	g_selected = node;
	g_selectedPoints.clear();   // point indices belong to the previous curve
	SyncKnotEditorBuffer(true);
}

static CurveNode* CreateCurveOfKind(CurveKind kind)
{
	switch (kind) {
	case CurveKind::Bezier:  return g_curves.PushBackBezier();
	case CurveKind::BSpline: return g_curves.PushBackBSpline(3, KnotMode::Uniform);
	case CurveKind::Nurbs:   return g_curves.PushBackNurbs(3, KnotMode::Clamped);
	}
	return g_curves.PushBackBezier();
}

static void DeleteSelectedPoints()
{
	if (!g_selected || !g_selected->curve) return;
	// Erase from the highest index down, otherwise erasing shifts the remaining indices
	std::sort(g_selectedPoints.begin(), g_selectedPoints.end(), std::greater<int>());
	for (int i : g_selectedPoints)
		g_selected->curve->RemoveControlPoint(i);

	g_selectedPoints.clear();
	SyncKnotEditorBuffer(true);
}

// Inserts a copy of every selected point right after it (Part 1.8 & Part 2.3 multiplicity)
static void DuplicateSelectedPoints()
{
	if (!g_selected || !g_selected->curve || g_selectedPoints.empty()) return;

	std::vector<int> sorted = g_selectedPoints;
	std::sort(sorted.begin(), sorted.end(), std::greater<int>());
	for (int i : sorted)
		g_selected->curve->DuplicateControlPoint(i);

	// Each original point moved right by the number of copies inserted before it
	for (int& i : g_selectedPoints)
		i += (int)std::count_if(sorted.begin(), sorted.end(), [&](int j) { return j < i; });

	SyncKnotEditorBuffer(true);
}

// Re-applies every C0/C1/C2 join on Bezier curves, from first to last
static void ApplyJoins()
{
	for (CurveNode* n = g_curves.Head(); n; n = n->next)
	{
		BezierCurve* bc = AsBezier(n);
		if (!bc) continue;

		std::vector<glm::vec2> before = bc->controlPoints;
		BezierCurve* prevBc = AsBezier(n->prev);
		if (prevBc && bc->continuity >= 0)
			Bezier::JoinToPrevious(prevBc->controlPoints, bc->controlPoints, bc->continuity);
		if (bc->closure >= 0)
			Bezier::Close(bc->controlPoints, bc->closure);

		if (bc->controlPoints != before) {
			bc->InvalidateCache();
			bc->SyncParameters();
		}
	}
}

// Center of the drawing area (the screen minus the sidebar), in world space
static glm::vec2 CanvasCenterWorld()
{
	ImVec2 size = ImGui::GetIO().DisplaySize;
	return g_camera.ScreenToWorld({ (kSidebarWidth + size.x) * 0.5f, (size.y - kStatusBarHeight) * 0.5f });
}

// Part 1.10 demo: 8 cubic Bezier curves joined C2 (shows lack of local control)
static void CreateC2Demo()
{
	glm::vec2 center = CanvasCenterWorld();
	float w = 120.0f / g_camera.zoom, amp = 80.0f / g_camera.zoom;

	for (int k = 0; k < 8; ++k) {
		CurveNode* node = g_curves.PushBackBezier();
		auto* bc = static_cast<BezierCurve*>(node->curve.get());
		float x0 = center.x + (k - 4) * w;
		for (int i = 0; i <= 3; ++i) {
			float x = x0 + i * w / 3.0f;
			bc->AddControlPoint({ x, center.y + amp * std::sin(x / w * 1.7f) });
		}
		if (k > 0) bc->continuity = 2;
		SelectCurve(node);
	}
	ApplyJoins();
}

// Part 2.4 + Bonus demo: 20-point cubic B-Spline for verifying local control
static void CreateLocalControlDemo()
{
	glm::vec2 center = CanvasCenterWorld();
	float totalW = 780.0f / g_camera.zoom;
	float amp = 110.0f / g_camera.zoom;

	CurveNode* node = g_curves.PushBackBSpline(3, KnotMode::Clamped);
	node->curve->label = "Local control (20 pts)";
	for (int i = 0; i < 20; ++i) {
		float u = static_cast<float>(i) / 19.0f;
		float x = center.x + (u - 0.5f) * totalW;
		float y = center.y + amp * std::sin(u * 3.0f * kPi) * (0.6f + 0.4f * std::cos(u * kPi));
		node->curve->AddControlPoint({ x, y });
	}
	SelectCurve(node);
}

// Part 2.1c demo: compare Uniform vs Non-Uniform knot vectors on identical control points
static void CreateUniformVsNonUniformDemo()
{
	glm::vec2 center = CanvasCenterWorld();
	float totalW = 540.0f / g_camera.zoom;
	float amp = 110.0f / g_camera.zoom;

	std::vector<glm::vec2> pts;
	const int M = 8;
	for (int i = 0; i < M; ++i) {
		float u = static_cast<float>(i) / (M - 1);
		float x = center.x + (u - 0.5f) * totalW;
		float y = center.y + ((i % 2 == 0) ? -amp : amp) * 0.65f;
		pts.push_back({ x, y });
	}

	CurveNode* nUniform = g_curves.PushBackBSpline(3, KnotMode::Uniform);
	nUniform->curve->label = "Cubic Uniform";
	for (auto p : pts) nUniform->curve->AddControlPoint(p + glm::vec2(0.0f, -70.0f / g_camera.zoom));

	CurveNode* nNonUnif = g_curves.PushBackBSpline(3, KnotMode::Custom);
	nNonUnif->curve->label = "Cubic Non-Uniform";
	for (auto p : pts) nNonUnif->curve->AddControlPoint(p + glm::vec2(0.0f, 70.0f / g_camera.zoom));
	nNonUnif->curve->SetCustomKnots(NurbsCurve::MakeNonUniformKnots(M, 3));

	SelectCurve(nNonUnif);
}

// Part 2.1c + 2.3 demo: clamped cubic B-Spline interpolating endpoints AND an interior point (knot mult p)
static void CreateInterpolationDemo()
{
	glm::vec2 center = CanvasCenterWorld();
	float totalW = 560.0f / g_camera.zoom;
	float amp = 120.0f / g_camera.zoom;

	CurveNode* node = g_curves.PushBackBSpline(3, KnotMode::Clamped);
	node->curve->label = "Interp. P3 (mult p=3)";
	const int M = 7;
	for (int i = 0; i < M; ++i) {
		float u = static_cast<float>(i) / (M - 1);
		float x = center.x + (u - 0.5f) * totalW;
		float y = center.y + ((i == 3) ? -amp : ((i % 2 == 0) ? amp * 0.45f : -amp * 0.2f));
		node->curve->AddControlPoint({ x, y });
	}
	node->curve->InterpolatePointByKnot(3);
	SelectCurve(node);
}

// Part 2.7 demo: all 4 exact NURBS conics arranged on the canvas
static void CreateAllConicsDemo()
{
	glm::vec2 center = CanvasCenterWorld();
	float dx = 220.0f / g_camera.zoom;
	float dy = 145.0f / g_camera.zoom;
	float s = 1.0f / g_camera.zoom;

	g_curves.PushBack(Conics::CreateCircle(center + glm::vec2(-dx, -dy), 95.0f * s));
	g_curves.PushBack(Conics::CreateEllipse(center + glm::vec2(dx, -dy), 130.0f * s, 75.0f * s, 0.25f));
	g_curves.PushBack(Conics::CreateParabola(center + glm::vec2(-dx, dy + 40.0f * s), 120.0f * s, -130.0f * s));
	g_curves.PushBack(Conics::CreateHyperbolaBranch(center + glm::vec2(dx, dy), 45.0f * s, 60.0f * s, 1.3f, true));
	CurveNode* last = g_curves.PushBack(Conics::CreateHyperbolaBranch(center + glm::vec2(dx, dy), 45.0f * s, 60.0f * s, 1.3f, false));
	SelectCurve(last);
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
	return g_showGizmo && g_selected && g_selected->curve && !g_selected->curve->controlPoints.empty();
}

static Box CurrentBox()
{
	float pixel = 1.0f / g_camera.zoom;
	return Gizmo::ComputeBox(g_selected->curve->controlPoints, kGizmoPadding * pixel);
}

static void AddPoint(glm::vec2 world)
{
	if (!g_selected) SelectCurve(CreateCurveOfKind(g_newCurveKind));
	g_selected->curve->AddControlPoint(world);
	g_selectedPoints.clear();
	SyncKnotEditorBuffer(true);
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

	int hit = (g_selected && g_selected->curve)
		? FindPointAt(g_selected->curve->controlPoints, world, kPickRadius * pixel)
		: -1;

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
		g_originalPoints = g_selected->curve->controlPoints;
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
		g_originalPoints = g_selected->curve->controlPoints;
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
		if (g_selected && g_selected->curve) {
			glm::vec2 delta = (screen - g_lastScreen) / g_camera.zoom;   // screen pixels -> world units
			for (int i : g_selectedPoints)
				g_selected->curve->controlPoints[i] += delta;

			// Bonus (Part 2): recompute ONLY the p+1 modified spans on B-Spline / NURBS
			if (g_useLocalUpdate && g_selected->curve->Kind() != CurveKind::Bezier) {
				g_selected->curve->UpdateLocalForPoints(g_selectedPoints, g_numPoints);
			}
			else {
				g_selected->curve->InvalidateCache();
			}
		}
		break;

	case DragAction::Gizmo:
		if (g_activeHandle == GizmoHandle::Body && !g_moved) break;
		if (g_selected && g_selected->curve && g_selected->curve->controlPoints.size() == g_originalPoints.size()) {
			bool uniform = glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS;
			// Always restart from the original points: no error accumulation from frame to frame
			g_selected->curve->controlPoints = g_originalPoints;
			Transform2D::Apply(Gizmo::BuildTransform(g_activeHandle, g_startBox, g_startWorld, world, uniform),
				g_selected->curve->controlPoints);
			g_selected->curve->InvalidateCache();
		}
		break;

	default:
		break;
	}

	g_lastScreen = screen;
}

static void OnScroll(GLFWwindow* window, double /*xoffset*/, double yoffset)
{
	if (ImGui::GetIO().WantCaptureMouse) return;
	g_camera.ZoomAt(MouseScreen(window), std::pow(1.1f, (float)yoffset));
}

static void DeleteSelectedCurve()
{
	if (!g_selected) return;
	CurveNode* toDelete = g_selected;
	SelectCurve(toDelete->next ? toDelete->next : toDelete->prev);   // pick the new selection BEFORE Remove
	g_curves.Remove(toDelete);
}

static void OnKey(GLFWwindow* /*window*/, int key, int /*scancode*/, int action, int /*mods*/)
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
static void OnChar(GLFWwindow* /*window*/, unsigned int codepoint)
{
	if (ImGui::GetIO().WantCaptureKeyboard) return;   // typing into an ImGui field

	switch (codepoint) {
	case '+': g_numPoints += 10; break;                               // smaller step: smoother curve
	case '-': g_numPoints = std::max(2, g_numPoints - 10); break;     // bigger step: at least 2 points
	case 'd': case 'D': DuplicateSelectedPoints(); break;
	case 'n': case 'N': SelectCurve(CreateCurveOfKind(g_newCurveKind)); break;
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

	auto& ctrl = g_selected->curve->controlPoints;
	glm::vec2 pivot = Transform2D::Centroid(ctrl);
	glm::mat3 m(1.0f);
	bool apply = false;

	ImGui::PushItemWidth(160.0f);
	ImGui::DragFloat2("##t", &translate.x, 1.0f);   ImGui::SameLine();
	if (ImGui::Button("Translate", ImVec2(-FLT_MIN, 0))) { m = Transform2D::Translation(translate); apply = true; }
	ImGui::DragFloat("##r", &angleDeg, 0.5f, -360.0f, 360.0f, "%.1f deg"); ImGui::SameLine();
	if (ImGui::Button("Rotate", ImVec2(-FLT_MIN, 0))) { m = Transform2D::AroundPivot(Transform2D::Rotation(glm::radians(angleDeg)), pivot); apply = true; }
	ImGui::DragFloat2("##s", &scale.x, 0.01f);      ImGui::SameLine();
	if (ImGui::Button("Scale", ImVec2(-FLT_MIN, 0))) { m = Transform2D::AroundPivot(Transform2D::Scale(scale), pivot); apply = true; }
	ImGui::DragFloat2("##sh", &shear.x, 0.01f);     ImGui::SameLine();
	if (ImGui::Button("Shear", ImVec2(-FLT_MIN, 0))) { m = Transform2D::AroundPivot(Transform2D::Shear(shear.x, shear.y), pivot); apply = true; }
	ImGui::PopItemWidth();

	if (apply) {
		Transform2D::Apply(m, ctrl);
		g_selected->curve->InvalidateCache();
	}
	ImGui::TextDisabled("Rotate / scale / shear around the curve center");
}

static void DrawBasisPlot(const NurbsCurve& c)
{
	double tMin = 0.0, tMax = 0.0;
	if (!c.Domain(tMin, tMax)) {
		ImGui::TextDisabled("Add at least 2 points to plot B_{i,p}(t)");
		return;
	}

	ImVec2 avail = ImGui::GetContentRegionAvail();
	ImVec2 plotSize(avail.x, 110.0f);
	ImVec2 p0 = ImGui::GetCursorScreenPos();
	ImVec2 p1(p0.x + plotSize.x, p0.y + plotSize.y);
	ImGui::InvisibleButton("##basis_plot", plotSize);

	ImDrawList* dl = ImGui::GetWindowDrawList();
	dl->AddRectFilled(p0, p1, IM_COL32(20, 22, 28, 255), 3.0f);
	dl->AddRect(p0, p1, IM_COL32(70, 75, 90, 255), 3.0f);

	int m = static_cast<int>(c.controlPoints.size());
	int p = c.EffectiveDegree();
	int lastSpan = NurbsCurve::FindLastNonZeroSpan(m, p, c.knots);

	// Vertical knot guide lines inside [tMin, tMax]
	for (size_t k = p; k <= (size_t)m; ++k) {
		float u = static_cast<float>((c.knots[k] - tMin) / (tMax - tMin));
		float x = p0.x + 4.0f + u * (plotSize.x - 8.0f);
		dl->AddLine(ImVec2(x, p0.y + 4.0f), ImVec2(x, p1.y - 4.0f), IM_COL32(55, 60, 75, 180));
	}

	const int samples = 90;
	for (int i = 0; i < m; ++i) {
		bool isSel = std::find(g_selectedPoints.begin(), g_selectedPoints.end(), i) != g_selectedPoints.end();
		ImU32 col = isSel
			? IM_COL32(255, 80, 80, 255)
			: IM_COL32(80 + (i * 53) % 160, 150 + (i * 37) % 100, 220, 180);
		float thickness = isSel ? 2.4f : 1.1f;

		ImVec2 prevPt;
		for (int s = 0; s <= samples; ++s) {
			double frac = static_cast<double>(s) / samples;
			double t = tMin + frac * (tMax - tMin);
			double b = NurbsCurve::CoxDeBoor(i, p, t, c.knots, lastSpan);
			ImVec2 pt(
				p0.x + 4.0f + static_cast<float>(frac) * (plotSize.x - 8.0f),
				p1.y - 6.0f - static_cast<float>(std::clamp(b, 0.0, 1.0)) * (plotSize.y - 12.0f)
			);
			if (s > 0) dl->AddLine(prevPt, pt, col, thickness);
			prevPt = pt;
		}
	}
	ImGui::TextDisabled("Domain [%.2f, %.2f]  |  red = selected point B_{k,%d}(t)", tMin, tMax, p);
}

static void DrawCurvesSection()
{
	ImGui::SeparatorText("Curves");
	if (ImGui::Button("+ Bezier")) { g_newCurveKind = CurveKind::Bezier;  SelectCurve(g_curves.PushBackBezier()); }
	ImGui::SameLine();
	if (ImGui::Button("+ B-Spline")) { g_newCurveKind = CurveKind::BSpline; SelectCurve(g_curves.PushBackBSpline(3, KnotMode::Uniform)); }
	ImGui::SameLine();
	if (ImGui::Button("+ NURBS")) { g_newCurveKind = CurveKind::Nurbs;   SelectCurve(g_curves.PushBackNurbs(3, KnotMode::Clamped)); }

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
		ImGui::TextDisabled("Click in the canvas to start a %s curve",
			g_newCurveKind == CurveKind::Bezier ? "Bezier" :
			(g_newCurveKind == CurveKind::BSpline ? "B-Spline" : "NURBS"));
		return;
	}

	int rows = std::min(g_curves.Size(), 6);
	if (ImGui::BeginListBox("##curves", ImVec2(-FLT_MIN, (rows + 0.25f) * ImGui::GetTextLineHeightWithSpacing()))) {
		int index = 0;
		for (CurveNode* n = g_curves.Head(); n; n = n->next, ++index) {
			const NurbsCurve& c = *n->curve;
			const BezierCurve* bc = AsBezier(n);
			char label[128];
			int len = 0;
			if (!c.label.empty()) {
				len = std::snprintf(label, sizeof(label), "%d: %s (%d pts)", index, c.label.c_str(), (int)c.controlPoints.size());
			}
			else if (bc) {
				len = std::snprintf(label, sizeof(label), "%d: [Bezier] %d pts", index, (int)c.controlPoints.size());
			}
			else {
				len = std::snprintf(label, sizeof(label), "%d: [%s p=%d] %d pts", index, c.TypeName(), c.EffectiveDegree(), (int)c.controlPoints.size());
			}
			if (bc && bc->closure >= 0) len += std::snprintf(label + len, sizeof(label) - len, ", closed");
			if (bc && bc->continuity >= 0 && AsBezier(n->prev)) std::snprintf(label + len, sizeof(label) - len, ", C%d", bc->continuity);

			ImGui::PushID(index);
			if (ImGui::Selectable(label, n == g_selected)) SelectCurve(n);
			ImGui::PopID();
		}
		ImGui::EndListBox();
	}
}

static void DrawSelectedCurveSection()
{
	if (!g_selected || !g_selected->curve) return;
	NurbsCurve& c = *g_selected->curve;
	BezierCurve* bc = AsBezier(g_selected);

	ImGui::SeparatorText("Selected curve");
	ImGui::Text("%s  |  %d pts (%d sel)", c.TypeName(), (int)c.controlPoints.size(), (int)g_selectedPoints.size());

	ImGui::BeginDisabled(g_selectedPoints.empty());
	if (ImGui::Button("Duplicate (D)")) DuplicateSelectedPoints();
	ImGui::SetItemTooltip("Repeat selected control points");
	ImGui::SameLine();
	if (ImGui::Button("Delete pts (Del)")) DeleteSelectedPoints();
	ImGui::EndDisabled();

	if (bc) {
		const char* shapes[] = { "Open", "Closed, corner (C0)", "Closed, smooth (C1)", "Closed, smooth (C2)" };
		int shape = bc->closure + 1;
		ImGui::BeginDisabled(bc->controlPoints.size() < 3);
		if (ImGui::Combo("Shape", &shape, shapes, IM_ARRAYSIZE(shapes))) {
			if (bc->closure < 0 && shape > 0) bc->AddControlPoint(bc->controlPoints.front());
			bc->closure = shape - 1;
			bc->InvalidateCache();
		}
		ImGui::EndDisabled();
		HelpMarker("Closed: the last control point is the first one.\nC1 needs 4+ points, C2 needs 6+.");

		bool prevIsBezier = (AsBezier(g_selected->prev) != nullptr);
		const char* joins[] = { "None", "C0 - touch", "C1 - same tangent", "C2 - same curvature" };
		int join = prevIsBezier ? bc->continuity + 1 : 0;
		ImGui::BeginDisabled(!prevIsBezier);
		if (ImGui::Combo("Join previous", &join, joins, IM_ARRAYSIZE(joins))) {
			bc->continuity = join - 1;
			bc->InvalidateCache();
		}
		ImGui::EndDisabled();
		HelpMarker(prevIsBezier
			? "Moves the first points (purple) so this Bezier continues the previous Bezier."
			: "Requires a preceding Bezier curve in the list.");
	}
	else {
		// B-Spline / NURBS controls (Partie 2.1, 2.3, 2.5)
		int maxDeg = std::max(1, static_cast<int>(c.controlPoints.size()) - 1);
		int deg = c.degree;
		if (ImGui::SliderInt("Degree p", &deg, 1, std::max(5, maxDeg))) {
			c.degree = std::max(1, deg);
			c.InvalidateCache();
			c.SyncParameters();
			SyncKnotEditorBuffer(true);
		}
		if (c.degree > maxDeg && c.controlPoints.size() >= 2)
			ImGui::TextDisabled("Effective degree: %d (need %d+ pts for p=%d)", c.EffectiveDegree(), c.degree + 1, c.degree);

		const char* knotModes[] = { "Uniform (t_i = i)", "Clamped (endpoints)", "Custom (non-uniform)" };
		int km = static_cast<int>(c.knotMode);
		if (ImGui::Combo("Knot vector", &km, knotModes, IM_ARRAYSIZE(knotModes))) {
			c.knotMode = static_cast<KnotMode>(km);
			c.InvalidateCache();
			c.SyncParameters();
			SyncKnotEditorBuffer(true);
		}
		HelpMarker("Uniform: t_i = i.\nClamped: ends repeated p+1 times (interpolates first & last control points).\nCustom: edit knots manually below.");

		if (c.controlPoints.size() >= 2) {
			if (ImGui::Button("Non-uniform preset")) {
				int m = static_cast<int>(c.controlPoints.size());
				c.SetCustomKnots(NurbsCurve::MakeNonUniformKnots(m, c.EffectiveDegree()));
				SyncKnotEditorBuffer(true);
			}
			ImGui::SameLine();
			ImGui::Checkbox("Plot B_i,p", &g_showBasisPlot);

			// Keyboard knot vector editor (Partie 2.1c)
			SyncKnotEditorBuffer(false);
			int expectedKnots = static_cast<int>(c.controlPoints.size()) + c.EffectiveDegree() + 1;
			ImGui::TextDisabled("Knots (%d = M+p+1):", expectedKnots);
			ImGui::PushItemWidth(-64.0f);
			bool submitted = ImGui::InputText("##knots", g_knotBuffer, sizeof(g_knotBuffer), ImGuiInputTextFlags_EnterReturnsTrue);
			ImGui::PopItemWidth();
			ImGui::SameLine();
			if (ImGui::Button("Apply") || submitted) {
				std::string err;
				if (c.ParseKnotString(g_knotBuffer, &err)) {
					g_knotError.clear();
					SyncKnotEditorBuffer(true);
				}
				else {
					g_knotError = err;
				}
			}
			if (!g_knotError.empty())
				ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.35f, 1.0f), "%s", g_knotError.c_str());

			// Partie 2.3: Interpolation of an arbitrary control point
			ImGui::BeginDisabled(g_selectedPoints.size() != 1);
			if (ImGui::Button("Interp. knot (x p)")) {
				c.InterpolatePointByKnot(g_selectedPoints[0]);
				SyncKnotEditorBuffer(true);
			}
			ImGui::SetItemTooltip("Repeat interior knot p times -> curve passes through selected point");
			ImGui::SameLine();
			if (ImGui::Button("Interp. point (x p)")) {
				c.InterpolatePointByRepetition(g_selectedPoints[0]);
				SyncKnotEditorBuffer(true);
			}
			ImGui::SetItemTooltip("Repeat selected control point p times -> curve passes through it");
			ImGui::EndDisabled();
		}

		// Partie 2.5: NURBS per-point weights
		if (c.Kind() == CurveKind::Nurbs && !c.controlPoints.empty()) {
			c.SyncParameters();
			if (!g_selectedPoints.empty()) {
				int idx = g_selectedPoints.front();
				float w = (idx >= 0 && idx < (int)c.weights.size()) ? c.weights[idx] : 1.0f;
				if (ImGui::SliderFloat("Weight w", &w, 0.05f, 10.0f, "%.3f", ImGuiSliderFlags_Logarithmic)) {
					for (int i : g_selectedPoints) c.SetWeight(i, w);
					if (g_useLocalUpdate) c.UpdateLocalForPoints(g_selectedPoints, g_numPoints);
					else                  c.InvalidateCache();
				}
				HelpMarker("Weight w_i of the selected control point(s).\nw > 1 pulls the curve closer; w < 1 pushes it away.");
			}
			else {
				ImGui::TextDisabled("Click a control point to edit its NURBS weight w_i");
			}
			if (ImGui::Button("Reset all weights = 1")) {
				for (int i = 0; i < (int)c.weights.size(); ++i) c.SetWeight(i, 1.0f);
				c.InvalidateCache();
			}
		}

		if (g_showBasisPlot) {
			DrawBasisPlot(c);
		}

		// Bonus local-control live stats
		const LocalUpdateStats& st = c.LastLocalUpdate();
		if (st.totalSamples > 0) {
			if (st.wasPartial) {
				ImGui::TextColored(ImVec4(0.35f, 1.0f, 0.45f, 1.0f),
					"Local update: %d/%d pts (spans %d..%d) in %.1f us",
					st.updatedSamples, st.totalSamples, st.spanStart, st.spanEnd, st.microseconds);
			}
			else {
				ImGui::TextDisabled("Full eval: %d/%d pts in %.1f us",
					st.updatedSamples, st.totalSamples, st.microseconds);
			}
		}
	}

	if (!c.controlPoints.empty() && ImGui::TreeNode("Exact transform")) {
		DrawExactTransform();
		ImGui::TreePop();
	}
}

static void DrawConicsSection()
{
	static float circleR = 120.0f;
	static float ellRx = 150.0f, ellRy = 85.0f, ellRot = 0.0f;
	static float parW = 140.0f, parH = -130.0f, parRot = 0.0f;
	static float hypA = 55.0f, hypB = 75.0f, hypU = 1.3f, hypRot = 0.0f;

	if (!ImGui::CollapsingHeader("Conics (exact NURBS)")) return;

	glm::vec2 center = CanvasCenterWorld();
	float invZoom = 1.0f / g_camera.zoom;

	if (ImGui::Button("All 4 conics showcase", ImVec2(-FLT_MIN, 0))) CreateAllConicsDemo();
	ImGui::Separator();

	ImGui::PushItemWidth(135.0f);
	ImGui::DragFloat("##cr", &circleR, 1.0f, 10.0f, 600.0f, "r = %.0f"); ImGui::SameLine();
	if (ImGui::Button("Circle", ImVec2(-FLT_MIN, 0)))
		SelectCurve(g_curves.PushBack(Conics::CreateCircle(center, circleR * invZoom)));

	float ellAxes[2] = { ellRx, ellRy };
	if (ImGui::DragFloat2("##er", ellAxes, 1.0f, 10.0f, 600.0f, "%.0f")) { ellRx = ellAxes[0]; ellRy = ellAxes[1]; }
	ImGui::SameLine();
	if (ImGui::Button("Ellipse", ImVec2(-FLT_MIN, 0)))
		SelectCurve(g_curves.PushBack(Conics::CreateEllipse(center, ellRx * invZoom, ellRy * invZoom, glm::radians(ellRot))));
	ImGui::DragFloat("Ellipse rot", &ellRot, 1.0f, -180.0f, 180.0f, "%.0f deg");

	float parDims[2] = { parW, parH };
	if (ImGui::DragFloat2("##pr", parDims, 1.0f, -600.0f, 600.0f, "%.0f")) { parW = parDims[0]; parH = parDims[1]; }
	ImGui::SameLine();
	if (ImGui::Button("Parabola", ImVec2(-FLT_MIN, 0)))
		SelectCurve(g_curves.PushBack(Conics::CreateParabola(center, parW * invZoom, parH * invZoom, glm::radians(parRot))));
	ImGui::DragFloat("Parabola rot", &parRot, 1.0f, -180.0f, 180.0f, "%.0f deg");

	float hypAxes[2] = { hypA, hypB };
	if (ImGui::DragFloat2("##hr", hypAxes, 1.0f, 10.0f, 400.0f, "%.0f")) { hypA = hypAxes[0]; hypB = hypAxes[1]; }
	ImGui::SameLine();
	if (ImGui::Button("Hyperbola", ImVec2(-FLT_MIN, 0))) {
		g_curves.PushBack(Conics::CreateHyperbolaBranch(center, hypA * invZoom, hypB * invZoom, hypU, true, glm::radians(hypRot)));
		SelectCurve(g_curves.PushBack(Conics::CreateHyperbolaBranch(center, hypA * invZoom, hypB * invZoom, hypU, false, glm::radians(hypRot))));
	}
	ImGui::DragFloat("Hyp. range u", &hypU, 0.05f, 0.2f, 2.5f, "%.2f");
	ImGui::DragFloat("Hyp. rot", &hypRot, 1.0f, -180.0f, 180.0f, "%.0f deg");
	ImGui::PopItemWidth();
}

static void DrawSidebar(double computeMicroseconds)
{
	ImVec2 display = ImGui::GetIO().DisplaySize;
	ImGui::SetNextWindowPos(ImVec2(0, 0));
	ImGui::SetNextWindowSize(ImVec2(kSidebarWidth, display.y - kStatusBarHeight));
	ImGui::Begin("Curves editor (Bezier / B-Spline / NURBS)", nullptr,
		ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings);
	ImGui::PushItemWidth(-125.0f);   // widgets fill the width, leaving room for the label and its (?)

	DrawCurvesSection();
	DrawSelectedCurveSection();
	ImGui::Spacing();

	if (ImGui::CollapsingHeader("Display", ImGuiTreeNodeFlags_DefaultOpen)) {
		int method = static_cast<int>(g_bezierMethod);
		if (ImGui::Combo("Bezier method", &method, "De Casteljau\0Direct (Bernstein + Pascal)\0Cox-de-Boor (NURBS)\0")) {
			g_bezierMethod = static_cast<BezierEvalMethod>(method);
			for (CurveNode* n = g_curves.Head(); n; n = n->next) {
				if (BezierCurve* bc = AsBezier(n)) {
					bc->evalMethod = g_bezierMethod;
					bc->InvalidateCache();
				}
			}
		}
		if (ImGui::SliderInt("Curve points", &g_numPoints, 2, 2000)) {
			for (CurveNode* n = g_curves.Head(); n; n = n->next) n->curve->InvalidateCache();
		}
		HelpMarker("+ / - keys: change by 10.\nStep = (tMax - tMin) / (points - 1).");
		ImGui::TextDisabled("Step %.4f  |  eval %.0f us", 1.0f / (g_numPoints - 1), computeMicroseconds);
		ImGui::Checkbox("Control polygon", &g_showPolygon);
		ImGui::SameLine();
		ImGui::Checkbox("Transform box", &g_showGizmo);
		ImGui::Checkbox("Local partial update (Bonus)", &g_useLocalUpdate);
		HelpMarker("When moving a control point on a B-Spline / NURBS,\nrecomputes ONLY the p+1 affected knot spans.");
		if (g_useLocalUpdate) {
			ImGui::Checkbox("Highlight updated p+1 spans", &g_highlightLocalSpans);
		}
	}

	DrawConicsSection();

	if (ImGui::CollapsingHeader("Clipping and filling")) {
		ImGui::TextDisabled("Applies to closed curves (Bezier / Circle / Ellipse)");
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
		ImGui::Checkbox("Bezier intersections", &g_showIntersections);
		if (g_showIntersections) {
			if (AsBezier(g_selected)) ImGui::Text("%d hulls overlap, %d intersection points", g_hullOverlaps, (int)g_intersections.size());
			else                      ImGui::TextDisabled("Select a Bezier curve first");
		}
	}

	if (ImGui::CollapsingHeader("Demos", ImGuiTreeNodeFlags_DefaultOpen)) {
		if (ImGui::Button("Part 2: 20-pt cubic B-Spline (local)", ImVec2(-FLT_MIN, 0))) CreateLocalControlDemo();
		if (ImGui::Button("Part 2: Uniform vs Non-Uniform cubic", ImVec2(-FLT_MIN, 0))) CreateUniformVsNonUniformDemo();
		if (ImGui::Button("Part 2: Clamped + interior interp.", ImVec2(-FLT_MIN, 0))) CreateInterpolationDemo();
		if (ImGui::Button("Part 1: 8 cubic Bezier joined C2", ImVec2(-FLT_MIN, 0))) CreateC2Demo();
	}

	if (ImGui::CollapsingHeader("Controls")) {
		if (ImGui::BeginTable("controls", 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp)) {
			const char* rows[][2] = {
				{ "Click empty space", "Add a point" },
				{ "Drag empty space", "Pan the view" },
				{ "Wheel", "Zoom on the cursor" },
				{ "Drag a point", "Move it (local update)" },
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
	case DragAction::MovePoints: return "Moving selected points (only p+1 spans recomputed on B-Spline/NURBS)";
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

	GLFWwindow* window = glfwCreateWindow(1360, 780, "Bezier / B-Spline / NURBS Editor", nullptr, nullptr);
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

		// Bonus Part 1: test the selected Bezier curve against every other Bezier curve
		g_intersections.clear();
		g_hullOverlaps = 0;
		if (g_showIntersections && AsBezier(g_selected) && g_selected->curve->controlPoints.size() >= 2) {
			const auto& a = g_selected->curve->controlPoints;
			std::vector<glm::vec2> hullA = Polygon2D::ConvexHullJarvis(a);
			for (CurveNode* n = g_curves.Head(); n; n = n->next) {
				if (n == g_selected || !AsBezier(n)) continue;
				const auto& b = n->curve->controlPoints;
				if (b.size() < 2) continue;
				if (!Polygon2D::ConvexPolygonsIntersect(hullA, Polygon2D::ConvexHullJarvis(b))) continue;
				++g_hullOverlaps;   // hulls overlap: the curves MAY intersect, subdivide to find out
				for (glm::vec2 p : Bezier::Intersect(a, b, 0.5f * pixel)) g_intersections.push_back(p);
			}
		}

		// What is under the mouse (for the cursor and the handle highlight)
		glm::vec2 mouseWorld = g_camera.ScreenToWorld(MouseScreen(window));
		GizmoHandle hovered = HasGizmo() ? Gizmo::HitTest(CurrentBox(), mouseWorld, pixel) : GizmoHandle::None;
		bool overPoint = g_selected && g_selected->curve && FindPointAt(g_selected->curve->controlPoints, mouseWorld, kPickRadius * pixel) >= 0;
		UpdateCursor(window, hovered, overPoint);

		int fbW, fbH, winW, winH;
		glfwGetFramebufferSize(window, &fbW, &fbH);
		glfwGetWindowSize(window, &winW, &winH);
		if (winW > 0 && winH > 0) {                              // window minimized: skip
			glViewport(0, 0, fbW, fbH);
			// Projection: pixels -> OpenGL screen space (Y down like the mouse); view: world -> pixels
			renderer.SetProjection(glm::ortho(0.0f, (float)winW, (float)winH, 0.0f) * g_camera.ViewMatrix());

			for (CurveNode* n = g_curves.Head(); n; n = n->next) {
				NurbsCurve& c = *n->curve;
				const BezierCurve* bc = AsBezier(n);
				const auto& ctrl = c.controlPoints;
				bool isSelected = (n == g_selected);

				if (bc) {
					const_cast<BezierCurve*>(bc)->evalMethod = g_bezierMethod;
				}

				// Use cached evaluation when valid so Bonus partial local updates are preserved
				if (!c.HasValidCache(g_numPoints)) {
					c.Evaluate(g_numPoints);
				}
				const std::vector<glm::vec2>& curve = c.CachedCurve();
				totalUs += c.LastLocalUpdate().microseconds;

				// Closed curve: the sampled curve is a polygon that can be clipped and filled
				bool closed = c.IsClosed() && curve.size() >= 3;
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
					for (int i : g_selectedPoints)
						if (i >= 0 && i < (int)ctrl.size()) picked.push_back(ctrl[i]);
					renderer.Draw(picked, GL_POINTS, { 1.0f, 0.2f, 0.2f });   // selected points in red

					if (bc && AsBezier(n->prev) && bc->continuity >= 0) {
						int forced = std::min((int)ctrl.size(), bc->continuity + 1);
						std::vector<glm::vec2> joined(ctrl.begin(), ctrl.begin() + forced);
						renderer.Draw(joined, GL_POINTS, { 0.8f, 0.3f, 1.0f });   // points set by the join in purple
					}

					// Label repeated points ("x2", "x3"...) and non-unit NURBS weights ("w=...")
					for (int i = 0; i < (int)ctrl.size(); ++i) {
						bool firstOccurrence = true;
						int count = 0;
						for (int j = 0; j < (int)ctrl.size(); ++j) {
							if (ctrl[j] != ctrl[i]) continue;
							if (j < i) firstOccurrence = false;
							++count;
						}
						if (!firstOccurrence) continue;

						std::string tag;
						if (count > 1) tag += "x" + std::to_string(count);
						if (c.Kind() == CurveKind::Nurbs && i < (int)c.weights.size() && std::abs(c.weights[i] - 1.0f) > 1e-3f) {
							char wb[32];
							std::snprintf(wb, sizeof(wb), "w=%.2f", c.weights[i]);
							if (!tag.empty()) tag += " ";
							tag += wb;
						}
						if (!tag.empty()) {
							glm::vec2 sp = g_camera.WorldToScreen(ctrl[i]) + glm::vec2(8.0f, -18.0f);
							ImGui::GetBackgroundDrawList()->AddText(ImVec2(sp.x, sp.y), IM_COL32(255, 210, 80, 255), tag.c_str());
						}
					}
				}

				glm::vec3 curveColor;
				if (c.Kind() == CurveKind::Bezier)
					curveColor = isSelected ? glm::vec3(0.2f, 0.8f, 1.0f) : glm::vec3(0.2f, 0.38f, 0.5f);
				else if (c.Kind() == CurveKind::BSpline)
					curveColor = isSelected ? glm::vec3(0.95f, 0.65f, 0.2f) : glm::vec3(0.48f, 0.34f, 0.15f);
				else
					curveColor = isSelected ? glm::vec3(0.85f, 0.4f, 1.0f) : glm::vec3(0.42f, 0.22f, 0.5f);

				if (clipped) {
					renderer.Draw(curve, GL_LINE_STRIP, { 0.2f, 0.2f, 0.25f });   // part outside the window, dimmed
					renderer.Draw(polygon, GL_LINE_LOOP, curveColor);
				}
				else {
					renderer.Draw(curve, GL_LINE_STRIP, curveColor);
				}

				// Bonus visual feedback: highlight ONLY the p+1 recomputed spans in bright green
				if (isSelected && g_highlightLocalSpans && c.LastLocalUpdate().wasPartial && !curve.empty()) {
					const auto& st = c.LastLocalUpdate();
					if (st.sampleStart >= 0 && st.sampleEnd >= st.sampleStart && st.sampleEnd < (int)curve.size()) {
						std::vector<glm::vec2> modifiedSlice(curve.begin() + st.sampleStart, curve.begin() + st.sampleEnd + 1);
						renderer.Draw(modifiedSlice, GL_LINE_STRIP, { 0.25f, 1.0f, 0.45f });
					}
				}
			}

			if (g_showHulls) {
				for (CurveNode* n = g_curves.Head(); n; n = n->next)
					renderer.Draw(Polygon2D::ConvexHullJarvis(n->curve->controlPoints), GL_LINE_LOOP,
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
