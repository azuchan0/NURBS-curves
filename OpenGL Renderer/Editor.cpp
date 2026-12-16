#include "Editor.h"
#include <algorithm>
#include <cstdio>
#include <functional>
#include "Polygon2D.h"

BezierCurve* AsBezier(CurveNode* node)
{
	if (!node || !node->curve) return nullptr;
	return dynamic_cast<BezierCurve*>(node->curve.get());
}

int FindPointAt(const std::vector<glm::vec2>& ctrl, glm::vec2 mouse, float radius)
{
	int best = -1;
	float bestDist2 = radius * radius;
	for (int i = 0; i < (int)ctrl.size(); ++i)
	{
		glm::vec2 d = ctrl[i] - mouse;
		float dist2 = glm::dot(d, d);
		if (dist2 < bestDist2) {   // stacked points: first one wins
			bestDist2 = dist2;
			best = i;
		}
	}
	return best;
}

void Editor::SelectCurve(CurveNode* node)
{
	selected = node;
	selectedPoints.clear();
	SyncKnotEditorBuffer(true);
}

void Editor::SyncKnotEditorBuffer(bool force)
{
	if (!selected || !selected->curve) {
		knotBuffer[0] = '\0';
		knotBufferCurve = nullptr;
		knotBufferSnapshot.clear();
		knotError.clear();
		return;
	}
	selected->curve->SyncParameters();
	std::string formatted = selected->curve->FormatKnotString();
	if (force || knotBufferCurve != selected || formatted != knotBufferSnapshot) {
		std::snprintf(knotBuffer, sizeof(knotBuffer), "%s", formatted.c_str());
		knotBufferCurve = selected;
		knotBufferSnapshot = formatted;
		knotError.clear();
	}
}

CurveNode* Editor::CreateCurveOfKind(CurveKind kind)
{
	switch (kind) {
	case CurveKind::Bezier:  return curves.PushBackBezier();
	case CurveKind::BSpline: return curves.PushBackBSpline(3, KnotMode::Uniform);
	case CurveKind::Nurbs:   return curves.PushBackNurbs(3, KnotMode::Clamped);
	}
	return curves.PushBackBezier();
}

void Editor::AddPoint(glm::vec2 world)
{
	if (!selected) SelectCurve(CreateCurveOfKind(newCurveKind));
	selected->curve->AddControlPoint(world);
	selectedPoints.clear();
	SyncKnotEditorBuffer(true);
}

void Editor::DeleteSelectedCurve()
{
	if (!selected) return;
	CurveNode* toDelete = selected;
	SelectCurve(toDelete->next ? toDelete->next : toDelete->prev);
	curves.Remove(toDelete);
}

void Editor::DeleteSelectedPoints()
{
	if (!selected || !selected->curve) return;
	// Highest index first so erasing does not shift the others
	std::sort(selectedPoints.begin(), selectedPoints.end(), std::greater<int>());
	for (int i : selectedPoints)
		selected->curve->RemoveControlPoint(i);

	selectedPoints.clear();
	SyncKnotEditorBuffer(true);
}

void Editor::DuplicateSelectedPoints()
{
	if (!selected || !selected->curve || selectedPoints.empty()) return;

	std::vector<int> sorted = selectedPoints;
	std::sort(sorted.begin(), sorted.end(), std::greater<int>());
	for (int i : sorted)
		selected->curve->DuplicateControlPoint(i);

	// Shift by the copies inserted before each point
	for (int& i : selectedPoints)
		i += (int)std::count_if(sorted.begin(), sorted.end(), [&](int j) { return j < i; });

	SyncKnotEditorBuffer(true);
}

void Editor::SetBezierMethod(BezierEvalMethod method)
{
	bezierMethod = method;
	for (CurveNode* n = curves.Head(); n; n = n->next) {
		if (BezierCurve* bc = AsBezier(n)) {
			bc->evalMethod = method;
			bc->InvalidateCache();
		}
	}
}

void Editor::InvalidateAllCurves()
{
	for (CurveNode* n = curves.Head(); n; n = n->next) n->curve->InvalidateCache();
}

// C0/C1/C2 joins and closures, first to last
void Editor::ApplyJoins()
{
	for (CurveNode* n = curves.Head(); n; n = n->next)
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

// Selected Bezier against every other Bezier
void Editor::UpdateIntersections()
{
	intersections.clear();
	hullOverlaps = 0;
	if (!showIntersections || !AsBezier(selected) || selected->curve->controlPoints.size() < 2) return;

	const auto& a = selected->curve->controlPoints;
	std::vector<glm::vec2> hullA = Polygon2D::ConvexHullJarvis(a);
	for (CurveNode* n = curves.Head(); n; n = n->next) {
		if (n == selected || !AsBezier(n)) continue;
		const auto& b = n->curve->controlPoints;
		if (b.size() < 2) continue;
		if (!Polygon2D::ConvexPolygonsIntersect(hullA, Polygon2D::ConvexHullJarvis(b))) continue;
		++hullOverlaps;   // hulls overlap: subdivide
		for (glm::vec2 p : Bezier::Intersect(a, b, 0.5f * PixelSize())) intersections.push_back(p);
	}
}

bool Editor::WindowIsValid() const
{
	return clipWindow.size() >= 3 && Polygon2D::IsConvex(clipWindow);
}

void Editor::SetDefaultWindow()
{
	glm::vec2 half = glm::vec2((windowSize.x - kSidebarWidth) * 0.25f, windowSize.y * 0.25f) / camera.zoom;
	glm::vec2 a = CanvasCenterWorld() - half, b = CanvasCenterWorld() + half;
	clipWindow = { a, { b.x, a.y }, b, { a.x, b.y } };
}

bool Editor::HasGizmo() const
{
	return showGizmo && selected && selected->curve && !selected->curve->controlPoints.empty();
}

Box Editor::CurrentBox() const
{
	return Gizmo::ComputeBox(selected->curve->controlPoints, kGizmoPadding * PixelSize());
}

glm::vec2 Editor::CanvasCenterWorld() const
{
	return camera.ScreenToWorld({ (kSidebarWidth + windowSize.x) * 0.5f, (windowSize.y - kStatusBarHeight) * 0.5f });
}
