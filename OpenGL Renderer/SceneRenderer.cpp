#include "SceneRenderer.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <glm/gtc/matrix_transform.hpp>
#include <imgui.h>
#include "Editor.h"
#include "Polygon2D.h"

double SceneRenderer::Draw(Editor& ed, const HoverInfo& hover, int framebufferW, int framebufferH)
{
	m_lines.BeginFrame(framebufferW, framebufferH);

	// Y down like the mouse
	m_lines.SetProjection(glm::ortho(0.0f, ed.windowSize.x, ed.windowSize.y, 0.0f) * ed.camera.ViewMatrix());

	double totalUs = 0.0;
	for (CurveNode* n = ed.curves.Head(); n; n = n->next)
		totalUs += DrawCurve(ed, n);

	if (ed.showHulls) DrawConvexHulls(ed);
	m_lines.Draw(ed.intersections, Primitive::Points, { 1.0f, 1.0f, 1.0f });
	if (ed.clipEnabled || ed.editWindow) DrawClipWindow(ed);
	if (ed.HasGizmo()) DrawGizmo(ed, hover);

	return totalUs;
}

double SceneRenderer::DrawCurve(Editor& ed, CurveNode* node)
{
	NurbsCurve& c = *node->curve;
	bool isSelected = (node == ed.selected);
	float pixel = ed.PixelSize();

	if (BezierCurve* bc = AsBezier(node)) bc->evalMethod = ed.bezierMethod;

	// Keep the cache so partial local updates are preserved
	if (!c.HasValidCache(ed.numPoints)) c.Evaluate(ed.numPoints);
	const std::vector<glm::vec2>& curve = c.CachedCurve();

	// Closed curve = polygon: clip and fill
	bool closed = c.IsClosed() && curve.size() >= 3;
	bool clipped = closed && ed.clipEnabled && ed.WindowIsValid();
	std::vector<glm::vec2> polygon;
	if (closed) {
		polygon.assign(curve.begin(), curve.end() - 1);
		if (clipped) polygon = Polygon2D::ClipSutherlandHodgman(polygon, ed.clipWindow);
		if (ed.fillEnabled)
			m_lines.Draw(Polygon2D::ScanlineFill(polygon, pixel), Primitive::Lines,
				isSelected ? glm::vec3(0.1f, 0.3f, 0.45f) : glm::vec3(0.08f, 0.18f, 0.25f));
	}

	if (isSelected && ed.showPolygon) DrawControlPolygon(ed, node);

	glm::vec3 color;
	switch (c.Kind()) {
	case CurveKind::Bezier:  color = isSelected ? glm::vec3(0.2f, 0.8f, 1.0f)   : glm::vec3(0.2f, 0.38f, 0.5f);   break;
	case CurveKind::BSpline: color = isSelected ? glm::vec3(0.95f, 0.65f, 0.2f) : glm::vec3(0.48f, 0.34f, 0.15f); break;
	default:                 color = isSelected ? glm::vec3(0.85f, 0.4f, 1.0f)  : glm::vec3(0.42f, 0.22f, 0.5f);  break;
	}

	if (clipped) {
		m_lines.Draw(curve, Primitive::LineStrip, { 0.2f, 0.2f, 0.25f });   // outside the window
		m_lines.Draw(polygon, Primitive::LineLoop, color);
	}
	else {
		m_lines.Draw(curve, Primitive::LineStrip, color);
	}

	// Recomputed p+1 spans in green
	const LocalUpdateStats& st = c.LastLocalUpdate();
	if (isSelected && ed.highlightLocalSpans && st.wasPartial &&
		st.sampleStart >= 0 && st.sampleEnd >= st.sampleStart && st.sampleEnd < (int)curve.size()) {
		std::vector<glm::vec2> slice(curve.begin() + st.sampleStart, curve.begin() + st.sampleEnd + 1);
		m_lines.Draw(slice, Primitive::LineStrip, { 0.25f, 1.0f, 0.45f });
	}

	return st.microseconds;
}

void SceneRenderer::DrawControlPolygon(Editor& ed, CurveNode* node)
{
	const auto& ctrl = node->curve->controlPoints;
	m_lines.Draw(ctrl, Primitive::LineStrip, { 0.5f, 0.5f, 0.5f });
	m_lines.Draw(ctrl, Primitive::Points, { 1.0f, 0.8f, 0.2f });

	std::vector<glm::vec2> picked;
	for (int i : ed.selectedPoints)
		if (i >= 0 && i < (int)ctrl.size()) picked.push_back(ctrl[i]);
	m_lines.Draw(picked, Primitive::Points, { 1.0f, 0.2f, 0.2f });

	BezierCurve* bc = AsBezier(node);
	if (bc && AsBezier(node->prev) && bc->continuity >= 0) {
		int forced = std::min((int)ctrl.size(), bc->continuity + 1);
		std::vector<glm::vec2> joined(ctrl.begin(), ctrl.begin() + forced);
		m_lines.Draw(joined, Primitive::Points, { 0.8f, 0.3f, 1.0f });   // set by the join
	}

	DrawPointLabels(ed, node);
}

// "x2" for repeated points, "w=..." for NURBS weights
void SceneRenderer::DrawPointLabels(Editor& ed, CurveNode* node)
{
	const NurbsCurve& c = *node->curve;
	const auto& ctrl = c.controlPoints;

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
			glm::vec2 sp = ed.camera.WorldToScreen(ctrl[i]) + glm::vec2(8.0f, -18.0f);
			ImGui::GetBackgroundDrawList()->AddText(ImVec2(sp.x, sp.y), IM_COL32(255, 210, 80, 255), tag.c_str());
		}
	}
}

void SceneRenderer::DrawConvexHulls(Editor& ed)
{
	for (CurveNode* n = ed.curves.Head(); n; n = n->next)
		m_lines.Draw(Polygon2D::ConvexHullJarvis(n->curve->controlPoints), Primitive::LineLoop,
			n == ed.selected ? glm::vec3(1.0f, 0.55f, 0.2f) : glm::vec3(0.55f, 0.35f, 0.15f));
}

void SceneRenderer::DrawClipWindow(Editor& ed)
{
	glm::vec3 color = ed.WindowIsValid() ? glm::vec3(0.3f, 0.9f, 0.4f) : glm::vec3(1.0f, 0.4f, 0.3f);
	m_lines.Draw(ed.clipWindow, ed.editWindow ? Primitive::LineStrip : Primitive::LineLoop, color);
	m_lines.Draw(ed.clipWindow, Primitive::Points, color);
}

void SceneRenderer::DrawGizmo(Editor& ed, const HoverInfo& hover)
{
	float pixel = ed.PixelSize();
	Box box = ed.CurrentBox();
	std::vector<glm::vec2> frame, handles, highlight;
	Gizmo::AppendFrame(box, pixel, frame);
	for (int h = (int)GizmoHandle::Rotate; h <= (int)GizmoHandle::ShearRight; ++h)
		Gizmo::AppendHandle((GizmoHandle)h, box, pixel, handles);
	GizmoHandle lit = Input::CurrentAction() == DragAction::Gizmo ? Input::ActiveHandle() : hover.handle;
	Gizmo::AppendHandle(lit, box, pixel, highlight);

	m_lines.Draw(frame, Primitive::Lines, { 0.35f, 0.45f, 0.6f });
	m_lines.Draw(handles, Primitive::Lines, { 0.9f, 0.9f, 0.9f });
	m_lines.Draw(highlight, Primitive::Lines, { 1.0f, 0.8f, 0.2f });
}
