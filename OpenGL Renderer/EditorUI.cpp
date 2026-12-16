#include "EditorUI.h"
#include <algorithm>
#include <cstdio>
#include <string>
#include <glm/gtc/matrix_transform.hpp>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include "Editor.h"
#include "ScriptEngine.h"
#include "Conics.h"
#include "Transform2D.h"

static const ImVec4 kErrorColor(1.0f, 0.45f, 0.35f, 1.0f);

static void HelpMarker(const char* text)
{
	ImGui::SameLine();
	ImGui::TextDisabled("(?)");
	ImGui::SetItemTooltip("%s", text);
}

static void DrawCurvesSection(Editor& ed)
{
	ImGui::SeparatorText("Curves");
	if (ImGui::Button("+ Bezier"))   { ed.newCurveKind = CurveKind::Bezier;  ed.SelectCurve(ed.CreateCurveOfKind(CurveKind::Bezier)); }
	ImGui::SameLine();
	if (ImGui::Button("+ B-Spline")) { ed.newCurveKind = CurveKind::BSpline; ed.SelectCurve(ed.CreateCurveOfKind(CurveKind::BSpline)); }
	ImGui::SameLine();
	if (ImGui::Button("+ NURBS"))    { ed.newCurveKind = CurveKind::Nurbs;   ed.SelectCurve(ed.CreateCurveOfKind(CurveKind::Nurbs)); }

	ImGui::BeginDisabled(!ed.selected);
	if (ImGui::Button("Delete")) ed.DeleteSelectedCurve();
	ImGui::EndDisabled();
	ImGui::SameLine();
	ImGui::BeginDisabled(ed.curves.Size() == 0);
	if (ImGui::Button("Clear all")) ImGui::OpenPopup("Clear all?");
	ImGui::EndDisabled();

	if (ImGui::BeginPopupModal("Clear all?", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
		ImGui::Text("Delete all %d curves?", ed.curves.Size());
		if (ImGui::Button("Delete all")) {
			ed.curves.Clear();
			ed.SelectCurve(nullptr);
			ImGui::CloseCurrentPopup();
		}
		ImGui::SameLine();
		if (ImGui::Button("Cancel")) ImGui::CloseCurrentPopup();
		ImGui::EndPopup();
	}

	if (ed.curves.Size() == 0) {
		ImGui::TextDisabled("Click in the canvas to start a %s curve",
			ed.newCurveKind == CurveKind::Bezier ? "Bezier" :
			(ed.newCurveKind == CurveKind::BSpline ? "B-Spline" : "NURBS"));
		return;
	}

	int rows = std::min(ed.curves.Size(), 6);
	if (!ImGui::BeginListBox("##curves", ImVec2(-FLT_MIN, (rows + 0.25f) * ImGui::GetTextLineHeightWithSpacing()))) return;

	int index = 0;
	for (CurveNode* n = ed.curves.Head(); n; n = n->next, ++index) {
		const NurbsCurve& c = *n->curve;
		const BezierCurve* bc = AsBezier(n);
		char label[128];
		int len = 0;
		if (!c.label.empty())
			len = std::snprintf(label, sizeof(label), "%d: %s (%d pts)", index, c.label.c_str(), (int)c.controlPoints.size());
		else if (bc)
			len = std::snprintf(label, sizeof(label), "%d: [Bezier] %d pts", index, (int)c.controlPoints.size());
		else
			len = std::snprintf(label, sizeof(label), "%d: [%s p=%d] %d pts", index, c.TypeName(), c.EffectiveDegree(), (int)c.controlPoints.size());
		if (bc && bc->closure >= 0) len += std::snprintf(label + len, sizeof(label) - len, ", closed");
		if (bc && bc->continuity >= 0 && AsBezier(n->prev)) std::snprintf(label + len, sizeof(label) - len, ", C%d", bc->continuity);

		ImGui::PushID(index);
		if (ImGui::Selectable(label, n == ed.selected)) ed.SelectCurve(n);
		ImGui::PopID();
	}
	ImGui::EndListBox();
}

static void DrawBezierOptions(Editor& ed, BezierCurve& bc)
{
	const char* shapes[] = { "Open", "Closed, corner (C0)", "Closed, smooth (C1)", "Closed, smooth (C2)" };
	int shape = bc.closure + 1;
	ImGui::BeginDisabled(bc.controlPoints.size() < 3);
	if (ImGui::Combo("Shape", &shape, shapes, IM_ARRAYSIZE(shapes))) {
		if (bc.closure < 0 && shape > 0) bc.AddControlPoint(bc.controlPoints.front());
		bc.closure = shape - 1;
		bc.InvalidateCache();
	}
	ImGui::EndDisabled();
	HelpMarker("Closed: the last control point is the first one.\nC1 needs 4+ points, C2 needs 6+.");

	bool prevIsBezier = (AsBezier(ed.selected->prev) != nullptr);
	const char* joins[] = { "None", "C0 - touch", "C1 - same tangent", "C2 - same curvature" };
	int join = prevIsBezier ? bc.continuity + 1 : 0;
	ImGui::BeginDisabled(!prevIsBezier);
	if (ImGui::Combo("Join previous", &join, joins, IM_ARRAYSIZE(joins))) {
		bc.continuity = join - 1;
		bc.InvalidateCache();
	}
	ImGui::EndDisabled();
	HelpMarker(prevIsBezier
		? "Moves the first points (purple) so this Bezier continues the previous Bezier."
		: "Requires a preceding Bezier curve in the list.");
}

static void DrawKnotEditor(Editor& ed, NurbsCurve& c)
{
	ed.SyncKnotEditorBuffer(false);
	int expectedKnots = static_cast<int>(c.controlPoints.size()) + c.EffectiveDegree() + 1;
	ImGui::TextDisabled("Knots (%d = M+p+1):", expectedKnots);
	ImGui::PushItemWidth(-64.0f);
	bool submitted = ImGui::InputText("##knots", ed.knotBuffer, sizeof(ed.knotBuffer), ImGuiInputTextFlags_EnterReturnsTrue);
	ImGui::PopItemWidth();
	ImGui::SameLine();
	if (ImGui::Button("Apply") || submitted) {
		std::string err;
		if (c.ParseKnotString(ed.knotBuffer, &err)) {
			ed.knotError.clear();
			ed.SyncKnotEditorBuffer(true);
		}
		else {
			ed.knotError = err;
		}
	}
	if (!ed.knotError.empty())
		ImGui::TextColored(kErrorColor, "%s", ed.knotError.c_str());
}

static void DrawNurbsWeights(Editor& ed, NurbsCurve& c)
{
	c.SyncParameters();
	if (!ed.selectedPoints.empty()) {
		int idx = ed.selectedPoints.front();
		float w = (idx >= 0 && idx < (int)c.weights.size()) ? c.weights[idx] : 1.0f;
		if (ImGui::SliderFloat("Weight w", &w, 0.05f, 10.0f, "%.3f", ImGuiSliderFlags_Logarithmic)) {
			for (int i : ed.selectedPoints) c.SetWeight(i, w);
			if (ed.useLocalUpdate) c.UpdateLocalForPoints(ed.selectedPoints, ed.numPoints);
			else                   c.InvalidateCache();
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

// Cox-de Boor basis functions B_{i,p}(t)
static void DrawBasisPlot(Editor& ed, const NurbsCurve& c)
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

	// Knot lines
	for (size_t k = p; k <= (size_t)m; ++k) {
		float u = static_cast<float>((c.knots[k] - tMin) / (tMax - tMin));
		float x = p0.x + 4.0f + u * (plotSize.x - 8.0f);
		dl->AddLine(ImVec2(x, p0.y + 4.0f), ImVec2(x, p1.y - 4.0f), IM_COL32(55, 60, 75, 180));
	}

	const int samples = 90;
	for (int i = 0; i < m; ++i) {
		bool isSel = std::find(ed.selectedPoints.begin(), ed.selectedPoints.end(), i) != ed.selectedPoints.end();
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
				p1.y - 6.0f - static_cast<float>(std::clamp(b, 0.0, 1.0)) * (plotSize.y - 12.0f));
			if (s > 0) dl->AddLine(prevPt, pt, col, thickness);
			prevPt = pt;
		}
	}
	ImGui::TextDisabled("Domain [%.2f, %.2f]  |  red = selected point B_{k,%d}(t)", tMin, tMax, p);
}

static void DrawSplineOptions(Editor& ed, NurbsCurve& c)
{
	int maxDeg = std::max(1, static_cast<int>(c.controlPoints.size()) - 1);
	int deg = c.degree;
	if (ImGui::SliderInt("Degree p", &deg, 1, std::max(5, maxDeg))) {
		c.degree = std::max(1, deg);
		c.InvalidateCache();
		c.SyncParameters();
		ed.SyncKnotEditorBuffer(true);
	}
	if (c.degree > maxDeg && c.controlPoints.size() >= 2)
		ImGui::TextDisabled("Effective degree: %d (need %d+ pts for p=%d)", c.EffectiveDegree(), c.degree + 1, c.degree);

	const char* knotModes[] = { "Uniform (t_i = i)", "Clamped (endpoints)", "Custom (non-uniform)" };
	int km = static_cast<int>(c.knotMode);
	if (ImGui::Combo("Knot vector", &km, knotModes, IM_ARRAYSIZE(knotModes))) {
		c.knotMode = static_cast<KnotMode>(km);
		c.InvalidateCache();
		c.SyncParameters();
		ed.SyncKnotEditorBuffer(true);
	}
	HelpMarker("Uniform: t_i = i.\nClamped: ends repeated p+1 times (interpolates first & last control points).\nCustom: edit knots manually below.");

	if (c.controlPoints.size() >= 2) {
		if (ImGui::Button("Non-uniform preset")) {
			int m = static_cast<int>(c.controlPoints.size());
			c.SetCustomKnots(NurbsCurve::MakeNonUniformKnots(m, c.EffectiveDegree()));
			ed.SyncKnotEditorBuffer(true);
		}
		ImGui::SameLine();
		ImGui::Checkbox("Plot B_i,p", &ed.showBasisPlot);

		DrawKnotEditor(ed, c);

		ImGui::BeginDisabled(ed.selectedPoints.size() != 1);
		if (ImGui::Button("Interp. knot (x p)")) {
			c.InterpolatePointByKnot(ed.selectedPoints[0]);
			ed.SyncKnotEditorBuffer(true);
		}
		ImGui::SetItemTooltip("Repeat interior knot p times -> curve passes through selected point");
		ImGui::SameLine();
		if (ImGui::Button("Interp. point (x p)")) {
			c.InterpolatePointByRepetition(ed.selectedPoints[0]);
			ed.SyncKnotEditorBuffer(true);
		}
		ImGui::SetItemTooltip("Repeat selected control point p times -> curve passes through it");
		ImGui::EndDisabled();
	}

	if (c.Kind() == CurveKind::Nurbs && !c.controlPoints.empty()) DrawNurbsWeights(ed, c);
	if (ed.showBasisPlot) DrawBasisPlot(ed, c);

	const LocalUpdateStats& st = c.LastLocalUpdate();
	if (st.totalSamples > 0) {
		if (st.wasPartial)
			ImGui::TextColored(ImVec4(0.35f, 1.0f, 0.45f, 1.0f), "Local update: %d/%d pts (spans %d..%d) in %.1f us",
				st.updatedSamples, st.totalSamples, st.spanStart, st.spanEnd, st.microseconds);
		else
			ImGui::TextDisabled("Full eval: %d/%d pts in %.1f us", st.updatedSamples, st.totalSamples, st.microseconds);
	}
}

static void DrawExactTransform(Editor& ed)
{
	static glm::vec2 translate(50.0f, 0.0f);
	static float     angleDeg = 15.0f;
	static glm::vec2 scale(1.2f, 1.2f);
	static glm::vec2 shear(0.2f, 0.0f);

	auto& ctrl = ed.selected->curve->controlPoints;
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
		ed.selected->curve->InvalidateCache();
	}
	ImGui::TextDisabled("Rotate / scale / shear around the curve center");
}

static void DrawSelectedCurveSection(Editor& ed)
{
	if (!ed.selected || !ed.selected->curve) return;
	NurbsCurve& c = *ed.selected->curve;

	ImGui::SeparatorText("Selected curve");
	ImGui::Text("%s  |  %d pts (%d sel)", c.TypeName(), (int)c.controlPoints.size(), (int)ed.selectedPoints.size());

	ImGui::BeginDisabled(ed.selectedPoints.empty());
	if (ImGui::Button("Duplicate (D)")) ed.DuplicateSelectedPoints();
	ImGui::SetItemTooltip("Repeat selected control points");
	ImGui::SameLine();
	if (ImGui::Button("Delete pts (Del)")) ed.DeleteSelectedPoints();
	ImGui::EndDisabled();

	if (BezierCurve* bc = AsBezier(ed.selected)) DrawBezierOptions(ed, *bc);
	else                                         DrawSplineOptions(ed, c);

	if (!c.controlPoints.empty() && ImGui::TreeNode("Exact transform")) {
		DrawExactTransform(ed);
		ImGui::TreePop();
	}
}

static void DrawDisplaySection(Editor& ed, double evalMicroseconds)
{
	if (!ImGui::CollapsingHeader("Display", ImGuiTreeNodeFlags_DefaultOpen)) return;

	int method = static_cast<int>(ed.bezierMethod);
	if (ImGui::Combo("Bezier method", &method, "De Casteljau\0Direct (Bernstein + Pascal)\0Cox-de-Boor (NURBS)\0"))
		ed.SetBezierMethod(static_cast<BezierEvalMethod>(method));

	if (ImGui::SliderInt("Curve points", &ed.numPoints, 2, 2000)) ed.InvalidateAllCurves();
	HelpMarker("+ / - keys: change by 10.\nStep = (tMax - tMin) / (points - 1).");
	ImGui::TextDisabled("Step %.4f  |  eval %.0f us", 1.0f / (ed.numPoints - 1), evalMicroseconds);

	ImGui::Checkbox("Control polygon", &ed.showPolygon);
	ImGui::SameLine();
	ImGui::Checkbox("Transform box", &ed.showGizmo);
	ImGui::Checkbox("Local partial update (Bonus)", &ed.useLocalUpdate);
	HelpMarker("When moving a control point on a B-Spline / NURBS,\nrecomputes ONLY the p+1 affected knot spans.");
	if (ed.useLocalUpdate) ImGui::Checkbox("Highlight updated p+1 spans", &ed.highlightLocalSpans);
}

static void DrawConicsSection(Editor& ed)
{
	static float circleR = 120.0f;
	static float ellRx = 150.0f, ellRy = 85.0f, ellRot = 0.0f;
	static float parW = 140.0f, parH = -130.0f, parRot = 0.0f;
	static float hypA = 55.0f, hypB = 75.0f, hypU = 1.3f, hypRot = 0.0f;

	if (!ImGui::CollapsingHeader("Conics (exact NURBS)")) return;

	glm::vec2 center = ed.CanvasCenterWorld();
	float invZoom = ed.PixelSize();

	ImGui::PushItemWidth(135.0f);
	ImGui::DragFloat("##cr", &circleR, 1.0f, 10.0f, 600.0f, "r = %.0f"); ImGui::SameLine();
	if (ImGui::Button("Circle", ImVec2(-FLT_MIN, 0)))
		ed.SelectCurve(ed.curves.PushBack(Conics::CreateCircle(center, circleR * invZoom)));

	float ellAxes[2] = { ellRx, ellRy };
	if (ImGui::DragFloat2("##er", ellAxes, 1.0f, 10.0f, 600.0f, "%.0f")) { ellRx = ellAxes[0]; ellRy = ellAxes[1]; }
	ImGui::SameLine();
	if (ImGui::Button("Ellipse", ImVec2(-FLT_MIN, 0)))
		ed.SelectCurve(ed.curves.PushBack(Conics::CreateEllipse(center, ellRx * invZoom, ellRy * invZoom, glm::radians(ellRot))));
	ImGui::DragFloat("Ellipse rot", &ellRot, 1.0f, -180.0f, 180.0f, "%.0f deg");

	float parDims[2] = { parW, parH };
	if (ImGui::DragFloat2("##pr", parDims, 1.0f, -600.0f, 600.0f, "%.0f")) { parW = parDims[0]; parH = parDims[1]; }
	ImGui::SameLine();
	if (ImGui::Button("Parabola", ImVec2(-FLT_MIN, 0)))
		ed.SelectCurve(ed.curves.PushBack(Conics::CreateParabola(center, parW * invZoom, parH * invZoom, glm::radians(parRot))));
	ImGui::DragFloat("Parabola rot", &parRot, 1.0f, -180.0f, 180.0f, "%.0f deg");

	float hypAxes[2] = { hypA, hypB };
	if (ImGui::DragFloat2("##hr", hypAxes, 1.0f, 10.0f, 400.0f, "%.0f")) { hypA = hypAxes[0]; hypB = hypAxes[1]; }
	ImGui::SameLine();
	if (ImGui::Button("Hyperbola", ImVec2(-FLT_MIN, 0))) {
		ed.curves.PushBack(Conics::CreateHyperbolaBranch(center, hypA * invZoom, hypB * invZoom, hypU, true, glm::radians(hypRot)));
		ed.SelectCurve(ed.curves.PushBack(Conics::CreateHyperbolaBranch(center, hypA * invZoom, hypB * invZoom, hypU, false, glm::radians(hypRot))));
	}
	ImGui::DragFloat("Hyp. range u", &hypU, 0.05f, 0.2f, 2.5f, "%.2f");
	ImGui::DragFloat("Hyp. rot", &hypRot, 1.0f, -180.0f, 180.0f, "%.0f deg");
	ImGui::PopItemWidth();
}

static void DrawClippingSection(Editor& ed)
{
	if (!ImGui::CollapsingHeader("Clipping and filling")) return;

	ImGui::TextDisabled("Applies to closed curves (Bezier / Circle / Ellipse)");
	ImGui::Checkbox("Fill (scanline)", &ed.fillEnabled);
	ImGui::SameLine();
	if (ImGui::Checkbox("Clip", &ed.clipEnabled) && ed.clipEnabled && ed.clipWindow.empty()) ed.SetDefaultWindow();
	if (ImGui::Button(ed.editWindow ? "Done (Enter)" : "Draw window")) {
		ed.editWindow = !ed.editWindow;
		if (ed.editWindow) { ed.clipWindow.clear(); ed.clipEnabled = true; }
	}
	ImGui::SameLine();
	if (ImGui::Button("Default window")) { ed.SetDefaultWindow(); ed.clipEnabled = true; ed.editWindow = false; }
	if ((ed.clipEnabled || ed.editWindow) && !ed.WindowIsValid())
		ImGui::TextColored(kErrorColor, "The window must be convex (3+ vertices)");
}

static void DrawHullsSection(Editor& ed)
{
	if (!ImGui::CollapsingHeader("Convex hulls and intersections")) return;

	ImGui::Checkbox("Show convex hulls (Jarvis)", &ed.showHulls);
	ImGui::Checkbox("Bezier intersections", &ed.showIntersections);
	if (ed.showIntersections) {
		if (AsBezier(ed.selected)) ImGui::Text("%d hulls overlap, %d intersection points", ed.hullOverlaps, (int)ed.intersections.size());
		else                       ImGui::TextDisabled("Select a Bezier curve first");
	}
}

static void DrawDemosSection()
{
	if (!ImGui::CollapsingHeader("Demos", ImGuiTreeNodeFlags_DefaultOpen)) return;

	if (Scripting::DemoCount() == 0) ImGui::TextDisabled("No demo loaded (scripts/demos.lua)");
	for (int i = 0; i < Scripting::DemoCount(); ++i) {
		ImGui::PushID(i);
		if (ImGui::Button(Scripting::DemoTitle(i).c_str(), ImVec2(-FLT_MIN, 0))) Scripting::RunDemo(i);
		ImGui::PopID();
	}
}

static void DrawScriptsSection()
{
	bool hasError = !Scripting::LastError().empty();
	if (hasError) ImGui::SetNextItemOpen(true);
	if (!ImGui::CollapsingHeader("Lua scripts")) return;

	ImGui::TextDisabled("%s", Scripting::ScriptsFolder().empty() ? "scripts/ not found" : Scripting::ScriptsFolder().c_str());
	if (ImGui::Button("Reload (F5)", ImVec2(-FLT_MIN, 0))) Scripting::Reload();
	ImGui::SetItemTooltip("input.lua: keyboard shortcuts\ndemos.lua: the Demos buttons");
	if (hasError) {
		ImGui::PushTextWrapPos(0.0f);
		ImGui::TextColored(kErrorColor, "%s", Scripting::LastError().c_str());
		ImGui::PopTextWrapPos();
	}
}

static void DrawControlsSection()
{
	if (!ImGui::CollapsingHeader("Controls")) return;
	if (!ImGui::BeginTable("controls", 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp)) return;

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
		{ "F5", "Reload the Lua scripts" },
	};
	for (auto& r : rows) {
		ImGui::TableNextRow();
		ImGui::TableNextColumn(); ImGui::TextUnformatted(r[0]);
		ImGui::TableNextColumn(); ImGui::TextDisabled("%s", r[1]);
	}
	ImGui::EndTable();
}

static void DrawSidebar(Editor& ed, double evalMicroseconds)
{
	ImVec2 display = ImGui::GetIO().DisplaySize;
	ImGui::SetNextWindowPos(ImVec2(0, 0));
	ImGui::SetNextWindowSize(ImVec2(kSidebarWidth, display.y - kStatusBarHeight));
	ImGui::Begin("Curves editor (Bezier / B-Spline / NURBS)", nullptr,
		ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings);
	ImGui::PushItemWidth(-125.0f);

	DrawCurvesSection(ed);
	DrawSelectedCurveSection(ed);
	ImGui::Spacing();
	DrawDisplaySection(ed, evalMicroseconds);
	DrawConicsSection(ed);
	DrawClippingSection(ed);
	DrawHullsSection(ed);
	DrawDemosSection();
	DrawControlsSection();
	DrawScriptsSection();

	ImGui::PopItemWidth();
	ImGui::End();
}

static const char* ContextHint(const Editor& ed, const HoverInfo& hover)
{
	if (ed.editWindow) return "Clipping window: click to add a vertex  |  right click: undo  |  Enter: done";

	GizmoHandle handle = hover.handle;
	switch (Input::CurrentAction()) {
	case DragAction::ClickOrPan:
	case DragAction::Pan:        return "Panning the view";
	case DragAction::MovePoints: return "Moving selected points (only p+1 spans recomputed on B-Spline/NURBS)";
	case DragAction::Gizmo:      handle = Input::ActiveHandle(); break;
	default:
		if (ImGui::GetIO().WantCaptureMouse) return "";
		if (hover.overPoint) return "Drag: move  |  Ctrl+click: multi-select  |  right click: delete  |  D: duplicate";
		break;
	}

	switch (handle) {
	case GizmoHandle::Body:        return "Drag: move the curve  |  click: add a point";
	case GizmoHandle::Rotate:      return "Drag: rotate around the center";
	case GizmoHandle::ScaleTL: case GizmoHandle::ScaleTR:
	case GizmoHandle::ScaleBL: case GizmoHandle::ScaleBR:
		return "Drag: scale from the opposite corner  |  Shift: keep proportions";
	case GizmoHandle::ShearTop: case GizmoHandle::ShearBottom:
	case GizmoHandle::ShearLeft: case GizmoHandle::ShearRight:
		return "Drag: shear (the opposite edge stays fixed)";
	default:
		return ed.selected ? "Click: add a point to the selected curve  |  drag: pan  |  wheel: zoom"
		                   : "Click: start a new curve  |  drag: pan  |  wheel: zoom";
	}
}

static void DrawStatusBar(const Editor& ed, const HoverInfo& hover, double evalMicroseconds)
{
	ImVec2 display = ImGui::GetIO().DisplaySize;
	ImGui::SetNextWindowPos(ImVec2(0, display.y - kStatusBarHeight));
	ImGui::SetNextWindowSize(ImVec2(display.x, kStatusBarHeight));
	ImGui::Begin("##status", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove |
		ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav);

	ImGui::TextUnformatted(ContextHint(ed, hover));

	char right[96];
	std::snprintf(right, sizeof(right), "%d curves   |   zoom %.0f%%   |   %.0f us",
		ed.curves.Size(), ed.camera.zoom * 100.0f, evalMicroseconds);
	ImGui::SameLine(display.x - ImGui::CalcTextSize(right).x - 12.0f);
	ImGui::TextDisabled("%s", right);

	ImGui::End();
}

namespace EditorUI
{
	void Init(GLFWwindow* window)
	{
		IMGUI_CHECKVERSION();
		ImGui::CreateContext();
		ImGui::GetIO().ConfigFlags |= ImGuiConfigFlags_NoMouseCursorChange;

		ImGui::StyleColorsDark();
		ImGuiStyle& style = ImGui::GetStyle();
		style.FrameRounding = 4.0f;
		style.GrabRounding = 4.0f;
		style.WindowRounding = 0.0f;
		style.FramePadding = ImVec2(8.0f, 4.0f);
		style.ItemSpacing = ImVec2(8.0f, 6.0f);

		ImGui_ImplGlfw_InitForOpenGL(window, true);
		ImGui_ImplOpenGL3_Init("#version 330");
	}

	void Shutdown()
	{
		ImGui_ImplOpenGL3_Shutdown();
		ImGui_ImplGlfw_Shutdown();
		ImGui::DestroyContext();
	}

	void BeginFrame()
	{
		ImGui_ImplOpenGL3_NewFrame();
		ImGui_ImplGlfw_NewFrame();
		ImGui::NewFrame();
	}

	void Draw(Editor& ed, const HoverInfo& hover, double evalMicroseconds)
	{
		DrawSidebar(ed, evalMicroseconds);
		DrawStatusBar(ed, hover, evalMicroseconds);
	}

	void EndFrame()
	{
		ImGui::Render();
		ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
	}
}
