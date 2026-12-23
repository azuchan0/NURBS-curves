#pragma once
#include <string>
#include <vector>
#include <glm/glm.hpp>
#include "Camera2D.h"
#include "Gizmo.h"
#include "CurveList.h"
#include "NurbsCurve.h"
#include "Bezier.h"

// Pixels
constexpr float kSidebarWidth    = 350.0f;
constexpr float kStatusBarHeight = 28.0f;
constexpr float kPickRadius      = 8.0f;
constexpr float kGizmoPadding    = 12.0f;

// Editor state and editing actions (no ImGui, no graphics API)
struct Editor
{
	CurveList  curves;
	CurveNode* selected = nullptr;
	std::vector<int> selectedPoints;
	CurveKind  newCurveKind = CurveKind::BSpline;

	int  numPoints = 150;
	BezierEvalMethod bezierMethod = BezierEvalMethod::Casteljau;
	bool showPolygon = true;
	bool showGizmo = true;
	bool useLocalUpdate = true;          // recompute only the p+1 affected spans
	bool highlightLocalSpans = true;
	bool showBasisPlot = false;

	std::vector<glm::vec2> clipWindow;   // convex, world space
	bool editWindow = false;             // clicks add window vertices
	bool clipEnabled = false;
	bool fillEnabled = false;

	bool showHulls = false;
	bool showIntersections = false;
	std::vector<glm::vec2> intersections;
	int  hullOverlaps = 0;

	char        knotBuffer[1024] = "";
	CurveNode*  knotBufferCurve = nullptr;
	std::string knotBufferSnapshot;
	std::string knotError;

	Camera2D  camera;
	glm::vec2 windowSize = glm::vec2(1.0f);

	void SelectCurve(CurveNode* node);
	void SyncKnotEditorBuffer(bool force = false);

	CurveNode* CreateCurveOfKind(CurveKind kind);
	void AddPoint(glm::vec2 world);
	void DeleteSelectedCurve();
	void DeleteSelectedPoints();
	void DuplicateSelectedPoints();
	void SetBezierMethod(BezierEvalMethod method);
	void InvalidateAllCurves();

	void ApplyJoins();
	void UpdateIntersections();

	bool WindowIsValid() const;
	void SetDefaultWindow();

	bool HasGizmo() const;
	Box  CurrentBox() const;

	glm::vec2 CanvasCenterWorld() const;
	float     PixelSize() const { return 1.0f / camera.zoom; }
};

BezierCurve* AsBezier(CurveNode* node);
int FindPointAt(const std::vector<glm::vec2>& ctrl, glm::vec2 mouse, float radius);
