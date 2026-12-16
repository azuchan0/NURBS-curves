#pragma once
#include "LineRenderer.h"
#include "Input.h"

struct Editor;
struct CurveNode;

class SceneRenderer
{
public:
	bool Init();
	void Shutdown();

	// Returns the curve evaluation time in microseconds
	double Draw(Editor& ed, const HoverInfo& hover, int framebufferW, int framebufferH);

private:
	double DrawCurve(Editor& ed, CurveNode* node);
	void   DrawControlPolygon(Editor& ed, CurveNode* node);
	void   DrawPointLabels(Editor& ed, CurveNode* node);
	void   DrawConvexHulls(Editor& ed);
	void   DrawClipWindow(Editor& ed);
	void   DrawGizmo(Editor& ed, const HoverInfo& hover);

	LineRenderer m_lines;
};
