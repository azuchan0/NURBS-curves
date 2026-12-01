#pragma once
#include <vector>
#include <glm/glm.hpp>

// Axis-aligned bounding box of a set of points
struct Box
{
	glm::vec2 min, max;
	glm::vec2 Center() const { return (min + max) * 0.5f; }
};

enum class GizmoHandle
{
	None, Body, Rotate,
	ScaleTL, ScaleTR, ScaleBL, ScaleBR,          // corners: scale around the opposite corner
	ShearTop, ShearBottom, ShearLeft, ShearRight // edge middles: shear, the opposite edge stays fixed
};

// Transform gizmo drawn around the selected curve. Every function works in world space;
// 'pixel' = size of one screen pixel in world units (1 / zoom), so handles keep a constant screen size.
namespace Gizmo
{
	Box         ComputeBox(const std::vector<glm::vec2>& points, float padding);
	GizmoHandle HitTest(const Box& box, glm::vec2 mouse, float pixel);
	glm::mat3   BuildTransform(GizmoHandle handle, const Box& box, glm::vec2 start, glm::vec2 mouse, bool uniform);

	void AppendFrame(const Box& box, float pixel, std::vector<glm::vec2>& lines);                     // GL_LINES pairs
	void AppendHandle(GizmoHandle handle, const Box& box, float pixel, std::vector<glm::vec2>& lines); // GL_LINES pairs
}
