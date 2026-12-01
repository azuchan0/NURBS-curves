#include "Gizmo.h"
#include "Transform2D.h"
#include <cmath>

static const float kHandleHalf   = 5.0f;    // pixels
static const float kHitTolerance = 4.0f;    // pixels added around each handle
static const float kRotateOffset = 30.0f;   // pixels above the box

static glm::vec2 HandlePosition(GizmoHandle h, const Box& b, float pixel)
{
	glm::vec2 c = b.Center();
	switch (h) {
	case GizmoHandle::ScaleTL:     return { b.min.x, b.min.y };
	case GizmoHandle::ScaleTR:     return { b.max.x, b.min.y };
	case GizmoHandle::ScaleBL:     return { b.min.x, b.max.y };
	case GizmoHandle::ScaleBR:     return { b.max.x, b.max.y };
	case GizmoHandle::ShearTop:    return { c.x, b.min.y };
	case GizmoHandle::ShearBottom: return { c.x, b.max.y };
	case GizmoHandle::ShearLeft:   return { b.min.x, c.y };
	case GizmoHandle::ShearRight:  return { b.max.x, c.y };
	case GizmoHandle::Rotate:      return { c.x, b.min.y - kRotateOffset * pixel };   // Y points down: min.y is the top
	default:                       return c;
	}
}

Box Gizmo::ComputeBox(const std::vector<glm::vec2>& points, float padding)
{
	Box b{ points[0], points[0] };
	for (const glm::vec2& p : points) {
		b.min = glm::min(b.min, p);
		b.max = glm::max(b.max, p);
	}
	b.min -= glm::vec2(padding);
	b.max += glm::vec2(padding);
	return b;
}

GizmoHandle Gizmo::HitTest(const Box& box, glm::vec2 mouse, float pixel)
{
	static const GizmoHandle handles[] = {
		GizmoHandle::Rotate,
		GizmoHandle::ScaleTL, GizmoHandle::ScaleTR, GizmoHandle::ScaleBL, GizmoHandle::ScaleBR,
		GizmoHandle::ShearTop, GizmoHandle::ShearBottom, GizmoHandle::ShearLeft, GizmoHandle::ShearRight,
	};
	float reach = (kHandleHalf + kHitTolerance) * pixel;
	for (GizmoHandle h : handles) {
		glm::vec2 d = glm::abs(mouse - HandlePosition(h, box, pixel));
		if (d.x <= reach && d.y <= reach) return h;
	}
	if (mouse.x >= box.min.x && mouse.x <= box.max.x && mouse.y >= box.min.y && mouse.y <= box.max.y)
		return GizmoHandle::Body;
	return GizmoHandle::None;
}

// Returns b / a, or 1 when a is too small (avoids dividing by ~0 on a flat box)
static float SafeRatio(float b, float a)
{
	return std::abs(a) > 1e-4f ? b / a : 1.0f;
}

glm::mat3 Gizmo::BuildTransform(GizmoHandle h, const Box& box, glm::vec2 start, glm::vec2 mouse, bool uniform)
{
	using namespace Transform2D;
	glm::vec2 c = box.Center();

	switch (h) {
	case GizmoHandle::Body:
		return Translation(mouse - start);

	case GizmoHandle::Rotate: {
		glm::vec2 a = start - c, b = mouse - c;
		return AroundPivot(Rotation(std::atan2(b.y, b.x) - std::atan2(a.y, a.x)), c);
	}

	case GizmoHandle::ScaleTL: case GizmoHandle::ScaleTR:
	case GizmoHandle::ScaleBL: case GizmoHandle::ScaleBR: {
		// Pivot = opposite corner, so the dragged corner follows the mouse
		glm::vec2 pivot = 2.0f * c - HandlePosition(h, box, 0.0f);
		glm::vec2 from = start - pivot, to = mouse - pivot;
		glm::vec2 s(SafeRatio(to.x, from.x), SafeRatio(to.y, from.y));
		if (uniform) s = glm::vec2(SafeRatio(glm::dot(to, from), glm::dot(from, from)));   // keep proportions
		return AroundPivot(Scale(s), pivot);
	}

	// Shear: the opposite edge stays fixed, the dragged edge moves exactly with the mouse
	case GizmoHandle::ShearTop:
	case GizmoHandle::ShearBottom: {
		glm::vec2 pivot(c.x, h == GizmoHandle::ShearTop ? box.max.y : box.min.y);
		return AroundPivot(Shear(SafeRatio(mouse.x - start.x, start.y - pivot.y), 0.0f), pivot);
	}
	case GizmoHandle::ShearLeft:
	case GizmoHandle::ShearRight: {
		glm::vec2 pivot(h == GizmoHandle::ShearLeft ? box.max.x : box.min.x, c.y);
		return AroundPivot(Shear(0.0f, SafeRatio(mouse.y - start.y, start.x - pivot.x)), pivot);
	}

	default:
		return glm::mat3(1.0f);
	}
}

static void AddSegment(std::vector<glm::vec2>& lines, glm::vec2 a, glm::vec2 b)
{
	lines.push_back(a);
	lines.push_back(b);
}

void Gizmo::AppendFrame(const Box& b, float pixel, std::vector<glm::vec2>& lines)
{
	glm::vec2 tl = b.min, br = b.max, tr(b.max.x, b.min.y), bl(b.min.x, b.max.y);
	AddSegment(lines, tl, tr);
	AddSegment(lines, tr, br);
	AddSegment(lines, br, bl);
	AddSegment(lines, bl, tl);
	AddSegment(lines, HandlePosition(GizmoHandle::ShearTop, b, pixel), HandlePosition(GizmoHandle::Rotate, b, pixel));
}

void Gizmo::AppendHandle(GizmoHandle h, const Box& b, float pixel, std::vector<glm::vec2>& lines)
{
	if (h == GizmoHandle::None || h == GizmoHandle::Body) return;
	glm::vec2 p = HandlePosition(h, b, pixel);
	float r = kHandleHalf * pixel;

	if (h == GizmoHandle::Rotate) {                      // circle
		const int n = 16;
		for (int i = 0; i < n; ++i) {
			float a0 = 6.2831853f * i / n, a1 = 6.2831853f * (i + 1) / n;
			AddSegment(lines, p + r * glm::vec2(std::cos(a0), std::sin(a0)), p + r * glm::vec2(std::cos(a1), std::sin(a1)));
		}
	}
	else if (h >= GizmoHandle::ShearTop) {               // diamond
		glm::vec2 u(0, -r), d(0, r), l(-r, 0), rr(r, 0);
		AddSegment(lines, p + u, p + rr);
		AddSegment(lines, p + rr, p + d);
		AddSegment(lines, p + d, p + l);
		AddSegment(lines, p + l, p + u);
	}
	else {                                               // square
		glm::vec2 a(-r, -r), b2(r, -r), c(r, r), d(-r, r);
		AddSegment(lines, p + a, p + b2);
		AddSegment(lines, p + b2, p + c);
		AddSegment(lines, p + c, p + d);
		AddSegment(lines, p + d, p + a);
	}
}
