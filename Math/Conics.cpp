#include "Conics.h"
#include <algorithm>
#include <cmath>

static glm::vec2 RotatePoint(glm::vec2 p, float angleRad)
{
	if (angleRad == 0.0f) return p;
	float c = std::cos(angleRad);
	float s = std::sin(angleRad);
	return { c * p.x - s * p.y, s * p.x + c * p.y };
}

std::unique_ptr<NurbsCurve> Conics::CreateCircle(glm::vec2 center, float radius)
{
	auto curve = CreateEllipse(center, radius, radius, 0.0f);
	curve->label = "Circle";
	return curve;
}

std::unique_ptr<NurbsCurve> Conics::CreateEllipse(glm::vec2 center, float rx, float ry, float rotationRad)
{
	rx = std::max(1e-3f, std::abs(rx));
	ry = std::max(1e-3f, std::abs(ry));

	auto curve = std::make_unique<NurbsCurve>(2, KnotMode::Custom);
	curve->label = "Ellipse";

	const float wDiag = std::sqrt(2.0f) * 0.5f;   // cos(pi / 4) = sqrt(2) / 2
	const glm::vec2 localPts[9] = {
		{  rx,  0.0f },
		{  rx,  ry   },
		{ 0.0f, ry   },
		{ -rx,  ry   },
		{ -rx,  0.0f },
		{ -rx, -ry   },
		{ 0.0f,-ry   },
		{  rx, -ry   },
		{  rx,  0.0f }
	};
	const float w[9] = { 1.0f, wDiag, 1.0f, wDiag, 1.0f, wDiag, 1.0f, wDiag, 1.0f };

	curve->controlPoints.reserve(9);
	curve->weights.reserve(9);
	for (int i = 0; i < 9; ++i) {
		curve->controlPoints.push_back(center + RotatePoint(localPts[i], rotationRad));
		curve->weights.push_back(w[i]);
	}

	// 9 control points, degree 2 -> 12 knots, 4 quarter-ellipse arcs joined at knots 0.25, 0.5, 0.75 (mult 2)
	curve->SetCustomKnots({ 0.0, 0.0, 0.0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1.0, 1.0, 1.0 });
	return curve;
}

std::unique_ptr<NurbsCurve> Conics::CreateParabola(glm::vec2 vertex, float halfWidth, float height, float rotationRad)
{
	halfWidth = std::max(1e-3f, std::abs(halfWidth));

	auto curve = std::make_unique<NurbsCurve>(2, KnotMode::Custom);
	curve->label = "Parabola";

	// Local equation: y = (height / halfWidth^2) * x^2, for x in [-halfWidth, +halfWidth]
	// At t = 0.5: x = 0, y = 0.25*h + 0.5*(-h) + 0.25*h = 0 (exact vertex!)
	const glm::vec2 localPts[3] = {
		{ -halfWidth,  height },
		{  0.0f,      -height },
		{  halfWidth,  height }
	};
	for (int i = 0; i < 3; ++i) {
		curve->controlPoints.push_back(vertex + RotatePoint(localPts[i], rotationRad));
		curve->weights.push_back(1.0f);
	}
	curve->SetCustomKnots({ 0.0, 0.0, 0.0, 1.0, 1.0, 1.0 });
	return curve;
}

std::unique_ptr<NurbsCurve> Conics::CreateHyperbolaBranch(glm::vec2 center, float a, float b, float maxU,
	bool rightBranch, float rotationRad)
{
	a = std::max(1e-3f, std::abs(a));
	b = std::max(1e-3f, std::abs(b));
	maxU = std::max(0.1f, std::abs(maxU));

	auto curve = std::make_unique<NurbsCurve>(2, KnotMode::Custom);
	curve->label = rightBranch ? "Hyperbola (+)" : "Hyperbola (-)";

	// Exact hyperbolic arc of (x/a)^2 - (y/b)^2 = 1 for u in [-maxU, +maxU]:
	//   x = sign * a * cosh(u),  y = b * sinh(u)
	// Middle control point is intersection of endpoint tangents: (sign * a / cosh(maxU), 0)
	// Middle weight w1 = cosh(maxU) > 1 yields exact hyperbola for all t in [0, 1].
	const float c = std::cosh(maxU);
	const float s = std::sinh(maxU);
	const float sign = rightBranch ? 1.0f : -1.0f;

	const glm::vec2 localPts[3] = {
		{ sign * a * c, -b * s },
		{ sign * a / c,  0.0f  },
		{ sign * a * c,  b * s }
	};
	const float w[3] = { 1.0f, c, 1.0f };

	for (int i = 0; i < 3; ++i) {
		curve->controlPoints.push_back(center + RotatePoint(localPts[i], rotationRad));
		curve->weights.push_back(w[i]);
	}
	curve->SetCustomKnots({ 0.0, 0.0, 0.0, 1.0, 1.0, 1.0 });
	return curve;
}
