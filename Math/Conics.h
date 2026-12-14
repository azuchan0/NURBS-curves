#pragma once
#include <memory>
#include <glm/vec2.hpp>
#include "NurbsCurve.h"

// Exact quadratic rational NURBS representations of the four conic sections (Partie 2.7):
//   - Circle    : 9 control points, weights [1, sqrt(2)/2, 1, ...], knots [0,0,0, 0.25,0.25, 0.5,0.5, 0.75,0.75, 1,1,1]
//   - Ellipse   : same construction with semi-axes (rx, ry) and optional rotation
//   - Parabola  : 3 control points, weights [1, 1, 1], knots [0,0,0, 1,1,1]
//   - Hyperbola : 3 control points per branch, weights [1, cosh(maxU), 1] (w1 > 1), knots [0,0,0, 1,1,1]
namespace Conics {
	std::unique_ptr<NurbsCurve> CreateCircle(glm::vec2 center, float radius);
	std::unique_ptr<NurbsCurve> CreateEllipse(glm::vec2 center, float rx, float ry, float rotationRad = 0.0f);
	std::unique_ptr<NurbsCurve> CreateParabola(glm::vec2 vertex, float halfWidth, float height, float rotationRad = 0.0f);
	std::unique_ptr<NurbsCurve> CreateHyperbolaBranch(glm::vec2 center, float a, float b, float maxU,
		bool rightBranch = true, float rotationRad = 0.0f);
}
