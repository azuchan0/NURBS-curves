#pragma once
#include <vector> 
#include <glm/vec2.hpp>

namespace Bezier {
	std::vector<double> PascalRow(int n);
	std::vector<glm::vec2> computeBezierCurve(const std::vector<glm::vec2>& controlPoints, int numPoints);
	std::vector<glm::vec2> computeCasteljauCurve(const std::vector<glm::vec2>& controlPoints, int numPoints);
}


