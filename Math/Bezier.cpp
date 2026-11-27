#include "Bezier.h"
#include <cmath>
#include <glm/glm.hpp>

// Row n of Pascal's triangle: C(n,0) ... C(n,n)
// Built by successive additions: C(k,i) = C(k-1,i-1) + C(k-1,i)
std::vector<double> Bezier::PascalRow(int n) {
	std::vector<double> row(n + 1, 0.0);
	row[0] = 1.0;                          // row 0: [1]
	for (int k = 1; k <= n; ++k) {         // build row k from row k-1
		for (int i = k; i > 0; --i) {      // right to left so row[i-1] is not overwritten yet
			row[i] += row[i - 1];
		}
	}
	return row;
}

// Bezier curve computation using Bernstein polynomials
std::vector<glm::vec2> Bezier::computeBezierCurve(const std::vector<glm::vec2>& controlPoints, int numPoints) {
	if (controlPoints.size() < 2 || numPoints < 2) return {};

	int n = static_cast<int>(controlPoints.size()) - 1;
	std::vector<double> coefficients = PascalRow(n);
	std::vector<glm::vec2> curvePoints(numPoints);
	for (int i = 0; i < numPoints; ++i) {
		double t = static_cast<double>(i) / (numPoints - 1);
		glm::dvec2 point(0.0);                       
		for (int j = 0; j <= n; ++j) {
			double bernstein = coefficients[j] * std::pow(t, j) * std::pow(1.0 - t, n - j);
			point += bernstein * glm::dvec2(controlPoints[j]);
		}
		curvePoints[i] = glm::vec2(point);
	}
	return curvePoints;
}

// Bezier curve computation using De Casteljau's algorithm
std::vector<glm::vec2> Bezier::computeCasteljauCurve(const std::vector<glm::vec2>& controlPoints, int numPoints) {
	if (controlPoints.size() < 2 || numPoints < 2) return {};

	std::vector<glm::vec2> curvePoints(numPoints);
	std::vector<glm::vec2> points;                   
	int n = static_cast<int>(controlPoints.size());
	for (int i = 0; i < numPoints; ++i) {
		float t = static_cast<float>(i) / (numPoints - 1);
		points = controlPoints;
		for (int k = 1; k < n; ++k) {
			for (int j = 0; j < n - k; ++j) {
				points[j] = (1.0f - t) * points[j] + t * points[j + 1];
			}
		}
		curvePoints[i] = points[0];
	}
	return curvePoints;
}
