#pragma once
#include <vector> 
#include <glm/vec2.hpp>

namespace Bezier {
	std::vector<double> PascalRow(int n);
	std::vector<glm::vec2> computeBezierCurve(const std::vector<glm::vec2>& controlPoints, int numPoints);
	std::vector<glm::vec2> computeCasteljauCurve(const std::vector<glm::vec2>& controlPoints, int numPoints);

	// Moves the first control points of 'next' so it joins 'prev' with C0, C1 or C2 continuity.
	// Returns the continuity actually applied (lower if a curve has too few points), -1 if none.
	int JoinToPrevious(const std::vector<glm::vec2>& prev, std::vector<glm::vec2>& next, int continuity);

	// Closes a curve on itself (Pn = P0), then joins its end to its start with C1 or C2 (no corner).
	// Returns the continuity actually applied: C1 needs >= 4 points, C2 needs >= 6 points.
	int Close(std::vector<glm::vec2>& controlPoints, int continuity);

	// De Casteljau subdivision at t: 'left' describes B on [0, t], 'right' on [t, 1] (same degree)
	void Subdivide(const std::vector<glm::vec2>& controlPoints, float t, std::vector<glm::vec2>& left, std::vector<glm::vec2>& right);

	// Intersection points of two Bezier curves by recursive subdivision: two pieces whose
	// control polygon hulls do not overlap cannot intersect (convex hull property)
	std::vector<glm::vec2> Intersect(const std::vector<glm::vec2>& a, const std::vector<glm::vec2>& b, float tolerance);
}


