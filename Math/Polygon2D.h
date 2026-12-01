#pragma once
#include <vector>
#include <glm/vec2.hpp>

// Polygon algorithms used on closed Bezier curves (point 9): clipping and filling
namespace Polygon2D
{
	// > 0 when the vertices turn one way, < 0 the other way (shoelace formula)
	float SignedArea(const std::vector<glm::vec2>& polygon);

	bool IsConvex(const std::vector<glm::vec2>& polygon);

	// Sutherland-Hodgman: clips 'subject' against each edge of the CONVEX 'window' in turn
	std::vector<glm::vec2> ClipSutherlandHodgman(const std::vector<glm::vec2>& subject, const std::vector<glm::vec2>& window);

	// Scanline fill with an active edge list (LCA), even-odd rule.
	// Returns horizontal spans as pairs of points (draw with GL_LINES), one scanline every 'stepY'.
	std::vector<glm::vec2> ScanlineFill(const std::vector<glm::vec2>& polygon, float stepY);

	// Jarvis march (gift wrapping): convex hull of a point cloud, O(n * h) with h = hull size
	std::vector<glm::vec2> ConvexHullJarvis(const std::vector<glm::vec2>& points);

	// Separating axis test between two convex polygons (also works for a segment or a single point)
	bool ConvexPolygonsIntersect(const std::vector<glm::vec2>& a, const std::vector<glm::vec2>& b);
}
