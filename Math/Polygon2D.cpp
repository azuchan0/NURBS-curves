#include "Polygon2D.h"
#include <algorithm>
#include <cmath>
#include <glm/glm.hpp>

static float Cross(glm::vec2 a, glm::vec2 b)
{
	return a.x * b.y - a.y * b.x;
}

float Polygon2D::SignedArea(const std::vector<glm::vec2>& poly)
{
	float area = 0.0f;
	for (size_t i = 0; i < poly.size(); ++i)
		area += Cross(poly[i], poly[(i + 1) % poly.size()]);
	return 0.5f * area;
}

bool Polygon2D::IsConvex(const std::vector<glm::vec2>& poly)
{
	if (poly.size() < 3) return false;
	int sign = 0;
	for (size_t i = 0; i < poly.size(); ++i) {
		glm::vec2 a = poly[i], b = poly[(i + 1) % poly.size()], c = poly[(i + 2) % poly.size()];
		float z = Cross(b - a, c - b);
		if (std::abs(z) < 1e-6f) continue;          // aligned points do not break convexity
		int s = z > 0 ? 1 : -1;
		if (sign == 0) sign = s;
		else if (s != sign) return false;           // the polygon turns both ways: concave
	}
	return sign != 0;
}

std::vector<glm::vec2> Polygon2D::ClipSutherlandHodgman(const std::vector<glm::vec2>& subject, const std::vector<glm::vec2>& window)
{
	if (window.size() < 3) return subject;

	// "Inside" = on the same side of every window edge as the window itself
	const float orientation = SignedArea(window) > 0 ? 1.0f : -1.0f;
	auto inside = [&](glm::vec2 p, glm::vec2 a, glm::vec2 b) { return orientation * Cross(b - a, p - a) >= 0.0f; };
	auto intersect = [](glm::vec2 p, glm::vec2 q, glm::vec2 a, glm::vec2 b) {
		// Intersection of segment [p, q] with the line (a, b)
		float t = Cross(b - a, a - p) / Cross(b - a, q - p);
		return p + t * (q - p);
	};

	std::vector<glm::vec2> output = subject;
	for (size_t e = 0; e < window.size() && !output.empty(); ++e) {
		glm::vec2 a = window[e], b = window[(e + 1) % window.size()];
		std::vector<glm::vec2> input = output;
		output.clear();

		for (size_t i = 0; i < input.size(); ++i) {
			glm::vec2 current = input[i];
			glm::vec2 previous = input[(i + input.size() - 1) % input.size()];
			bool curIn = inside(current, a, b), prevIn = inside(previous, a, b);

			if (curIn) {
				if (!prevIn) output.push_back(intersect(previous, current, a, b));   // entering
				output.push_back(current);
			}
			else if (prevIn) {
				output.push_back(intersect(previous, current, a, b));                // leaving
			}
		}
	}
	return output;
}

std::vector<glm::vec2> Polygon2D::ScanlineFill(const std::vector<glm::vec2>& poly, float stepY)
{
	std::vector<glm::vec2> spans;
	if (poly.size() < 3 || stepY <= 0.0f) return spans;

	struct Edge { float yMin, yMax, xAtYMin, invSlope; };

	// Edge table, sorted by lowest y. Horizontal edges never cross a scanline: skipped.
	std::vector<Edge> edges;
	float yMin = poly[0].y, yMax = poly[0].y;
	for (size_t i = 0; i < poly.size(); ++i) {
		glm::vec2 p = poly[i], q = poly[(i + 1) % poly.size()];
		yMin = std::min(yMin, p.y);
		yMax = std::max(yMax, p.y);
		if (p.y == q.y) continue;
		if (p.y > q.y) std::swap(p, q);
		edges.push_back({ p.y, q.y, p.x, (q.x - p.x) / (q.y - p.y) });
	}
	std::sort(edges.begin(), edges.end(), [](const Edge& a, const Edge& b) { return a.yMin < b.yMin; });

	std::vector<const Edge*> active;   // LCA: edges crossed by the current scanline
	std::vector<float> xs;
	size_t next = 0;

	// Scanlines in the middle of each step, so they never pass exactly through a vertex
	for (float y = yMin + stepY * 0.5f; y < yMax; y += stepY) {
		while (next < edges.size() && edges[next].yMin <= y) active.push_back(&edges[next++]);   // edges starting
		active.erase(std::remove_if(active.begin(), active.end(),
			[y](const Edge* e) { return e->yMax <= y; }), active.end());                        // edges ending

		xs.clear();
		for (const Edge* e : active) xs.push_back(e->xAtYMin + (y - e->yMin) * e->invSlope);
		std::sort(xs.begin(), xs.end());

		// Even-odd rule: fill between the 1st and 2nd crossing, the 3rd and 4th...
		for (size_t i = 0; i + 1 < xs.size(); i += 2) {
			spans.push_back({ xs[i], y });
			spans.push_back({ xs[i + 1], y });
		}
	}
	return spans;
}

std::vector<glm::vec2> Polygon2D::ConvexHullJarvis(const std::vector<glm::vec2>& pts)
{
	if (pts.size() < 3) return pts;

	// Start from the leftmost point (lowest y on ties): it is always on the hull
	size_t start = 0;
	for (size_t i = 1; i < pts.size(); ++i)
		if (pts[i].x < pts[start].x || (pts[i].x == pts[start].x && pts[i].y < pts[start].y)) start = i;

	std::vector<glm::vec2> hull;
	size_t current = start;
	do {
		hull.push_back(pts[current]);

		// "Wrap the gift": find the point such that every other point is on the same side of [current, candidate]
		size_t candidate = (current + 1) % pts.size();
		for (size_t i = 0; i < pts.size(); ++i) {
			glm::vec2 a = pts[candidate] - pts[current], b = pts[i] - pts[current];
			float turn = Cross(a, b);
			bool fartherOnSameLine = turn == 0.0f && glm::dot(b, b) > glm::dot(a, a);
			if (turn < 0.0f || fartherOnSameLine) candidate = i;
		}
		current = candidate;
	} while (current != start && hull.size() <= pts.size());   // size guard: stacked points cannot loop forever

	return hull;
}

bool Polygon2D::ConvexPolygonsIntersect(const std::vector<glm::vec2>& a, const std::vector<glm::vec2>& b)
{
	if (a.empty() || b.empty()) return false;

	// Two convex shapes do NOT intersect iff one of their edge normals separates their projections
	auto separatedOnAxesOf = [](const std::vector<glm::vec2>& poly, const std::vector<glm::vec2>& p, const std::vector<glm::vec2>& q) {
		for (size_t i = 0; i < poly.size() && poly.size() > 1; ++i) {
			glm::vec2 edge = poly[(i + 1) % poly.size()] - poly[i];
			glm::vec2 axis(-edge.y, edge.x);
			float pMin = 1e30f, pMax = -1e30f, qMin = 1e30f, qMax = -1e30f;
			for (glm::vec2 v : p) { float d = glm::dot(v, axis); pMin = std::min(pMin, d); pMax = std::max(pMax, d); }
			for (glm::vec2 v : q) { float d = glm::dot(v, axis); qMin = std::min(qMin, d); qMax = std::max(qMax, d); }
			if (pMax < qMin || qMax < pMin) return true;
		}
		return false;
	};
	// Bounding boxes first: cheap, and handles flat hulls (segments on the same line)
	glm::vec2 aMin = a[0], aMax = a[0], bMin = b[0], bMax = b[0];
	for (glm::vec2 v : a) { aMin = glm::min(aMin, v); aMax = glm::max(aMax, v); }
	for (glm::vec2 v : b) { bMin = glm::min(bMin, v); bMax = glm::max(bMax, v); }
	if (aMax.x < bMin.x || bMax.x < aMin.x || aMax.y < bMin.y || bMax.y < aMin.y) return false;

	if (a.size() == 1 && b.size() == 1) return a[0] == b[0];
	return !separatedOnAxesOf(a, a, b) && !separatedOnAxesOf(b, a, b);
}
