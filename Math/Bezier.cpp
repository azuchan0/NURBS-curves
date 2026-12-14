#include "Bezier.h"
#include <cmath>
#include <algorithm>
#include <chrono>
#include <glm/glm.hpp>
#include "Polygon2D.h"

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

// Degrees n (prev: P0..Pn) and m (next: Q0..Qm). Derivatives at the junction:
//   C0: B_next(0)   = B_prev(1)    ->  Q0 = Pn
//   C1: B_next'(0)  = B_prev'(1)   ->  m (Q1 - Q0) = n (Pn - Pn-1)
//   C2: B_next''(0) = B_prev''(1)  ->  m(m-1) (Q2 - 2Q1 + Q0) = n(n-1) (Pn - 2Pn-1 + Pn-2)
int Bezier::JoinToPrevious(const std::vector<glm::vec2>& prev, std::vector<glm::vec2>& next, int continuity) {
	if (prev.empty() || next.empty() || continuity < 0) return -1;

	const int n = static_cast<int>(prev.size()) - 1;
	const int m = static_cast<int>(next.size()) - 1;
	continuity = std::min({ continuity, n, m });   // C1 needs degree >= 1, C2 needs degree >= 2

	const glm::vec2& Pn = prev[n];
	next[0] = Pn;
	if (continuity >= 1) {
		next[1] = next[0] + (float(n) / m) * (Pn - prev[n - 1]);
	}
	if (continuity >= 2) {
		float k = float(n * (n - 1)) / float(m * (m - 1));
		next[2] = 2.0f * next[1] - next[0] + k * (Pn - 2.0f * prev[n - 1] + prev[n - 2]);
	}
	return continuity;
}

int Bezier::Close(std::vector<glm::vec2>& ctrl, int continuity) {
	if (ctrl.size() < 3 || continuity < 0) return -1;
	const int n = static_cast<int>(ctrl.size()) - 1;

	// The points set at the start (P1, P2) must not depend on themselves through the end (Pn-1, Pn-2)
	if (continuity >= 2 && n < 5) continuity = 1;
	if (continuity >= 1 && n < 3) continuity = 0;

	ctrl[n] = ctrl[0];
	if (continuity == 0) return 0;

	const std::vector<glm::vec2> end = ctrl;   // the curve's own end plays the "previous curve"
	return JoinToPrevious(end, ctrl, continuity);
}

void Bezier::Subdivide(const std::vector<glm::vec2>& ctrl, float t, std::vector<glm::vec2>& left, std::vector<glm::vec2>& right) {
	const int n = static_cast<int>(ctrl.size());
	std::vector<glm::vec2> points = ctrl;
	left.assign(n, glm::vec2(0.0f));
	right.assign(n, glm::vec2(0.0f));

	// Same triangle as the evaluation: the first point of each level goes left, the last one goes right
	for (int k = 0; k < n; ++k) {
		left[k] = points[0];
		right[n - 1 - k] = points[n - 1 - k];
		for (int j = 0; j < n - 1 - k; ++j)
			points[j] = (1.0f - t) * points[j] + t * points[j + 1];
	}
}

static float Size(const std::vector<glm::vec2>& pts) {
	glm::vec2 mn = pts[0], mx = pts[0];
	for (const glm::vec2& p : pts) { mn = glm::min(mn, p); mx = glm::max(mx, p); }
	return std::max(mx.x - mn.x, mx.y - mn.y);
}

static void IntersectRecursive(const std::vector<glm::vec2>& a, const std::vector<glm::vec2>& b,
	float tolerance, int depth, int& budget, std::vector<glm::vec2>& out) {
	// Budget: overlapping curves would otherwise split into 4^depth pieces
	if (--budget < 0) return;
	if (!Polygon2D::ConvexPolygonsIntersect(Polygon2D::ConvexHullJarvis(a), Polygon2D::ConvexHullJarvis(b)))
		return;   // hulls apart: no intersection in these pieces

	if ((Size(a) < tolerance && Size(b) < tolerance) || depth > 40) {
		glm::vec2 p = 0.25f * (a.front() + a.back() + b.front() + b.back());
		for (const glm::vec2& q : out)
			if (glm::length(q - p) < 4.0f * tolerance) return;   // already found by a neighbouring piece
		out.push_back(p);
		return;
	}

	std::vector<glm::vec2> a1, a2, b1, b2;
	Bezier::Subdivide(a, 0.5f, a1, a2);
	Bezier::Subdivide(b, 0.5f, b1, b2);
	IntersectRecursive(a1, b1, tolerance, depth + 1, budget, out);
	IntersectRecursive(a1, b2, tolerance, depth + 1, budget, out);
	IntersectRecursive(a2, b1, tolerance, depth + 1, budget, out);
	IntersectRecursive(a2, b2, tolerance, depth + 1, budget, out);
}

std::vector<glm::vec2> Bezier::Intersect(const std::vector<glm::vec2>& a, const std::vector<glm::vec2>& b, float tolerance) {
	std::vector<glm::vec2> out;
	if (a.size() < 2 || b.size() < 2 || tolerance <= 0.0f) return out;
	int budget = 20000;
	IntersectRecursive(a, b, tolerance, 0, budget, out);
	return out;
}

int BezierCurve::EffectiveDegree() const
{
	int m = static_cast<int>(controlPoints.size());
	return std::max(1, m - 1);
}

void BezierCurve::SyncParameters()
{
	degree = EffectiveDegree();
	knotMode = KnotMode::Clamped;
	BSplineCurve::SyncParameters();
}

std::vector<glm::vec2> BezierCurve::Evaluate(int numPoints)
{
	SyncParameters();
	if (controlPoints.size() < 2 || numPoints < 2) {
		m_cachedCurve.clear();
		m_cachedParams.clear();
		m_cacheValid = false;
		return {};
	}

	if (evalMethod == BezierEvalMethod::CoxDeBoor) {
		return NurbsCurve::Evaluate(numPoints);
	}

	auto t0 = std::chrono::high_resolution_clock::now();
	m_cachedCurve = (evalMethod == BezierEvalMethod::Casteljau)
		? Bezier::computeCasteljauCurve(controlPoints, numPoints)
		: Bezier::computeBezierCurve(controlPoints, numPoints);
	auto t1 = std::chrono::high_resolution_clock::now();

	m_cachedParams.resize(numPoints);
	for (int i = 0; i < numPoints; ++i)
		m_cachedParams[i] = static_cast<double>(i) / (numPoints - 1);

	m_cachedNumPoints = numPoints;
	m_cachedDegree = EffectiveDegree();
	m_cachedCtrlCount = controlPoints.size();
	m_cacheValid = true;

	m_lastStats.spanStart = m_cachedDegree;
	m_lastStats.spanEnd = m_cachedDegree;
	m_lastStats.sampleStart = 0;
	m_lastStats.sampleEnd = numPoints - 1;
	m_lastStats.updatedSamples = numPoints;
	m_lastStats.totalSamples = numPoints;
	m_lastStats.microseconds = std::chrono::duration<double, std::micro>(t1 - t0).count();
	m_lastStats.wasPartial = false;

	return m_cachedCurve;
}

bool BezierCurve::IsClosed() const
{
	return (closure >= 0 && controlPoints.size() >= 3) || NurbsCurve::IsClosed();
}
