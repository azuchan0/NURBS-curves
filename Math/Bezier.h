#pragma once
#include <vector>
#include <glm/vec2.hpp>
#include "BSplineCurve.h"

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

enum class BezierEvalMethod {
	Casteljau,      // Iterative De Casteljau (Partie 1.2b)
	DirectPascal,   // Bernstein + Pascal's triangle (Partie 1.2a)
	CoxDeBoor       // Inherited NURBS/B-Spline Cox-de-Boor evaluation (clamped [0..0, 1..1], w=1)
};

// Bezier curve: special case of BSplineCurve (and therefore NurbsCurve) with
// degree = controlPoints.size() - 1, clamped knots [0..0, 1..1], and all weights = 1.
class BezierCurve : public BSplineCurve {
public:
	int              continuity = -1;   // join with the previous Bezier curve: -1 none, 0 = C0, 1 = C1, 2 = C2
	int              closure = -1;      // closed curve: -1 open, 0 = C0 (Pn = P0), 1 = C1, 2 = C2
	BezierEvalMethod evalMethod = BezierEvalMethod::Casteljau;

	BezierCurve() : BSplineCurve(1, KnotMode::Clamped) {}

	CurveKind   Kind() const override { return CurveKind::Bezier; }
	const char* TypeName() const override { return "Bezier"; }

	int  EffectiveDegree() const override;
	void SyncParameters() override;
	std::vector<glm::vec2> Evaluate(int numPoints) override;
	bool IsClosed() const override;
};
