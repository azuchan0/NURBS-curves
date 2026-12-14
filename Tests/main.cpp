#include <cmath>
#include <cstdio>
#include <iostream>
#include <memory>
#include <string>
#include <vector>
#include <glm/glm.hpp>

#include "NurbsCurve.h"
#include "BSplineCurve.h"
#include "Bezier.h"
#include "Conics.h"
#include "CurveList.h"

static int g_passed = 0;
static int g_failed = 0;

static void Check(bool cond, const char* name, const std::string& detail = "")
{
	if (cond) {
		++g_passed;
		std::cout << "[PASS] " << name << "\n";
	}
	else {
		++g_failed;
		std::cout << "[FAIL] " << name;
		if (!detail.empty()) std::cout << " -- " << detail;
		std::cout << "\n";
	}
}

static bool Near(double a, double b, double eps = 1e-5)
{
	return std::isfinite(a) && std::isfinite(b) && std::abs(a - b) <= eps;
}

static bool NearVec(glm::vec2 a, glm::vec2 b, float eps = 1e-3f)
{
	return std::isfinite(a.x) && std::isfinite(a.y) && glm::length(a - b) <= eps;
}

// 1) Cox-de-Boor basis properties: non-negativity, partition of unity, recursive == span table
static void TestCoxDeBoorBasis()
{
	struct Case { const char* name; int m; int p; std::vector<double> knots; };
	std::vector<Case> cases = {
		{ "Uniform cubic (M=8, p=3)",      8, 3, NurbsCurve::MakeUniformKnots(8, 3) },
		{ "Clamped cubic (M=8, p=3)",      8, 3, NurbsCurve::MakeClampedKnots(8, 3) },
		{ "Non-uniform cubic (M=8, p=3)",  8, 3, NurbsCurve::MakeNonUniformKnots(8, 3) },
		{ "Clamped quartic (M=10, p=4)",  10, 4, NurbsCurve::MakeClampedKnots(10, 4) },
		{ "Repeated interior knot mult p", 7, 3, { 0, 0, 0, 0, 1, 1, 1, 2, 2, 2, 2 } },
	};

	double maxSumErr = 0.0;
	double maxDiffRec = 0.0;
	bool allNonNeg = true;
	bool allFinite = true;

	for (const auto& tc : cases) {
		double tMin = tc.knots[tc.p];
		double tMax = tc.knots[tc.m];
		int lastSpan = NurbsCurve::FindLastNonZeroSpan(tc.m, tc.p, tc.knots);

		for (int s = 0; s <= 100; ++s) {
			double t = tMin + (tMax - tMin) * (static_cast<double>(s) / 100.0);
			int span = NurbsCurve::FindKnotSpan(t, tc.m, tc.p, tc.knots);

			std::vector<double> fastBasis;
			NurbsCurve::EvalBasisAtSpan(span, tc.p, t, tc.knots, fastBasis);

			double sum = 0.0;
			for (int i = 0; i < tc.m; ++i) {
				double bRec = NurbsCurve::CoxDeBoor(i, tc.p, t, tc.knots, lastSpan);
				if (!std::isfinite(bRec)) allFinite = false;
				if (bRec < -1e-12) allNonNeg = false;
				sum += bRec;

				double bFast = (i >= span - tc.p && i <= span) ? fastBasis[i - (span - tc.p)] : 0.0;
				maxDiffRec = std::max(maxDiffRec, std::abs(bRec - bFast));
			}
			maxSumErr = std::max(maxSumErr, std::abs(sum - 1.0));
		}
	}

	Check(allFinite && allNonNeg, "Cox-de-Boor basis finite and non-negative");
	Check(maxSumErr < 1e-11, "Cox-de-Boor partition of unity (sum B_i,p(t) == 1)",
		"max error = " + std::to_string(maxSumErr));
	Check(maxDiffRec < 1e-11, "Recursive CoxDeBoor matches bottom-up EvalBasisAtSpan",
		"max diff = " + std::to_string(maxDiffRec));
}

// 2) Division by zero handling with high knot multiplicity (Partie 2.3)
static void TestDivisionByZeroSafety()
{
	// Knot 1 repeated p+1 = 4 times (triggers 0/0 in Cox-de-Boor)
	std::vector<double> knots = { 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2 };
	NurbsCurve c(3, KnotMode::Custom);
	for (int i = 0; i < 8; ++i) c.AddControlPoint({ i * 20.0f, (i % 2) * 50.0f });
	bool ok = c.SetCustomKnots(knots);
	auto pts = c.Evaluate(120);

	bool finite = ok && pts.size() == 120;
	for (const auto& p : pts)
		if (!std::isfinite(p.x) || !std::isfinite(p.y)) finite = false;

	Check(finite, "Division by zero (0/0 -> 0) safe on repeated knots (mult p+1)");
}

// 3) NURBS as base class ("classe mere"): Bezier and B-Spline are exact special cases
static void TestNurbsClassHierarchy()
{
	BezierCurve bez;
	bez.AddControlPoint({ 0.0f, 0.0f });
	bez.AddControlPoint({ 40.0f, 120.0f });
	bez.AddControlPoint({ 110.0f, -60.0f });
	bez.AddControlPoint({ 180.0f, 90.0f });
	bez.AddControlPoint({ 240.0f, 10.0f });

	bez.evalMethod = BezierEvalMethod::Casteljau;
	auto ptsCasteljau = bez.Evaluate(100);
	bez.evalMethod = BezierEvalMethod::DirectPascal;
	auto ptsPascal = bez.Evaluate(100);
	bez.evalMethod = BezierEvalMethod::CoxDeBoor;
	auto ptsCox = bez.Evaluate(100);

	float maxDiffCP = 0.0f, maxDiffCC = 0.0f;
	for (size_t i = 0; i < ptsCasteljau.size(); ++i) {
		maxDiffCP = std::max(maxDiffCP, glm::length(ptsCasteljau[i] - ptsPascal[i]));
		maxDiffCC = std::max(maxDiffCC, glm::length(ptsCasteljau[i] - ptsCox[i]));
	}
	Check(maxDiffCP < 1e-3f && maxDiffCC < 1e-3f,
		"BezierCurve: Casteljau == Pascal == inherited NURBS Cox-de-Boor",
		"maxDiffCP=" + std::to_string(maxDiffCP) + " maxDiffCC=" + std::to_string(maxDiffCC));

	// B-Spline == NURBS with weights = 1
	BSplineCurve bsp(3, KnotMode::Clamped);
	NurbsCurve nurbs(3, KnotMode::Clamped);
	for (int i = 0; i < 7; ++i) {
		glm::vec2 p(i * 35.0f, std::sin(i * 1.1f) * 80.0f);
		bsp.AddControlPoint(p);
		nurbs.AddControlPoint(p, 1.0f);
	}
	auto pb = bsp.Evaluate(80);
	auto pn = nurbs.Evaluate(80);
	float maxDiffBN = 0.0f;
	for (size_t i = 0; i < pb.size(); ++i)
		maxDiffBN = std::max(maxDiffBN, glm::length(pb[i] - pn[i]));
	Check(maxDiffBN < 1e-5f, "BSplineCurve equals NurbsCurve with unit weights");

	// Weight effect: increasing w_3 pulls curve closer to P_3; decreasing pushes away
	double tMin = 0.0, tMax = 0.0;
	nurbs.Domain(tMin, tMax);
	double tMid = 0.5 * (tMin + tMax);
	glm::vec2 p3 = nurbs.controlPoints[3];
	float distW1 = glm::length(nurbs.EvaluateAt(tMid) - p3);

	nurbs.SetWeight(3, 5.0f);
	float distW5 = glm::length(nurbs.EvaluateAt(tMid) - p3);

	nurbs.SetWeight(3, 0.2f);
	float distW02 = glm::length(nurbs.EvaluateAt(tMid) - p3);

	Check(distW5 < distW1 && distW1 < distW02,
		"NURBS weight pull/push behavior (dist(w=5) < dist(w=1) < dist(w=0.2))");
}

// 4) Clamped endpoint interpolation & uniform vs non-uniform cubic B-Spline (Partie 2.1c)
static void TestClampedAndNonUniform()
{
	BSplineCurve clamped(3, KnotMode::Clamped);
	for (int i = 0; i < 8; ++i)
		clamped.AddControlPoint({ i * 40.0f, (i % 2 == 0) ? -50.0f : 70.0f });
	auto ptsClamped = clamped.Evaluate(100);
	bool endpointsOk = !ptsClamped.empty()
		&& NearVec(ptsClamped.front(), clamped.controlPoints.front(), 1e-4f)
		&& NearVec(ptsClamped.back(), clamped.controlPoints.back(), 1e-4f);
	Check(endpointsOk, "Clamped cubic B-Spline interpolates first and last control points");

	BSplineCurve uniform(3, KnotMode::Uniform);
	BSplineCurve nonUniform(3, KnotMode::Custom);
	for (const auto& p : clamped.controlPoints) {
		uniform.AddControlPoint(p);
		nonUniform.AddControlPoint(p);
	}
	nonUniform.SetCustomKnots(NurbsCurve::MakeNonUniformKnots(8, 3));
	auto ptsU = uniform.Evaluate(100);
	auto ptsNU = nonUniform.Evaluate(100);
	float maxDiff = 0.0f;
	for (size_t i = 0; i < ptsU.size(); ++i)
		maxDiff = std::max(maxDiff, glm::length(ptsU[i] - ptsNU[i]));
	Check(maxDiff > 1.0f, "Uniform vs Non-Uniform cubic B-Spline produce distinct curves");
}

// 5) Interpolation of an arbitrary control point by knot repetition OR point repetition (Partie 2.3)
static void TestInteriorInterpolation()
{
	// Method A: Knot multiplicity p
	BSplineCurve byKnot(3, KnotMode::Clamped);
	for (int i = 0; i < 8; ++i)
		byKnot.AddControlPoint({ i * 45.0f, (i == 4) ? 140.0f : ((i % 2) * -40.0f) });

	bool okKnot = byKnot.InterpolatePointByKnot(4);
	// Knots [5, 6, 7] share value u -> evaluate directly at u = knots[5]
	double uKnot = byKnot.knots[5];
	glm::vec2 evalAtKnot = byKnot.EvaluateAt(uKnot);
	Check(okKnot && NearVec(evalAtKnot, byKnot.controlPoints[4], 1e-4f),
		"Interior point interpolation via knot multiplicity p (C(u) == P_4)");

	// Method B: Control point repetition p times
	BSplineCurve byRep(3, KnotMode::Uniform);
	for (int i = 0; i < 7; ++i)
		byRep.AddControlPoint({ i * 45.0f, (i == 3) ? 130.0f : ((i % 2) * -30.0f) });
	glm::vec2 target = byRep.controlPoints[3];
	byRep.InterpolatePointByRepetition(3);
	// At knot t_{3 + 3} = knots[6], active basis functions are B_{3,3}, B_{4,3}, B_{5,3} -> all weight target
	glm::vec2 evalAtRep = byRep.EvaluateAt(byRep.knots[6]);
	Check(NearVec(evalAtRep, target, 1e-4f),
		"Interior point interpolation via control point repetition x p (C(t) == P_3)");
}

// 6) Local control on 20-point cubic B-Spline + Bonus partial recomputation (Partie 2.4 + Bonus)
static void TestLocalControlAndBonus()
{
	BSplineCurve c(3, KnotMode::Clamped);
	for (int i = 0; i < 20; ++i)
		c.AddControlPoint({ i * 30.0f, std::sin(i * 0.6f) * 90.0f });

	const int N = 400;
	auto before = c.Evaluate(N);
	const auto params = c.CachedParams();

	// Move control point P_10
	const int moved = 10;
	c.controlPoints[moved] += glm::vec2(25.0f, -95.0f);

	// Bonus partial update: recomputes ONLY the p + 1 = 4 affected spans [t_10, t_14]
	bool partialUsed = c.UpdateLocalForPoints({ moved }, N);
	LocalUpdateStats stats = c.LastLocalUpdate();
	auto afterPartial = c.CachedCurve();

	// Reference full recomputation
	auto afterFull = c.Evaluate(N);

	// Check 1: outside [t_10, t_14], curve did NOT move at all (local control!)
	double uLo = c.knots[moved];
	double uHi = c.knots[moved + 4];
	float maxOutsideChange = 0.0f;
	float maxInsideChange = 0.0f;
	for (int s = 0; s < N; ++s) {
		float d = glm::length(afterFull[s] - before[s]);
		if (params[s] < uLo - 1e-9 || params[s] > uHi + 1e-9)
			maxOutsideChange = std::max(maxOutsideChange, d);
		else
			maxInsideChange = std::max(maxInsideChange, d);
	}
	Check(maxOutsideChange == 0.0f && maxInsideChange > 10.0f,
		"Local control on 20-pt cubic B-Spline (0 change outside [t_10, t_14])",
		"outside=" + std::to_string(maxOutsideChange) + " inside=" + std::to_string(maxInsideChange));

	// Check 2: Bonus partial update touched ONLY the p+1 = 4 spans and matches full Evaluate everywhere
	float maxPartialDiff = 0.0f;
	for (int s = 0; s < N; ++s)
		maxPartialDiff = std::max(maxPartialDiff, glm::length(afterPartial[s] - afterFull[s]));

	bool spansExact = partialUsed && stats.wasPartial
		&& stats.spanStart == 10 && stats.spanEnd == 13
		&& stats.updatedSamples < N / 3;
	Check(spansExact && maxPartialDiff < 1e-5f,
		"Bonus partial update recomputes only p+1=4 spans and matches full Evaluate",
		"updated=" + std::to_string(stats.updatedSamples) + "/" + std::to_string(N)
		+ " maxDiff=" + std::to_string(maxPartialDiff));
}

// 7) Exact NURBS Conics: circle, ellipse, parabola, hyperbola (Partie 2.7)
static void TestConics()
{
	// Circle: ||P - center|| == r
	{
		glm::vec2 center(30.0f, -20.0f);
		float r = 125.0f;
		auto circle = Conics::CreateCircle(center, r);
		auto pts = circle->Evaluate(200);
		float maxErr = 0.0f;
		for (const auto& p : pts)
			maxErr = std::max(maxErr, std::abs(glm::length(p - center) - r));
		Check(maxErr < 1e-3f && circle->IsClosed(),
			"NURBS Circle exactness (|dist(P,C) - r| < 1e-3)",
			"maxErr=" + std::to_string(maxErr));
	}

	// Ellipse (rotated): (x'/rx)^2 + (y'/ry)^2 == 1
	{
		glm::vec2 center(15.0f, 40.0f);
		float rx = 180.0f, ry = 70.0f, rot = 0.42f;
		auto ellipse = Conics::CreateEllipse(center, rx, ry, rot);
		auto pts = ellipse->Evaluate(200);
		float c = std::cos(-rot), s = std::sin(-rot);
		float maxErr = 0.0f;
		for (const auto& p : pts) {
			glm::vec2 d = p - center;
			float lx = c * d.x - s * d.y;
			float ly = s * d.x + c * d.y;
			float eq = (lx * lx) / (rx * rx) + (ly * ly) / (ry * ry);
			maxErr = std::max(maxErr, std::abs(eq - 1.0f));
		}
		Check(maxErr < 1e-4f && ellipse->IsClosed(),
			"NURBS Ellipse exactness (|(x/rx)^2 + (y/ry)^2 - 1| < 1e-4)",
			"maxErr=" + std::to_string(maxErr));
	}

	// Parabola: y = (h / w^2) * x^2
	{
		glm::vec2 vertex(-15.0f, 25.0f);
		float w = 100.0f, h = 80.0f;
		auto par = Conics::CreateParabola(vertex, w, h);
		auto pts = par->Evaluate(200);
		float maxErr = 0.0f;
		for (const auto& p : pts) {
			glm::vec2 d = p - vertex;
			float expectedY = (h / (w * w)) * d.x * d.x;
			maxErr = std::max(maxErr, std::abs(d.y - expectedY));
		}
		bool passesVertex = NearVec(par->EvaluateAt(0.5), vertex, 1e-4f);
		Check(maxErr < 1e-3f && passesVertex,
			"NURBS Parabola exactness (y == (h/w^2) * x^2 and vertex at t=0.5)",
			"maxErr=" + std::to_string(maxErr));
	}

	// Hyperbola (both branches): (x/a)^2 - (y/b)^2 == 1 and middle weight w1 = cosh(maxU) > 1
	{
		glm::vec2 center(5.0f, -10.0f);
		float a = 50.0f, b = 80.0f, maxU = 1.4f;
		float maxErr = 0.0f;
		bool weightsOk = true;
		for (bool right : { true, false }) {
			auto hyp = Conics::CreateHyperbolaBranch(center, a, b, maxU, right);
			if (hyp->weights.size() != 3 || hyp->weights[1] <= 1.0f) weightsOk = false;
			auto pts = hyp->Evaluate(200);
			for (const auto& p : pts) {
				glm::vec2 d = p - center;
				float eq = (d.x * d.x) / (a * a) - (d.y * d.y) / (b * b);
				maxErr = std::max(maxErr, std::abs(eq - 1.0f));
			}
		}
		Check(weightsOk && maxErr < 1e-4f,
			"NURBS Hyperbola exactness on both branches (|(x/a)^2 - (y/b)^2 - 1| < 1e-4)",
			"maxErr=" + std::to_string(maxErr));
	}
}

// 8) Polymorphic CurveList + Knot string parsing
static void TestCurveListAndKnotParser()
{
	CurveList list;
	CurveNode* n1 = list.PushBackBezier();
	CurveNode* n2 = list.PushBackBSpline(3, KnotMode::Uniform);
	CurveNode* n3 = list.PushBackNurbs(2, KnotMode::Clamped);
	CurveNode* n4 = list.PushBack(Conics::CreateCircle({ 0, 0 }, 50.0f));

	bool kindsOk = list.Size() == 4
		&& n1->curve->Kind() == CurveKind::Bezier
		&& n2->curve->Kind() == CurveKind::BSpline
		&& n3->curve->Kind() == CurveKind::Nurbs
		&& n4->curve->Kind() == CurveKind::Nurbs;

	list.Remove(n2);
	list.Remove(n1);
	bool removeOk = list.Size() == 2 && list.Head() == n3 && list.Tail() == n4;
	Check(kindsOk && removeOk, "Polymorphic CurveList insert/traverse/remove");

	// Knot parser accepts valid non-decreasing vector and rejects invalid ones
	BSplineCurve c(2, KnotMode::Uniform);
	for (int i = 0; i < 4; ++i) c.AddControlPoint({ i * 10.0f, 0.0f });
	std::string err;
	bool validParsed = c.ParseKnotString("0 0 0 0.5 1 1 1", &err);
	bool rejectWrongLen = !c.ParseKnotString("0 1 2", &err);
	bool rejectNonMono = !c.ParseKnotString("0 0 1 0.5 1 1 1", &err);
	Check(validParsed && rejectWrongLen && rejectNonMono,
		"Knot vector keyboard parser validation");
}

int main()
{
	std::cout << "=== NURBS / B-Spline / Bezier / Conics Test Suite ===\n\n";

	TestCoxDeBoorBasis();
	TestDivisionByZeroSafety();
	TestNurbsClassHierarchy();
	TestClampedAndNonUniform();
	TestInteriorInterpolation();
	TestLocalControlAndBonus();
	TestConics();
	TestCurveListAndKnotParser();

	std::cout << "\n=== Result: " << g_passed << " passed, " << g_failed << " failed ===\n";
	return (g_failed == 0) ? 0 : 1;
}
