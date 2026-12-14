#pragma once
#include <string>
#include <vector>
#include <glm/vec2.hpp>

enum class CurveKind {
	Bezier,
	BSpline,
	Nurbs
};

enum class KnotMode {
	Uniform,   // t_i = i  (standard uniform B-Spline)
	Clamped,   // open uniform: endpoints repeated p+1 times (interpolates P_0 and P_{m-1})
	Custom     // user-defined non-uniform knot vector
};

// Diagnostics for the Bonus partial recomputation when moving a control point
struct LocalUpdateStats {
	int    spanStart = -1;       // first affected knot span index
	int    spanEnd = -1;         // last affected knot span index (inclusive)
	int    sampleStart = -1;     // first updated sample index in the cached curve
	int    sampleEnd = -1;       // last updated sample index (inclusive)
	int    updatedSamples = 0;   // number of samples actually recomputed
	int    totalSamples = 0;     // total samples in the curve
	double microseconds = 0.0;   // time spent in the last update
	bool   wasPartial = false;   // true if only the p+1 affected spans were recomputed
};

// Base class ("classe mère") of all curves in the project:
//   - NURBS    : rational B-Spline with per-point weights w_i
//   - BSpline  : NURBS with all weights = 1
//   - Bezier   : clamped BSpline of degree (numPoints - 1) with all weights = 1
//
// Knot convention (matching the project syllabus):
//   M = controlPoints.size() control points (P_0 .. P_{M-1})
//   p = degree
//   n = M + p  ->  knot vector (t_0, t_1, ..., t_n) has n + 1 = M + p + 1 knots
//   So M = n - p control points, and the valid curve domain is [t_p, t_{n-p}].
class NurbsCurve {
public:
	std::vector<glm::vec2> controlPoints;
	std::vector<float>     weights;       // w_i > 0, same size as controlPoints
	std::vector<double>    knots;         // size = controlPoints.size() + degree + 1
	int                    degree = 3;    // requested degree p
	KnotMode               knotMode = KnotMode::Clamped;
	std::string            label;         // optional display label (e.g. "Circle")

	NurbsCurve() = default;
	NurbsCurve(int deg, KnotMode mode) : degree(deg), knotMode(mode) {}
	virtual ~NurbsCurve() = default;

	virtual CurveKind   Kind() const { return CurveKind::Nurbs; }
	virtual const char* TypeName() const { return "NURBS"; }

	// Effective degree used for evaluation (clamped to [1, M - 1])
	virtual int EffectiveDegree() const;

	// Synchronizes weights and knot vector sizes with controlPoints and degree
	virtual void SyncParameters();

	// Domain [t_p, t_{n-p}] where the partition of unity holds
	bool Domain(double& tMin, double& tMax) const;

	// Returns true when the curve has enough points and a valid non-empty domain
	bool CanEvaluate() const;

	// Classic Cox-de-Boor recurrence for B_{i,p}(t), returning 0 on 0/0 divisions.
	// When evaluating at t == t_{n-p}, pass lastNonZeroSpan (from FindLastNonZeroSpan)
	// so the right endpoint is included cleanly.
	static double CoxDeBoor(int i, int p, double t, const std::vector<double>& knots, int lastNonZeroSpan = -1);

	// Largest span index s in [p, numCtrl - 1] with knots[s] < knots[s + 1]
	static int FindLastNonZeroSpan(int numCtrl, int p, const std::vector<double>& knots);

	// Finds knot span s in [p, numCtrl - 1] such that knots[s] <= t < knots[s + 1]
	// (or returns FindLastNonZeroSpan when t >= knots[numCtrl]).
	static int FindKnotSpan(double t, int numCtrl, int p, const std::vector<double>& knots);

	// Bottom-up Cox-de-Boor computing ONLY the p + 1 non-zero basis functions
	// B_{span-p, p}(t) ... B_{span, p}(t) at parameter t (with 0/0 -> 0).
	static void EvalBasisAtSpan(int span, int p, double t, const std::vector<double>& knots, std::vector<double>& outBasis);

	// Standard knot vector builders (length = numCtrl + p + 1)
	static std::vector<double> MakeUniformKnots(int numCtrl, int p);
	static std::vector<double> MakeClampedKnots(int numCtrl, int p);
	static std::vector<double> MakeNonUniformKnots(int numCtrl, int p);

	// Evaluates the rational NURBS point C(t) using only the p + 1 active control points & basis functions
	glm::vec2 EvaluateAt(double t) const;

	// Full curve evaluation (populates cache for subsequent partial local updates)
	virtual std::vector<glm::vec2> Evaluate(int numPoints);

	// Bonus (local control): after moving one or several control points (or changing their weights),
	// recomputes ONLY the samples inside the affected p + 1 knot spans [t_k, t_{k+p+1}]
	// using only the active control points and B_{i,p}(t).
	// Returns true if the partial update was used; falls back to full Evaluate if cache was invalid.
	bool UpdateLocalForPoints(const std::vector<int>& modifiedIndices, int numPoints);

	const std::vector<glm::vec2>& CachedCurve() const { return m_cachedCurve; }
	const std::vector<double>&    CachedParams() const { return m_cachedParams; }
	const LocalUpdateStats&       LastLocalUpdate() const { return m_lastStats; }
	bool                          HasValidCache(int numPoints) const;
	void                          InvalidateCache();

	// Control point and weight helpers
	void AddControlPoint(glm::vec2 pt, float weight = 1.0f);
	void RemoveControlPoint(int index);
	void DuplicateControlPoint(int index);
	virtual void SetWeight(int index, float w);

	// Knot vector editing and point interpolation (Partie 2.1c & 2.3)
	bool SetCustomKnots(const std::vector<double>& newKnots, std::string* errorOut = nullptr);
	bool ParseKnotString(const std::string& text, std::string* errorOut = nullptr);
	std::string FormatKnotString() const;

	// Partie 2.3: interpolate control point P_k by setting knot multiplicity to p
	// (sets knots[k+1 .. k+p] to a common value u with knots[k] < u < knots[k+p+1])
	bool InterpolatePointByKnot(int pointIndex);

	// Partie 2.3: interpolate control point P_k by repeating P_k so it appears p times consecutively
	void InterpolatePointByRepetition(int pointIndex);

	// True if the curve visually closes on itself (first and last evaluated points coincide)
	virtual bool IsClosed() const;

protected:
	std::vector<glm::vec2> m_cachedCurve;
	std::vector<double>    m_cachedParams;
	int                    m_cachedNumPoints = 0;
	int                    m_cachedDegree = 0;
	size_t                 m_cachedCtrlCount = 0;
	bool                   m_cacheValid = false;
	LocalUpdateStats       m_lastStats;
};
