#include "NurbsCurve.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <glm/glm.hpp>

int NurbsCurve::EffectiveDegree() const
{
	int m = static_cast<int>(controlPoints.size());
	if (m < 2) return 1;
	return std::clamp(degree, 1, m - 1);
}

std::vector<double> NurbsCurve::MakeUniformKnots(int numCtrl, int p)
{
	int count = numCtrl + p + 1;
	std::vector<double> t(count);
	for (int i = 0; i < count; ++i)
		t[i] = static_cast<double>(i);
	return t;
}

std::vector<double> NurbsCurve::MakeClampedKnots(int numCtrl, int p)
{
	int count = numCtrl + p + 1;
	int spans = std::max(1, numCtrl - p);
	std::vector<double> t(count, 0.0);
	for (int i = 0; i < count; ++i) {
		if (i <= p)            t[i] = 0.0;
		else if (i >= numCtrl) t[i] = static_cast<double>(spans);
		else                   t[i] = static_cast<double>(i - p);
	}
	return t;
}

std::vector<double> NurbsCurve::MakeNonUniformKnots(int numCtrl, int p)
{
	// Clamped ends with deliberately uneven interior knot spacing so the effect is clearly visible
	int count = numCtrl + p + 1;
	std::vector<double> t(count, 0.0);
	int interior = numCtrl - p - 1;
	if (interior <= 0) return MakeClampedKnots(numCtrl, p);

	double cur = 0.0;
	for (int i = 0; i <= p; ++i) t[i] = 0.0;
	for (int i = 1; i <= interior; ++i) {
		// Alternate short (0.3) and long (2.0) knot intervals
		cur += (i % 2 == 1) ? 0.3 : 2.0;
		t[p + i] = cur;
	}
	double endVal = cur + 1.0;
	for (int i = numCtrl; i < count; ++i) t[i] = endVal;
	return t;
}

static bool IsNonDecreasing(const std::vector<double>& v)
{
	for (size_t i = 1; i < v.size(); ++i)
		if (v[i] < v[i - 1]) return false;
	return true;
}

void NurbsCurve::SyncParameters()
{
	size_t m = controlPoints.size();
	if (weights.size() < m) weights.resize(m, 1.0f);
	else if (weights.size() > m) weights.resize(m);
	for (float& w : weights)
		if (w <= 0.0f) w = 0.01f;

	if (m < 2) {
		knots.clear();
		InvalidateCache();
		return;
	}

	int p = EffectiveDegree();
	size_t expectedKnots = m + static_cast<size_t>(p) + 1;

	if (knotMode == KnotMode::Uniform) {
		auto next = MakeUniformKnots(static_cast<int>(m), p);
		if (knots != next) { knots = std::move(next); InvalidateCache(); }
	}
	else if (knotMode == KnotMode::Clamped) {
		auto next = MakeClampedKnots(static_cast<int>(m), p);
		if (knots != next) { knots = std::move(next); InvalidateCache(); }
	}
	else {
		// Custom mode: preserve valid user knots, otherwise adapt cleanly to new point count
		if (knots.size() != expectedKnots || !IsNonDecreasing(knots) || knots[p] >= knots[m]) {
			if (knots.size() > 0 && IsNonDecreasing(knots) && knots.size() < expectedKnots) {
				while (knots.size() < expectedKnots)
					knots.push_back(knots.back() + 1.0);
			}
			else {
				knots = MakeClampedKnots(static_cast<int>(m), p);
			}
			InvalidateCache();
		}
	}
}

bool NurbsCurve::Domain(double& tMin, double& tMax) const
{
	int m = static_cast<int>(controlPoints.size());
	if (m < 2) return false;
	int p = EffectiveDegree();
	if (static_cast<int>(knots.size()) != m + p + 1) return false;

	// With n = m + p (last knot index), domain is [t_p, t_{n-p}] = [t_p, t_m]
	tMin = knots[p];
	tMax = knots[m];
	return tMax > tMin;
}

bool NurbsCurve::CanEvaluate() const
{
	double tMin = 0.0, tMax = 0.0;
	return Domain(tMin, tMax);
}

int NurbsCurve::FindLastNonZeroSpan(int numCtrl, int p, const std::vector<double>& knots)
{
	// Largest span s in [p, numCtrl - 1] with knots[s] < knots[s + 1]
	for (int s = numCtrl - 1; s >= p; --s) {
		if (knots[s] < knots[s + 1]) return s;
	}
	return p;
}

int NurbsCurve::FindKnotSpan(double t, int numCtrl, int p, const std::vector<double>& knots)
{
	if (t >= knots[numCtrl]) return FindLastNonZeroSpan(numCtrl, p, knots);
	if (t <= knots[p]) {
		// First non-empty span at or after p
		for (int s = p; s < numCtrl; ++s) {
			if (knots[s] <= t && t < knots[s + 1]) return s;
		}
		return p;
	}

	// Binary search on [p, numCtrl - 1]
	int low = p;
	int high = numCtrl;
	int mid = (low + high) / 2;
	while (t < knots[mid] || t >= knots[mid + 1]) {
		if (t < knots[mid]) high = mid;
		else                low = mid;
		mid = (low + high) / 2;
	}
	return mid;
}

// Direct recursive Cox-de-Boor formula:
//   B_{i,0}(t) = 1 if t_i <= t < t_{i+1}, else 0  (and right endpoint handled via lastNonZeroSpan)
//   B_{i,k}(t) = ((t - t_i) / (t_{i+k} - t_i)) * B_{i,k-1}(t)
//              + ((t_{i+k+1} - t) / (t_{i+k+1} - t_{i+1})) * B_{i+1,k-1}(t)
// Convention: 0 / 0 = 0 (Partie 2.3).
double NurbsCurve::CoxDeBoor(int i, int p, double t, const std::vector<double>& knots, int lastNonZeroSpan)
{
	if (i < 0 || i + p + 1 >= static_cast<int>(knots.size())) return 0.0;

	if (p == 0) {
		if (lastNonZeroSpan >= 0 && t == knots[lastNonZeroSpan + 1])
			return (i == lastNonZeroSpan) ? 1.0 : 0.0;
		return (knots[i] <= t && t < knots[i + 1]) ? 1.0 : 0.0;
	}

	double left = 0.0;
	double d1 = knots[i + p] - knots[i];
	if (d1 != 0.0) {
		double b1 = CoxDeBoor(i, p - 1, t, knots, lastNonZeroSpan);
		if (b1 != 0.0) left = ((t - knots[i]) / d1) * b1;
	}

	double right = 0.0;
	double d2 = knots[i + p + 1] - knots[i + 1];
	if (d2 != 0.0) {
		double b2 = CoxDeBoor(i + 1, p - 1, t, knots, lastNonZeroSpan);
		if (b2 != 0.0) right = ((knots[i + p + 1] - t) / d2) * b2;
	}

	return left + right;
}

// Bottom-up Cox-de-Boor on knot span 'span': computes ONLY the p + 1 non-zero basis functions
// outBasis[j] = B_{span - p + j, p}(t) for j = 0 .. p, with 0 / 0 = 0.
void NurbsCurve::EvalBasisAtSpan(int span, int p, double t, const std::vector<double>& knots, std::vector<double>& outBasis)
{
	outBasis.assign(p + 1, 0.0);
	std::vector<double> next(p + 1, 0.0);
	outBasis[0] = 1.0;   // k = 0: B_{span, 0}(t) = 1

	for (int k = 1; k <= p; ++k) {
		for (int j = 0; j <= k; ++j) {
			int i = span - k + j;
			double left = 0.0;
			if (j > 0) {
				double d1 = knots[i + k] - knots[i];
				if (d1 != 0.0) left = ((t - knots[i]) / d1) * outBasis[j - 1];
			}
			double right = 0.0;
			if (j < k) {
				double d2 = knots[i + k + 1] - knots[i + 1];
				if (d2 != 0.0) right = ((knots[i + k + 1] - t) / d2) * outBasis[j];
			}
			next[j] = left + right;
		}
		for (int j = 0; j <= k; ++j) outBasis[j] = next[j];
	}
}

glm::vec2 NurbsCurve::EvaluateAt(double t) const
{
	int m = static_cast<int>(controlPoints.size());
	if (m < 2) return glm::vec2(0.0f);
	int p = EffectiveDegree();
	if (static_cast<int>(knots.size()) != m + p + 1) return glm::vec2(0.0f);

	int span = FindKnotSpan(t, m, p, knots);
	std::vector<double> basis;
	EvalBasisAtSpan(span, p, t, knots, basis);

	glm::dvec2 numerator(0.0);
	double denominator = 0.0;
	for (int j = 0; j <= p; ++j) {
		int idx = span - p + j;
		if (idx < 0 || idx >= m) continue;
		double w = (idx < static_cast<int>(weights.size())) ? static_cast<double>(weights[idx]) : 1.0;
		double wb = w * basis[j];
		numerator += wb * glm::dvec2(controlPoints[idx]);
		denominator += wb;
	}
	if (denominator == 0.0) return glm::vec2(0.0f);
	return glm::vec2(numerator / denominator);
}

bool NurbsCurve::HasValidCache(int numPoints) const
{
	return m_cacheValid
		&& m_cachedNumPoints == numPoints
		&& m_cachedDegree == EffectiveDegree()
		&& m_cachedCtrlCount == controlPoints.size()
		&& static_cast<int>(m_cachedCurve.size()) == numPoints
		&& static_cast<int>(m_cachedParams.size()) == numPoints;
}

void NurbsCurve::InvalidateCache()
{
	m_cacheValid = false;
	m_lastStats = LocalUpdateStats{};
}

std::vector<glm::vec2> NurbsCurve::Evaluate(int numPoints)
{
	SyncParameters();
	if (numPoints < 2 || !CanEvaluate()) {
		m_cachedCurve.clear();
		m_cachedParams.clear();
		m_cacheValid = false;
		return {};
	}

	auto t0 = std::chrono::high_resolution_clock::now();

	double tMin = 0.0, tMax = 0.0;
	Domain(tMin, tMax);
	int m = static_cast<int>(controlPoints.size());
	int p = EffectiveDegree();

	m_cachedCurve.resize(numPoints);
	m_cachedParams.resize(numPoints);
	std::vector<double> basis;

	for (int s = 0; s < numPoints; ++s) {
		double t = tMin + (tMax - tMin) * (static_cast<double>(s) / (numPoints - 1));
		m_cachedParams[s] = t;

		int span = FindKnotSpan(t, m, p, knots);
		EvalBasisAtSpan(span, p, t, knots, basis);

		glm::dvec2 num(0.0);
		double den = 0.0;
		for (int j = 0; j <= p; ++j) {
			int idx = span - p + j;
			double wb = static_cast<double>(weights[idx]) * basis[j];
			num += wb * glm::dvec2(controlPoints[idx]);
			den += wb;
		}
		m_cachedCurve[s] = (den != 0.0) ? glm::vec2(num / den) : glm::vec2(0.0f);
	}

	auto t1 = std::chrono::high_resolution_clock::now();

	m_cachedNumPoints = numPoints;
	m_cachedDegree = p;
	m_cachedCtrlCount = controlPoints.size();
	m_cacheValid = true;

	m_lastStats.spanStart = p;
	m_lastStats.spanEnd = m - 1;
	m_lastStats.sampleStart = 0;
	m_lastStats.sampleEnd = numPoints - 1;
	m_lastStats.updatedSamples = numPoints;
	m_lastStats.totalSamples = numPoints;
	m_lastStats.microseconds = std::chrono::duration<double, std::micro>(t1 - t0).count();
	m_lastStats.wasPartial = false;

	return m_cachedCurve;
}

// Bonus: local-control partial recomputation.
// Moving control point P_k ONLY affects B_{k,p}(t), whose support is the p + 1 knot spans
// [t_k, t_{k+p+1}]. Only samples whose parameter t lies inside this interval (intersected
// with [t_p, t_{n-p}]) are recomputed, using only the p + 1 active control points and B_{i,p}(t).
bool NurbsCurve::UpdateLocalForPoints(const std::vector<int>& modifiedIndices, int numPoints)
{
	SyncParameters();
	if (modifiedIndices.empty() || !CanEvaluate() || !HasValidCache(numPoints)) {
		Evaluate(numPoints);
		return false;
	}

	auto t0 = std::chrono::high_resolution_clock::now();

	double tMin = 0.0, tMax = 0.0;
	Domain(tMin, tMax);
	int m = static_cast<int>(controlPoints.size());
	int p = EffectiveDegree();

	// Mark only samples inside the union of supports [t_k, t_{k+p+1}] of modified points
	std::vector<uint8_t> dirty(numPoints, 0);
	int minSpan = m - 1;
	int maxSpan = p;
	int firstSample = numPoints;
	int lastSample = -1;

	for (int k : modifiedIndices) {
		if (k < 0 || k >= m) continue;
		// Support of B_{k,p}(t) is [knots[k], knots[k + p + 1]] -> spans k .. k + p
		int spLo = std::max(p, k);
		int spHi = std::min(m - 1, k + p);
		if (spLo > spHi) continue;
		minSpan = std::min(minSpan, spLo);
		maxSpan = std::max(maxSpan, spHi);

		double uLo = std::max(tMin, knots[k]);
		double uHi = std::min(tMax, knots[k + p + 1]);
		if (uLo > uHi) continue;

		// Locate affected sample range in m_cachedParams (sorted ascending on [tMin, tMax])
		auto itLo = std::lower_bound(m_cachedParams.begin(), m_cachedParams.end(), uLo);
		auto itHi = std::upper_bound(m_cachedParams.begin(), m_cachedParams.end(), uHi);
		int idxLo = static_cast<int>(itLo - m_cachedParams.begin());
		int idxHi = static_cast<int>(itHi - m_cachedParams.begin()) - 1;

		// Include exact boundary sample if uLo == tMin or uHi == tMax
		if (idxLo > 0 && std::abs(m_cachedParams[idxLo - 1] - uLo) <= 1e-12) --idxLo;
		if (idxHi + 1 < numPoints && std::abs(m_cachedParams[idxHi + 1] - uHi) <= 1e-12) ++idxHi;
		idxLo = std::clamp(idxLo, 0, numPoints - 1);
		idxHi = std::clamp(idxHi, 0, numPoints - 1);

		for (int s = idxLo; s <= idxHi; ++s) {
			dirty[s] = 1;
		}
		firstSample = std::min(firstSample, idxLo);
		lastSample = std::max(lastSample, idxHi);
	}

	int recomputed = 0;
	std::vector<double> basis;
	for (int s = 0; s < numPoints; ++s) {
		if (!dirty[s]) continue;
		double t = m_cachedParams[s];
		int span = FindKnotSpan(t, m, p, knots);
		EvalBasisAtSpan(span, p, t, knots, basis);

		glm::dvec2 num(0.0);
		double den = 0.0;
		for (int j = 0; j <= p; ++j) {
			int idx = span - p + j;
			double wb = static_cast<double>(weights[idx]) * basis[j];
			num += wb * glm::dvec2(controlPoints[idx]);
			den += wb;
		}
		m_cachedCurve[s] = (den != 0.0) ? glm::vec2(num / den) : glm::vec2(0.0f);
		++recomputed;
	}

	auto t1 = std::chrono::high_resolution_clock::now();

	m_lastStats.spanStart = (recomputed > 0) ? minSpan : -1;
	m_lastStats.spanEnd = (recomputed > 0) ? maxSpan : -1;
	m_lastStats.sampleStart = (recomputed > 0) ? firstSample : -1;
	m_lastStats.sampleEnd = (recomputed > 0) ? lastSample : -1;
	m_lastStats.updatedSamples = recomputed;
	m_lastStats.totalSamples = numPoints;
	m_lastStats.microseconds = std::chrono::duration<double, std::micro>(t1 - t0).count();
	m_lastStats.wasPartial = true;

	return true;
}

void NurbsCurve::AddControlPoint(glm::vec2 pt, float weight)
{
	controlPoints.push_back(pt);
	weights.push_back(std::max(0.01f, weight));
	InvalidateCache();
	SyncParameters();
}

void NurbsCurve::RemoveControlPoint(int index)
{
	if (index < 0 || index >= static_cast<int>(controlPoints.size())) return;
	controlPoints.erase(controlPoints.begin() + index);
	if (index < static_cast<int>(weights.size()))
		weights.erase(weights.begin() + index);
	InvalidateCache();
	SyncParameters();
}

void NurbsCurve::DuplicateControlPoint(int index)
{
	if (index < 0 || index >= static_cast<int>(controlPoints.size())) return;
	controlPoints.insert(controlPoints.begin() + index + 1, controlPoints[index]);
	float w = (index < static_cast<int>(weights.size())) ? weights[index] : 1.0f;
	if (index < static_cast<int>(weights.size()))
		weights.insert(weights.begin() + index + 1, w);
	else
		weights.push_back(w);
	InvalidateCache();
	SyncParameters();
}

void NurbsCurve::SetWeight(int index, float w)
{
	SyncParameters();
	if (index < 0 || index >= static_cast<int>(weights.size())) return;
	weights[index] = std::max(0.01f, w);
}

bool NurbsCurve::SetCustomKnots(const std::vector<double>& newKnots, std::string* errorOut)
{
	int m = static_cast<int>(controlPoints.size());
	if (m < 2) {
		if (errorOut) *errorOut = "Need at least 2 control points.";
		return false;
	}
	int p = EffectiveDegree();
	int expected = m + p + 1;
	if (static_cast<int>(newKnots.size()) != expected) {
		if (errorOut) {
			*errorOut = "Expected " + std::to_string(expected) + " knots (M + p + 1 = "
				+ std::to_string(m) + " + " + std::to_string(p) + " + 1), got "
				+ std::to_string(newKnots.size()) + ".";
		}
		return false;
	}
	if (!IsNonDecreasing(newKnots)) {
		if (errorOut) *errorOut = "Knot vector must be non-decreasing (t_i <= t_{i+1}).";
		return false;
	}
	if (newKnots[p] >= newKnots[m]) {
		if (errorOut) *errorOut = "Invalid domain: need t_p < t_{n-p}.";
		return false;
	}
	knotMode = KnotMode::Custom;
	knots = newKnots;
	InvalidateCache();
	return true;
}

bool NurbsCurve::ParseKnotString(const std::string& text, std::string* errorOut)
{
	std::string cleaned = text;
	for (char& ch : cleaned) {
		if (ch == ',' || ch == ';' || ch == '[' || ch == ']') ch = ' ';
	}
	std::istringstream iss(cleaned);
	std::vector<double> parsed;
	double val = 0.0;
	while (iss >> val) {
		if (!std::isfinite(val)) {
			if (errorOut) *errorOut = "Non-finite knot value.";
			return false;
		}
		parsed.push_back(val);
	}
	if (!iss.eof()) {
		if (errorOut) *errorOut = "Could not parse knot values (use numbers separated by spaces or commas).";
		return false;
	}
	return SetCustomKnots(parsed, errorOut);
}

std::string NurbsCurve::FormatKnotString() const
{
	std::ostringstream oss;
	for (size_t i = 0; i < knots.size(); ++i) {
		if (i > 0) oss << ' ';
		double v = knots[i];
		if (std::abs(v - std::round(v)) < 1e-6) {
			oss << static_cast<long long>(std::llround(v));
		}
		else {
			oss << std::fixed << std::setprecision(3) << v;
			oss.unsetf(std::ios::fixed);
		}
	}
	return oss.str();
}

// Partie 2.3: interpolate control point P_k by repeating an interior knot p times.
// When knots[k+1] == knots[k+2] == ... == knots[k+p] == u with knots[k] < u < knots[k+p+1],
// Cox-de-Boor yields B_{k,p}(u) = 1 and all other basis functions 0, so C(u) = P_k.
bool NurbsCurve::InterpolatePointByKnot(int k)
{
	int m = static_cast<int>(controlPoints.size());
	if (m < 2 || k < 0 || k >= m) return false;
	int p = EffectiveDegree();
	int count = m + p + 1;

	// Endpoints are interpolated by clamping
	if (k == 0 || k == m - 1) {
		knotMode = KnotMode::Clamped;
		SyncParameters();
		InvalidateCache();
		return true;
	}

	// Build a valid non-decreasing knot vector where knots[k+1 .. k+p] = u
	// and knots[k] < u < knots[k+p+1]. Keep clamped ends whenever they don't conflict.
	std::vector<double> t(count, 0.0);
	bool clampLeft = (k >= p);
	bool clampRight = (k <= m - 1 - p);

	double val = 0.0;
	for (int i = 0; i <= k; ++i) {
		if (clampLeft && i <= p) {
			t[i] = 0.0;
		}
		else {
			if (i > 0) val += 1.0;
			t[i] = val;
		}
	}

	// Repeated knot of multiplicity p at indices [k + 1 .. k + p]
	double u = t[k] + 1.0;
	for (int i = k + 1; i <= k + p; ++i) t[i] = u;

	val = u;
	for (int i = k + p + 1; i < count; ++i) {
		if (clampRight && i >= m) {
			t[i] = (i == m) ? (val + 1.0) : t[m];
		}
		else {
			val += 1.0;
			t[i] = val;
		}
	}

	return SetCustomKnots(t, nullptr);
}

// Partie 2.3: interpolate control point P_k by repeating P_k so it has multiplicity p.
// With p consecutive identical control points, at the corresponding knot all p active
// non-zero basis functions weight P_k and sum to 1 -> C(t) = P_k.
void NurbsCurve::InterpolatePointByRepetition(int k)
{
	int m = static_cast<int>(controlPoints.size());
	if (m < 2 || k < 0 || k >= m) return;
	int p = EffectiveDegree();

	// Count existing consecutive copies around k
	glm::vec2 target = controlPoints[k];
	int count = 0;
	for (int i = k; i >= 0 && controlPoints[i] == target; --i) ++count;
	for (int i = k + 1; i < m && controlPoints[i] == target; ++i) ++count;

	int needed = p - count;
	for (int c = 0; c < needed; ++c) {
		DuplicateControlPoint(k);
	}
}

bool NurbsCurve::IsClosed() const
{
	if (m_cachedCurve.size() < 3) return false;
	return glm::length(m_cachedCurve.front() - m_cachedCurve.back()) < 1e-2f;
}
