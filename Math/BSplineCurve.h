#pragma once
#include "NurbsCurve.h"

// Non-rational B-Spline: special case of NURBS with all weights equal to 1.
class BSplineCurve : public NurbsCurve {
public:
	BSplineCurve(int deg = 3, KnotMode mode = KnotMode::Uniform)
		: NurbsCurve(deg, mode) {}

	CurveKind   Kind() const override { return CurveKind::BSpline; }
	const char* TypeName() const override { return "B-Spline"; }

	void SyncParameters() override;
	void SetWeight(int index, float w) override;
};
