#include "BSplineCurve.h"

void BSplineCurve::SyncParameters()
{
	weights.assign(controlPoints.size(), 1.0f);
	NurbsCurve::SyncParameters();
}

void BSplineCurve::SetWeight(int /*index*/, float /*w*/)
{
	// B-Splines are non-rational: all weights stay equal to 1.0
	weights.assign(controlPoints.size(), 1.0f);
}
