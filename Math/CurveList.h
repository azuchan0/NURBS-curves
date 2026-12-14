#pragma once
#include <memory>
#include "NurbsCurve.h"
#include "BSplineCurve.h"
#include "Bezier.h"

struct CurveNode {
	std::unique_ptr<NurbsCurve> curve;
	CurveNode* prev = nullptr;   // pointer to the previous curve in the list
	CurveNode* next = nullptr;   // pointer to the next curve in the list
};

// Doubly linked list of polymorphic curves (NurbsCurve is the base class of
// BSplineCurve, BezierCurve, and exact NURBS conics): O(1) insert/remove.
class CurveList {
public:
	CurveList() = default;
	~CurveList();

	CurveList(const CurveList&) = delete;
	CurveList& operator=(const CurveList&) = delete;

	CurveNode* PushBack(std::unique_ptr<NurbsCurve> curve);
	CurveNode* PushBack();   // defaults to a new BezierCurve
	CurveNode* PushBackBezier();
	CurveNode* PushBackBSpline(int degree = 3, KnotMode mode = KnotMode::Uniform);
	CurveNode* PushBackNurbs(int degree = 3, KnotMode mode = KnotMode::Clamped);

	void Remove(CurveNode* node);
	void Clear();

	CurveNode* Head() const { return m_head; }
	CurveNode* Tail() const { return m_tail; }
	int Size() const { return m_size; }

private:
	CurveNode* m_head = nullptr;   // pointer to the first curve in the list
	CurveNode* m_tail = nullptr;   // pointer to the last curve in the list
	int m_size = 0;                // number of curves in the list
};
