#pragma once
#include <vector>
#include <glm/vec2.hpp>

struct BezierCurve {
	std::vector<glm::vec2> controlPoints;   // control points of the curve
	int continuity = -1;                     // join with the previous curve: -1 none, 0 = C0, 1 = C1, 2 = C2
	int closure = -1;                        // closed curve: -1 open, 0 = C0 (Pn = P0), 1 = C1, 2 = C2
};

struct CurveNode {
	BezierCurve curve;
	CurveNode* prev = nullptr;   // pointer to the previous curve in the list
	CurveNode* next = nullptr;   // pointer to the next curve in the list
};

// double linked list of curves, O(1) insertion and removal, O(n) search
class CurveList {
public:
	CurveList() = default;
	~CurveList();

	CurveList(const CurveList&) = delete;
	CurveList& operator=(const CurveList&) = delete;

	CurveNode* PushBack();
	void Remove(CurveNode* node);
	void Clear();

	CurveNode* Head() const { return m_head; }
	CurveNode* Tail() const { return m_tail; }
	int Size() const { return m_size; }

private:
	CurveNode* m_head = nullptr;   // pointer to the first curve in the list
	CurveNode* m_tail = nullptr;   // pointer to the last curve in the list
	int m_size = 0;         // number of curves in the list
};
