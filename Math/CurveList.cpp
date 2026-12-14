#include "CurveList.h"

CurveList::~CurveList()
{
	Clear();
}

CurveNode* CurveList::PushBack(std::unique_ptr<NurbsCurve> curve)
{
	CurveNode* node = new CurveNode();
	node->curve = std::move(curve);
	if (m_tail) {
		m_tail->next = node;
		node->prev = m_tail;
		m_tail = node;
	}
	else {
		m_head = m_tail = node;
	}
	++m_size;
	return node;
}

CurveNode* CurveList::PushBack()
{
	return PushBackBezier();
}

CurveNode* CurveList::PushBackBezier()
{
	return PushBack(std::make_unique<BezierCurve>());
}

CurveNode* CurveList::PushBackBSpline(int degree, KnotMode mode)
{
	return PushBack(std::make_unique<BSplineCurve>(degree, mode));
}

CurveNode* CurveList::PushBackNurbs(int degree, KnotMode mode)
{
	return PushBack(std::make_unique<NurbsCurve>(degree, mode));
}

void CurveList::Clear()
{
	CurveNode* node = m_head;
	while (node) {
		CurveNode* next = node->next;
		delete node;
		node = next;
	}
	m_head = m_tail = nullptr;
	m_size = 0;
}

void CurveList::Remove(CurveNode* node)
{
	if (!node) return;
	if (node->prev) {
		node->prev->next = node->next;
	}
	else {
		m_head = node->next;
	}
	if (node->next) {
		node->next->prev = node->prev;
	}
	else {
		m_tail = node->prev;
	}
	delete node;
	--m_size;
}
