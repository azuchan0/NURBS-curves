#include "CurveList.h"

CurveList::~CurveList()
{
	Clear();
}

CurveNode* CurveList::PushBack()
{
	CurveNode* node = new CurveNode();
	if (m_tail) {
		m_tail->next = node;
		node->prev = m_tail;
		m_tail = node;
	}
	else {
		m_head = m_tail = node;
	}
	m_size++;
	return node;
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

