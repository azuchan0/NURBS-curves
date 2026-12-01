#pragma once
#include <glfw/glfw3.h>

enum class CursorType { Arrow, Pointer, Move, Crosshair, ResizeNWSE, ResizeNESW, ResizeEW, ResizeNS, Count };

// Owns the standard GLFW cursors and switches between them
class Cursors
{
public:
	void Init();
	void Shutdown();
	void Set(GLFWwindow* window, CursorType type);

private:
	GLFWcursor* m_cursors[(int)CursorType::Count] = {};
	CursorType  m_current = CursorType::Count;
};
