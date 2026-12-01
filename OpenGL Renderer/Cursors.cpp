#include "Cursors.h"

void Cursors::Init()
{
	// Standard Windows cursors, provided by GLFW
	m_cursors[(int)CursorType::Arrow]      = glfwCreateStandardCursor(GLFW_ARROW_CURSOR);
	m_cursors[(int)CursorType::Pointer]    = glfwCreateStandardCursor(GLFW_POINTING_HAND_CURSOR);
	m_cursors[(int)CursorType::Move]       = glfwCreateStandardCursor(GLFW_RESIZE_ALL_CURSOR);
	m_cursors[(int)CursorType::Crosshair]  = glfwCreateStandardCursor(GLFW_CROSSHAIR_CURSOR);
	m_cursors[(int)CursorType::ResizeNWSE] = glfwCreateStandardCursor(GLFW_RESIZE_NWSE_CURSOR);
	m_cursors[(int)CursorType::ResizeNESW] = glfwCreateStandardCursor(GLFW_RESIZE_NESW_CURSOR);
	m_cursors[(int)CursorType::ResizeEW]   = glfwCreateStandardCursor(GLFW_RESIZE_EW_CURSOR);
	m_cursors[(int)CursorType::ResizeNS]   = glfwCreateStandardCursor(GLFW_RESIZE_NS_CURSOR);
}

void Cursors::Shutdown()
{
	for (GLFWcursor*& c : m_cursors) {
		if (c) glfwDestroyCursor(c);
		c = nullptr;
	}
}

void Cursors::Set(GLFWwindow* window, CursorType type)
{
	if (type == m_current) return;   // avoid calling the OS every frame
	m_current = type;
	glfwSetCursor(window, m_cursors[(int)type]);
}
