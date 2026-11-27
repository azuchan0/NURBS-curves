#include <glad/glad.h>
#include <glfw/glfw3.h>
#include <vector>
#include <glm/gtc/matrix_transform.hpp>   
#include "LineRenderer.h"
#include "Bezier.h"

static std::vector<glm::vec2> g_controlPoints;   // temporary: becomes a linked list of curves later


static void OnMouseButton(GLFWwindow* window, int button, int action, int mods)
{
	if (button == GLFW_MOUSE_BUTTON_LEFT && action == GLFW_PRESS) {
		double x, y;
		glfwGetCursorPos(window, &x, &y);            // pixels, origin = top-left corner
		g_controlPoints.push_back({ (float)x, (float)y });
	}
}

int main() {
	if (!glfwInit()) {
		return -1;
	}

	glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
	glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
	glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);

	GLFWwindow* window = glfwCreateWindow(1280, 720, "Bezier Curve", nullptr, nullptr);
	if (!window) {
		glfwTerminate();
		return -1;
	}
	glfwMakeContextCurrent(window);
	glfwSwapInterval(1);

	if (!gladLoadGLLoader((GLADloadproc)glfwGetProcAddress)) {
		glfwTerminate();
		return -1;
	}

	glfwSetMouseButtonCallback(window, OnMouseButton);

	LineRenderer renderer;
	if (!renderer.Init()) return -1;

	while (!glfwWindowShouldClose(window)) {
		glClear(GL_COLOR_BUFFER_BIT);

		int fbW, fbH, winW, winH;
		glfwGetFramebufferSize(window, &fbW, &fbH);
		glfwGetWindowSize(window, &winW, &winH);
		if (winW > 0 && winH > 0) {                              // window minimized: skip
			glViewport(0, 0, fbW, fbH);
			// 1 unit = 1 pixel, Y pointing down like the mouse
			renderer.SetProjection(glm::ortho(0.0f, (float)winW, (float)winH, 0.0f));

			renderer.Draw(g_controlPoints, GL_LINE_STRIP, { 0.5f, 0.5f, 0.5f });   // control polygon (grey)
			renderer.Draw(g_controlPoints, GL_POINTS, { 1.0f, 0.8f, 0.2f });   // control points (yellow)

			auto curve = Bezier::computeCasteljauCurve(g_controlPoints, 200);
			renderer.Draw(curve, GL_LINE_STRIP, { 0.2f, 0.8f, 1.0f });             // Bezier curve (blue)
		}

		glfwSwapBuffers(window);
		glfwPollEvents();
	}

	glfwDestroyWindow(window);
	glfwTerminate();
	return 0;
}