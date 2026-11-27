#include <glad/glad.h>
#include <glfw/glfw3.h>
#include <vector>
#include <algorithm>
#include <chrono>
#include <string>
#include <glm/gtc/matrix_transform.hpp>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include "LineRenderer.h"
#include "Bezier.h"
#include "CurveList.h"

static CurveList g_curves;                       // every curve (linked list)
static CurveNode* g_selected = nullptr;          // curve being edited (nullptr = none)
static int  g_numPoints = 100;                   // number of computed curve points (step = 1 / (numPoints - 1))
static bool g_useCasteljau = true;               // false = direct formula (Bernstein + Pascal)
static bool g_showPolygon = true;                // show control polygon and control points

static void OnMouseButton(GLFWwindow* window, int button, int action, int mods)
{
	if (ImGui::GetIO().WantCaptureMouse) return;   // click was on the ImGui panel

	if (button == GLFW_MOUSE_BUTTON_LEFT && action == GLFW_PRESS) {
		double x, y;
		glfwGetCursorPos(window, &x, &y);            // pixels, origin = top-left corner
		if (!g_selected) g_selected = g_curves.PushBack();
		g_selected->curve.controlPoints.push_back({ (float)x, (float)y });
	}
}


static void OnChar(GLFWwindow* window, unsigned int codepoint)
{
	if (ImGui::GetIO().WantCaptureKeyboard) return;   // typing into an ImGui field

	if (codepoint == '+') g_numPoints += 10;                                // smaller step: smoother curve
	if (codepoint == '-') g_numPoints = std::max(2, g_numPoints - 10);      // bigger step: at least 2 points
}

static void DrawControlPanel(double computeMicroseconds)
{
	ImGui::SetNextWindowPos(ImVec2(10, 10), ImGuiCond_FirstUseEver);
	ImGui::Begin("Bezier");

	ImGui::Text("Curves: %d", g_curves.Size());
	if (ImGui::Button("New curve")) g_selected = g_curves.PushBack();

	int index = 0;
	for (CurveNode* n = g_curves.Head(); n; n = n->next, ++index) {
		ImGui::PushID(index);
		std::string label = "Curve " + std::to_string(index) + " (" + std::to_string(n->curve.controlPoints.size()) + " pts)";
		if (ImGui::Selectable(label.c_str(), n == g_selected)) g_selected = n;
		ImGui::PopID();
	}

	ImGui::BeginDisabled(g_selected == nullptr);
	if (ImGui::Button("Delete curve")) {
		// Pick the new selection BEFORE Remove: the node is freed afterwards
		CurveNode* toDelete = g_selected;
		g_selected = toDelete->next ? toDelete->next : toDelete->prev;
		g_curves.Remove(toDelete);
	}
	ImGui::EndDisabled();
	ImGui::Separator();

	ImGui::Text("Method");
	if (ImGui::RadioButton("De Casteljau", g_useCasteljau)) g_useCasteljau = true;
	ImGui::SameLine();
	if (ImGui::RadioButton("Direct (Pascal)", !g_useCasteljau)) g_useCasteljau = false;

	ImGui::SliderInt("Curve points", &g_numPoints, 2, 2000);
	ImGui::TextDisabled("+ / - keys: change by 10");
	ImGui::Text("Step: %.5f", 1.0f / (g_numPoints - 1));
	ImGui::Text("Compute time: %.1f us", computeMicroseconds);

	ImGui::Separator();
	ImGui::Checkbox("Show control polygon", &g_showPolygon);
	if (ImGui::Button("Clear all")) {
		g_curves.Clear();
		g_selected = nullptr;
	}

	ImGui::End();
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
	glfwSetCharCallback(window, OnChar);

	IMGUI_CHECKVERSION();
	ImGui::CreateContext();
	ImGui::StyleColorsDark();
	ImGui_ImplGlfw_InitForOpenGL(window, true);
	ImGui_ImplOpenGL3_Init("#version 330");

	LineRenderer renderer;
	if (!renderer.Init()) return -1;

	while (!glfwWindowShouldClose(window)) {
		glfwPollEvents();

		ImGui_ImplOpenGL3_NewFrame();
		ImGui_ImplGlfw_NewFrame();
		ImGui::NewFrame();

		glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
		glClear(GL_COLOR_BUFFER_BIT);

		double totalUs = 0.0;

		int fbW, fbH, winW, winH;
		glfwGetFramebufferSize(window, &fbW, &fbH);
		glfwGetWindowSize(window, &winW, &winH);
		if (winW > 0 && winH > 0) {                              // window minimized: skip
			glViewport(0, 0, fbW, fbH);
			// 1 unit = 1 pixel, Y pointing down like the mouse
			renderer.SetProjection(glm::ortho(0.0f, (float)winW, (float)winH, 0.0f));

			for (CurveNode* n = g_curves.Head(); n; n = n->next) {
				const auto& ctrl = n->curve.controlPoints;
				bool isSelected = (n == g_selected);

				auto t0 = std::chrono::high_resolution_clock::now();
				auto curve = g_useCasteljau
					? Bezier::computeCasteljauCurve(ctrl, g_numPoints)
					: Bezier::computeBezierCurve(ctrl, g_numPoints);
				auto t1 = std::chrono::high_resolution_clock::now();
				totalUs += std::chrono::duration<double, std::micro>(t1 - t0).count();

				// Only the selected curve shows its control polygon
				if (isSelected && g_showPolygon) {
					renderer.Draw(ctrl, GL_LINE_STRIP, { 0.5f, 0.5f, 0.5f });
					renderer.Draw(ctrl, GL_POINTS, { 1.0f, 0.8f, 0.2f });
				}
				renderer.Draw(curve, GL_LINE_STRIP, isSelected ? glm::vec3(0.2f, 0.8f, 1.0f) : glm::vec3(0.25f, 0.4f, 0.5f));
			}
		}

		DrawControlPanel(totalUs);
		ImGui::Render();
		ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());   // UI drawn last, on top of the curves

		glfwSwapBuffers(window);
	}

	renderer.Shutdown();
	ImGui_ImplOpenGL3_Shutdown();
	ImGui_ImplGlfw_Shutdown();
	ImGui::DestroyContext();

	glfwDestroyWindow(window);
	glfwTerminate();
	return 0;
}
