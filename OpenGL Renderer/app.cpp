#include <filesystem>
#include <glad/glad.h>
#include <glfw/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include "Editor.h"
#include "Input.h"
#include "ScriptEngine.h"
#include "GLLineRenderer.h"
#include "SceneRenderer.h"
#include "EditorUI.h"

int main(int /*argc*/, char** argv)
{
	if (!glfwInit()) return -1;

	glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
	glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
	glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);

	GLFWwindow* window = glfwCreateWindow(1360, 780, "Bezier / B-Spline / NURBS Editor", nullptr, nullptr);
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

	Editor editor;
	Input::Install(window, editor);   // before ImGui so it chains our callbacks
	EditorUI::Init();
	ImGui_ImplGlfw_InitForOpenGL(window, true);
	ImGui_ImplOpenGL3_Init("#version 330");
	Scripting::Init(editor, std::filesystem::absolute(argv[0]).parent_path());

	GLLineRenderer lines;
	if (!lines.Init()) return -1;
	SceneRenderer scene(lines);

	while (!glfwWindowShouldClose(window)) {
		glfwPollEvents();
		ImGui_ImplOpenGL3_NewFrame();
		ImGui_ImplGlfw_NewFrame();
		ImGui::NewFrame();

		int winW, winH, fbW, fbH;
		glfwGetWindowSize(window, &winW, &winH);
		glfwGetFramebufferSize(window, &fbW, &fbH);
		editor.windowSize = { (float)winW, (float)winH };

		editor.ApplyJoins();
		editor.UpdateIntersections();
		HoverInfo hover = Input::ComputeHover(window);
		Input::UpdateCursor(window, hover);

		// Skipped when minimized
		double evalUs = 0.0;
		if (winW > 0 && winH > 0)
			evalUs = scene.Draw(editor, hover, fbW, fbH);

		EditorUI::Draw(editor, hover, evalUs);
		ImGui::Render();
		ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

		glfwSwapBuffers(window);
	}

	lines.Shutdown();
	Scripting::Shutdown();
	Input::Shutdown();
	ImGui_ImplOpenGL3_Shutdown();
	ImGui_ImplGlfw_Shutdown();
	EditorUI::Shutdown();

	glfwDestroyWindow(window);
	glfwTerminate();
	return 0;
}
