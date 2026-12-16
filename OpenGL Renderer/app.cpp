#include <filesystem>
#include <glad/glad.h>
#include <glfw/glfw3.h>
#include "Editor.h"
#include "Input.h"
#include "ScriptEngine.h"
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
	EditorUI::Init(window);
	Scripting::Init(editor, std::filesystem::absolute(argv[0]).parent_path());

	SceneRenderer scene;
	if (!scene.Init()) return -1;

	while (!glfwWindowShouldClose(window)) {
		glfwPollEvents();
		EditorUI::BeginFrame();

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
		EditorUI::EndFrame();

		glfwSwapBuffers(window);
	}

	scene.Shutdown();
	Scripting::Shutdown();
	Input::Shutdown();
	EditorUI::Shutdown();

	glfwDestroyWindow(window);
	glfwTerminate();
	return 0;
}
