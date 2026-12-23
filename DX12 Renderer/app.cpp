#include <cstdio>
#include <exception>
#include <filesystem>
#include "Dx12Context.h"
#include "Dx12LineRenderer.h"
#include <glfw/glfw3.h>
#define GLFW_EXPOSE_NATIVE_WIN32
#include <glfw/glfw3native.h>
#include <imgui.h>
#include <imgui_impl_dx12.h>
#include <imgui_impl_glfw.h>
#include "Editor.h"
#include "Input.h"
#include "ScriptEngine.h"
#include "SceneRenderer.h"
#include "EditorUI.h"

static void InitImGuiBackends(GLFWwindow* window, Dx12Context& context)
{
	ImGui_ImplGlfw_InitForOther(window, true);

	ImGui_ImplDX12_InitInfo info;
	info.Device = context.Device();
	info.CommandQueue = context.Queue();
	info.NumFramesInFlight = Dx12Context::kFrameCount;
	info.RTVFormat = Dx12Context::kFormat;
	info.SrvDescriptorHeap = context.SrvHeap();
	info.UserData = &context;
	info.SrvDescriptorAllocFn = [](ImGui_ImplDX12_InitInfo* i, D3D12_CPU_DESCRIPTOR_HANDLE* cpu, D3D12_GPU_DESCRIPTOR_HANDLE* gpu) {
		static_cast<Dx12Context*>(i->UserData)->AllocateSrv(cpu, gpu);
	};
	info.SrvDescriptorFreeFn = [](ImGui_ImplDX12_InitInfo* i, D3D12_CPU_DESCRIPTOR_HANDLE cpu, D3D12_GPU_DESCRIPTOR_HANDLE) {
		static_cast<Dx12Context*>(i->UserData)->FreeSrv(cpu);
	};
	ImGui_ImplDX12_Init(&info);
}

static void Run(GLFWwindow* window, const std::filesystem::path& exeDir)
{
	int winW, winH, fbW, fbH;
	glfwGetFramebufferSize(window, &fbW, &fbH);

	Dx12Context context;
	context.Init(glfwGetWin32Window(window), fbW, fbH);
	Dx12LineRenderer lines(context);
	lines.Init();
	SceneRenderer scene(lines);

	Editor editor;
	Input::Install(window, editor);   // before ImGui so it chains our callbacks
	EditorUI::Init();
	InitImGuiBackends(window, context);
	Scripting::Init(editor, exeDir);

	while (!glfwWindowShouldClose(window)) {
		// Nothing to draw while minimized, and Present would not wait for the vsync
		if (glfwGetWindowAttrib(window, GLFW_ICONIFIED)) {
			glfwWaitEvents();
			continue;
		}
		glfwPollEvents();

		ImGui_ImplDX12_NewFrame();
		ImGui_ImplGlfw_NewFrame();
		ImGui::NewFrame();

		glfwGetWindowSize(window, &winW, &winH);
		glfwGetFramebufferSize(window, &fbW, &fbH);
		editor.windowSize = { (float)winW, (float)winH };

		editor.ApplyJoins();
		editor.UpdateIntersections();
		HoverInfo hover = Input::ComputeHover(window);
		Input::UpdateCursor(window, hover);

		context.BeginFrame(fbW, fbH);

		double evalUs = 0.0;
		if (winW > 0 && winH > 0)
			evalUs = scene.Draw(editor, hover, fbW, fbH);

		EditorUI::Draw(editor, hover, evalUs);
		ImGui::Render();
		ID3D12DescriptorHeap* heaps[] = { context.SrvHeap() };
		context.CommandList()->SetDescriptorHeaps(1, heaps);
		ImGui_ImplDX12_RenderDrawData(ImGui::GetDrawData(), context.CommandList());

		context.EndFrame();
	}

	context.WaitIdle();
	Scripting::Shutdown();
	Input::Shutdown();
	ImGui_ImplDX12_Shutdown();
	ImGui_ImplGlfw_Shutdown();
	EditorUI::Shutdown();
}

int main(int /*argc*/, char** argv)
{
	if (!glfwInit()) return -1;

	glfwWindowHint(GLFW_CLIENT_API, GLFW_NO_API);
	GLFWwindow* window = glfwCreateWindow(1360, 780, "Bezier / B-Spline / NURBS Editor (DirectX 12)", nullptr, nullptr);
	if (!window) {
		glfwTerminate();
		return -1;
	}

	int result = 0;
	try {
		Run(window, std::filesystem::absolute(argv[0]).parent_path());
	}
	catch (const std::exception& e) {
		std::fprintf(stderr, "[dx12] %s\n", e.what());
		MessageBoxA(nullptr, e.what(), "DX12 Renderer", MB_ICONERROR);
		result = -1;
	}

	glfwDestroyWindow(window);
	glfwTerminate();
	return result;
}
