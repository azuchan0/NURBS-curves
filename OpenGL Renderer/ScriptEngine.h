#pragma once
#include <filesystem>
#include <string>

struct Editor;

// Lua (sol2): scripts/input.lua = shortcuts, scripts/demos.lua = demo scenes
namespace Scripting
{
	bool Init(Editor& editor, const std::filesystem::path& exeDir);
	bool Reload();
	void Shutdown();

	bool OnKey(const std::string& key);   // false if the key is not bound

	int                DemoCount();
	const std::string& DemoTitle(int index);
	void               RunDemo(int index);

	const std::string& LastError();
	std::string        ScriptsFolder();
}
