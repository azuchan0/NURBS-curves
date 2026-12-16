#define SOL_ALL_SAFETIES_ON 1
#include "ScriptEngine.h"
#include <algorithm>
#include <cctype>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>
#include <sol/sol.hpp>
#include "Editor.h"
#include "Conics.h"

namespace fs = std::filesystem;

// Only valid while the curve exists
struct LuaCurve
{
	CurveNode* node = nullptr;
};

static Editor*                    s_ed = nullptr;
static std::unique_ptr<sol::state> s_lua;
static fs::path                   s_exeDir;
static fs::path                   s_folder;
static std::string                s_error;
static std::unordered_map<std::string, sol::protected_function>   s_bindings;
static std::vector<std::pair<std::string, sol::protected_function>> s_demos;

static std::string Lower(std::string s)
{
	std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return (char)std::tolower(c); });
	return s;
}

static KnotMode ParseKnotMode(const std::string& mode)
{
	std::string m = Lower(mode);
	if (m == "uniform") return KnotMode::Uniform;
	if (m == "custom")  return KnotMode::Custom;
	return KnotMode::Clamped;
}

static void SetError(const std::string& message)
{
	s_error = message;
	std::fprintf(stderr, "[lua] %s\n", message.c_str());
}

static bool Check(const sol::protected_function_result& result, const std::string& where)
{
	if (result.valid()) return true;
	sol::error err = result;
	SetError(where + ": " + err.what());
	return false;
}

static void BindCurveType(sol::state& lua)
{
	lua.new_usertype<LuaCurve>("Curve", sol::no_constructor,
		"add_point", [](LuaCurve& c, float x, float y) { c.node->curve->AddControlPoint({ x, y }); },
		"point_count", [](LuaCurve& c) { return (int)c.node->curve->controlPoints.size(); },
		"set_label", [](LuaCurve& c, const std::string& label) { c.node->curve->label = label; },
		"select", [](LuaCurve& c) { s_ed->SelectCurve(c.node); },

		// Bezier only
		"set_continuity", [](LuaCurve& c, int k) {
			if (BezierCurve* bc = AsBezier(c.node)) { bc->continuity = k; bc->InvalidateCache(); }
		},
		"set_closure", [](LuaCurve& c, int k) {
			BezierCurve* bc = AsBezier(c.node);
			if (!bc) return;
			if (bc->closure < 0 && k >= 0 && !bc->controlPoints.empty())
				bc->AddControlPoint(bc->controlPoints.front());
			bc->closure = k;
			bc->InvalidateCache();
		},

		"set_knots", [](LuaCurve& c, sol::table t) {
			std::vector<double> knots;
			for (size_t i = 1; i <= t.size(); ++i) knots.push_back(t[i]);
			std::string err;
			if (!c.node->curve->SetCustomKnots(knots, &err)) throw std::runtime_error(err);
		},
		"non_uniform_knots", [](LuaCurve& c) {
			NurbsCurve& curve = *c.node->curve;
			curve.SetCustomKnots(NurbsCurve::MakeNonUniformKnots((int)curve.controlPoints.size(), curve.EffectiveDegree()));
		},
		"interpolate_by_knot", [](LuaCurve& c, int index) { c.node->curve->InterpolatePointByKnot(index); },
		"set_weight", [](LuaCurve& c, int index, float w) { c.node->curve->SetWeight(index, w); }
	);
}

static void BindEditor(sol::state& lua)
{
	sol::table ed = lua.create_named_table("editor");

	ed["delete_selected_points"]    = [] { s_ed->DeleteSelectedPoints(); };
	ed["duplicate_selected_points"] = [] { s_ed->DuplicateSelectedPoints(); };
	ed["deselect_points"]           = [] { s_ed->selectedPoints.clear(); };
	ed["delete_curve"]              = [] { s_ed->DeleteSelectedCurve(); };
	ed["reset_view"]                = [] { s_ed->camera = Camera2D(); };
	ed["get_points"]                = [] { return s_ed->numPoints; };
	ed["set_points"]                = [](int n) { s_ed->numPoints = std::max(2, n); };
	ed["is_editing_window"]         = [] { return s_ed->editWindow; };
	ed["stop_window_edit"]          = [] { s_ed->editWindow = false; };
	ed["new_curve"] = [](sol::optional<std::string> kind) {
		CurveKind k = s_ed->newCurveKind;
		if (kind) {
			std::string name = Lower(*kind);
			if (name == "bezier")       k = CurveKind::Bezier;
			else if (name == "bspline") k = CurveKind::BSpline;
			else if (name == "nurbs")   k = CurveKind::Nurbs;
		}
		s_ed->SelectCurve(s_ed->CreateCurveOfKind(k));
	};

	ed["canvas_center"] = [] { glm::vec2 c = s_ed->CanvasCenterWorld(); return std::make_tuple(c.x, c.y); };
	ed["pixel"]         = [] { return s_ed->PixelSize(); };
	ed["apply_joins"]   = [] { s_ed->ApplyJoins(); };

	ed["add_bezier"]  = [] { return LuaCurve{ s_ed->curves.PushBackBezier() }; };
	ed["add_bspline"] = [](int degree, const std::string& mode) { return LuaCurve{ s_ed->curves.PushBackBSpline(degree, ParseKnotMode(mode)) }; };
	ed["add_nurbs"]   = [](int degree, const std::string& mode) { return LuaCurve{ s_ed->curves.PushBackNurbs(degree, ParseKnotMode(mode)) }; };

	// Angles in radians
	ed["add_circle"] = [](float cx, float cy, float r) {
		return LuaCurve{ s_ed->curves.PushBack(Conics::CreateCircle({ cx, cy }, r)) };
	};
	ed["add_ellipse"] = [](float cx, float cy, float rx, float ry, sol::optional<float> rot) {
		return LuaCurve{ s_ed->curves.PushBack(Conics::CreateEllipse({ cx, cy }, rx, ry, rot.value_or(0.0f))) };
	};
	ed["add_parabola"] = [](float cx, float cy, float halfWidth, float height, sol::optional<float> rot) {
		return LuaCurve{ s_ed->curves.PushBack(Conics::CreateParabola({ cx, cy }, halfWidth, height, rot.value_or(0.0f))) };
	};
	ed["add_hyperbola"] = [](float cx, float cy, float a, float b, float maxU, bool right, sol::optional<float> rot) {
		return LuaCurve{ s_ed->curves.PushBack(Conics::CreateHyperbolaBranch({ cx, cy }, a, b, maxU, right, rot.value_or(0.0f))) };
	};

	lua.set_function("bind", [](const std::string& key, sol::protected_function fn) { s_bindings[Lower(key)] = fn; });
	lua.set_function("demo", [](const std::string& title, sol::protected_function fn) { s_demos.emplace_back(title, fn); });
}

static fs::path FindScriptsFolder()
{
	// Project folder first (run from VS), then next to the exe
	for (const fs::path& base : { fs::current_path(), s_exeDir }) {
		fs::path dir = base / "scripts";
		if (fs::exists(dir / "input.lua")) return dir;
	}
	return {};
}

static void ClearScriptState()
{
	// Functions before the state
	s_bindings.clear();
	s_demos.clear();
	s_lua.reset();
}

namespace Scripting
{
	bool Init(Editor& editor, const fs::path& exeDir)
	{
		s_ed = &editor;
		s_exeDir = exeDir;
		return Reload();
	}

	bool Reload()
	{
		ClearScriptState();
		s_error.clear();

		s_lua = std::make_unique<sol::state>();
		s_lua->open_libraries(sol::lib::base, sol::lib::math, sol::lib::string, sol::lib::table);
		BindCurveType(*s_lua);
		BindEditor(*s_lua);

		s_folder = FindScriptsFolder();
		if (s_folder.empty()) {
			SetError("scripts/input.lua not found");
			return false;
		}

		bool ok = true;
		for (const char* file : { "input.lua", "demos.lua" }) {
			fs::path path = s_folder / file;
			if (!fs::exists(path)) continue;
			ok &= Check(s_lua->safe_script_file(path.string(), sol::script_pass_on_error), file);
		}
		return ok;
	}

	void Shutdown()
	{
		ClearScriptState();
	}

	bool OnKey(const std::string& key)
	{
		auto it = s_bindings.find(key);
		if (it == s_bindings.end()) return false;
		Check(it->second(), "key '" + key + "'");
		return true;
	}

	int DemoCount() { return (int)s_demos.size(); }

	const std::string& DemoTitle(int index) { return s_demos[index].first; }

	void RunDemo(int index)
	{
		if (index < 0 || index >= DemoCount()) return;
		sol::protected_function fn = s_demos[index].second;
		Check(fn(), "demo '" + s_demos[index].first + "'");
	}

	const std::string& LastError() { return s_error; }

	std::string ScriptsFolder() { return s_folder.string(); }
}
