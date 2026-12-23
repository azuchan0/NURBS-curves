#pragma once
#include <vector>
#include <glm/glm.hpp>

enum class Primitive { Points, Lines, LineStrip, LineLoop };

// What SceneRenderer needs from a graphics API (OpenGL: GLLineRenderer, DirectX 12: Dx12LineRenderer)
class LineRenderer
{
public:
	virtual ~LineRenderer() = default;

	virtual void BeginFrame(int framebufferW, int framebufferH) = 0;   // viewport + clear to black
	virtual void SetProjection(const glm::mat4& proj) = 0;
	virtual void Draw(const std::vector<glm::vec2>& points, Primitive primitive, const glm::vec3& color) = 0;
};

// GL_POINTS are 1 pixel by default: too small to see and click
constexpr float kPointSize = 7.0f;
