#pragma once
#include <glad/glad.h>
#include "LineRenderer.h"

class GLLineRenderer : public LineRenderer
{
public:
	bool Init();
	void Shutdown();

	void BeginFrame(int framebufferW, int framebufferH) override;
	void SetProjection(const glm::mat4& proj) override;
	void Draw(const std::vector<glm::vec2>& points, Primitive primitive, const glm::vec3& color) override;

private:
	GLuint m_program = 0;
	GLuint m_vao = 0;
	GLuint m_vbo = 0;
	GLint m_projLoc = -1;
	GLint m_colorLoc = -1;
};
