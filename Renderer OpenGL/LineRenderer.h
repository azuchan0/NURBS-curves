#pragma once
#include <vector>
#include <glad/glad.h>
#include <glm/glm.hpp>

class LineRenderer {
public: 
	bool Init();
	void Shutdown();
	void SetProjection(const glm::mat4& proj);
	void Draw(const std::vector<glm::vec2>& points, GLenum mode, const glm::vec3& color);
private:
	GLuint m_program = 0;
	GLuint m_vao = 0;
	GLuint m_vbo = 0;
	GLint m_projLoc = -1;
	GLint m_colorLoc = -1;
};