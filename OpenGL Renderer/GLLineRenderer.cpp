#include "GLLineRenderer.h"
#include <glm/gtc/type_ptr.hpp>
#include <iostream>

//vertex
static const char* kVertexSrc = R"(
#version 330 core
layout(location = 0) in vec2 aPos;
uniform mat4 uProj;
void main() { gl_Position = uProj * vec4(aPos, 0.0, 1.0); }
)";

//fragment 
static const char* kFragmentSrc = R"(
#version 330 core
uniform vec3 uColor;
out vec4 FragColor;
void main() { FragColor = vec4(uColor, 1.0); }
)";

bool GLLineRenderer::Init() {
	GLuint vertexShader = glCreateShader(GL_VERTEX_SHADER);
	glShaderSource(vertexShader, 1, &kVertexSrc, nullptr);
	glCompileShader(vertexShader);
	GLuint fragmentShader = glCreateShader(GL_FRAGMENT_SHADER);
	glShaderSource(fragmentShader, 1, &kFragmentSrc, nullptr);
	glCompileShader(fragmentShader);
	m_program = glCreateProgram();
	glAttachShader(m_program, vertexShader);
	glAttachShader(m_program, fragmentShader);
	glLinkProgram(m_program);
	glDeleteShader(vertexShader);
	glDeleteShader(fragmentShader);
	m_projLoc = glGetUniformLocation(m_program, "uProj");
	m_colorLoc = glGetUniformLocation(m_program, "uColor");
	glGenVertexArrays(1, &m_vao);
	glGenBuffers(1, &m_vbo);
	glPointSize(kPointSize);
	return true;
}

void  GLLineRenderer::Shutdown() {
	if (m_vbo) glDeleteBuffers(1, &m_vbo);
	if (m_vao) glDeleteVertexArrays(1, &m_vao);
	if (m_program) glDeleteProgram(m_program);
	m_vbo = 0;
	m_vao = 0;
	m_program = 0;
}

void GLLineRenderer::BeginFrame(int framebufferW, int framebufferH) {
	glViewport(0, 0, framebufferW, framebufferH);
	glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
	glClear(GL_COLOR_BUFFER_BIT);
}

void GLLineRenderer::SetProjection(const glm::mat4& proj) {
	glUseProgram(m_program);
	glUniformMatrix4fv(m_projLoc, 1, GL_FALSE, glm::value_ptr(proj));
}

static GLenum ToGL(Primitive primitive) {
	switch (primitive) {
	case Primitive::Points:    return GL_POINTS;
	case Primitive::Lines:     return GL_LINES;
	case Primitive::LineStrip: return GL_LINE_STRIP;
	default:                   return GL_LINE_LOOP;
	}
}

void GLLineRenderer::Draw(const std::vector<glm::vec2>& points, Primitive primitive, const glm::vec3& color) {
	if (points.empty()) return;
	glUseProgram(m_program);
	glUniform3fv(m_colorLoc, 1, glm::value_ptr(color));
	glBindVertexArray(m_vao);
	glBindBuffer(GL_ARRAY_BUFFER, m_vbo);
	glBufferData(GL_ARRAY_BUFFER, points.size() * sizeof(glm::vec2), points.data(), GL_DYNAMIC_DRAW);
	glEnableVertexAttribArray(0);
	glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, sizeof(glm::vec2), (void*)0);
	glDrawArrays(ToGL(primitive), 0, static_cast<GLsizei>(points.size()));
}



