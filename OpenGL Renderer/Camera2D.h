#pragma once
#include <algorithm>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>

// 2D view: screen = world * zoom + pan  (curves live in world space, the mouse in screen space)
struct Camera2D
{
	glm::vec2 pan  = glm::vec2(0.0f);
	float     zoom = 1.0f;

	glm::vec2 ScreenToWorld(glm::vec2 s) const { return (s - pan) / zoom; }
	glm::vec2 WorldToScreen(glm::vec2 w) const { return w * zoom + pan; }

	// Zooms while keeping the world point under 'screenPos' fixed (like Google Maps)
	void ZoomAt(glm::vec2 screenPos, float factor)
	{
		glm::vec2 anchor = ScreenToWorld(screenPos);
		zoom = std::clamp(zoom * factor, 0.05f, 50.0f);
		pan  = screenPos - anchor * zoom;
	}

	glm::mat4 ViewMatrix() const
	{
		glm::mat4 v = glm::translate(glm::mat4(1.0f), glm::vec3(pan, 0.0f));
		return glm::scale(v, glm::vec3(zoom, zoom, 1.0f));
	}
};
