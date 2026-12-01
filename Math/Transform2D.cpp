#include "Transform2D.h"
#include <cmath>

// glm::mat3 is column-major: each line below is one COLUMN of the matrix

glm::mat3 Transform2D::Translation(glm::vec2 t)
{
	return glm::mat3(
		1.0f, 0.0f, 0.0f,
		0.0f, 1.0f, 0.0f,
		t.x,  t.y,  1.0f);
}

glm::mat3 Transform2D::Rotation(float radians)
{
	float c = std::cos(radians);
	float s = std::sin(radians);
	return glm::mat3(
		 c,    s,    0.0f,
		-s,    c,    0.0f,
		 0.0f, 0.0f, 1.0f);
}

glm::mat3 Transform2D::Scale(glm::vec2 s)
{
	return glm::mat3(
		s.x,  0.0f, 0.0f,
		0.0f, s.y,  0.0f,
		0.0f, 0.0f, 1.0f);
}

glm::mat3 Transform2D::Shear(float shx, float shy)
{
	return glm::mat3(
		1.0f, shy,  0.0f,
		shx,  1.0f, 0.0f,
		0.0f, 0.0f, 1.0f);
}

glm::mat3 Transform2D::AroundPivot(const glm::mat3& m, glm::vec2 pivot)
{
	// Rightmost matrix is applied first: move pivot to origin, transform, move back
	return Translation(pivot) * m * Translation(-pivot);
}

glm::vec2 Transform2D::Centroid(const std::vector<glm::vec2>& points)
{
	if (points.empty()) return glm::vec2(0.0f);
	glm::vec2 sum(0.0f);
	for (const glm::vec2& p : points) sum += p;
	return sum / (float)points.size();
}

void Transform2D::Apply(const glm::mat3& m, std::vector<glm::vec2>& points)
{
	for (glm::vec2& p : points)
		p = glm::vec2(m * glm::vec3(p, 1.0f));
}
