#pragma once
#include <vector>
#include <glm/glm.hpp>

// 2D affine transforms as 3x3 matrices in homogeneous coordinates: (x, y) -> (x, y, 1)
namespace Transform2D
{
	glm::mat3 Translation(glm::vec2 t);
	glm::mat3 Rotation(float radians);
	glm::mat3 Scale(glm::vec2 s);
	glm::mat3 Shear(float shx, float shy);   // x' = x + shx * y,  y' = y + shy * x

	// Applies m around 'pivot' instead of the origin: T(pivot) * m * T(-pivot)
	glm::mat3 AroundPivot(const glm::mat3& m, glm::vec2 pivot);

	glm::vec2 Centroid(const std::vector<glm::vec2>& points);
	void Apply(const glm::mat3& m, std::vector<glm::vec2>& points);
}
