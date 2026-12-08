#pragma once
#include "Shapes.h"
#include <cstddef>
#include <vector>

namespace SandboxScene
{
constexpr double halfWidth = 16.0, halfHeight = 9.0;
constexpr std::size_t maxBodies = 50000;

bool fits(const Shapes& body);
bool canPlace(const Shapes& body, const std::vector<Shapes>& objects,
              std::size_t ignore = static_cast<std::size_t>(-1));
// Returns objects.size() if no body contains the point.
std::size_t pick(const std::vector<Shapes>& objects, Vec2 point);
void applyWalls(Shapes& body, double floorFriction = 0.0);
std::size_t spawnSand(std::vector<Shapes>& objects, Vec2 center,
                      std::size_t count, double radius, double friction);
// Replace the scene with evenly spaced circles for rendering/load tests.
void populateStressScene(std::vector<Shapes>& objects, std::size_t count);
}
