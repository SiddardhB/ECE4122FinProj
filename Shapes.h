#pragma once

#include "Vec2.h"
#include <vector>

enum class ShapeType
{
    Circle,
    Polygon
};

class Shapes
{
public:
    ShapeType type;

    Vec2 position;
    Vec2 velocity;
    Vec2 acceleration;

    double mass = 1.0;

    double rotation = 0.0;
    double angularVelocity = 0.0;
    double momentOfInertia = 0.0;

    double restitution = 1.0;

    // Circle geometry
    double radius = 0.0;

    // Polygon geometry relative to center of mass
    std::vector<Vec2> vertices;

    static Shapes createCircle(
        Vec2 position, double radius, double mass);

    static Shapes createRectangle(
        Vec2 position, double width,
        double height, double mass);

    double inverseMass() const;
    double inverseInertia() const;

    std::vector<Vec2> getWorldVertices() const;
};