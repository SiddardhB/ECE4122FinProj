#pragma once
#include "vec2.h"
#include <vector>

enum class ShapeType { Circle, Polygon };

class Shapes
{
public:
    ShapeType type = ShapeType::Circle;
    Vec2 position, velocity, acceleration;
    double mass = 1.0;
    double rotation = 0.0, angularVelocity = 0.0, momentOfInertia = 0.0;
    double restitution = 1.0;
    bool sand = false;
    double grainFriction = 0.5;
    double radius = 0.0;
    // Convex polygon vertices, counterclockwise, relative to center of mass.
    std::vector<Vec2> vertices;

    static Shapes createCircle(Vec2 position, double radius, double mass);
    static Shapes createRectangle(Vec2 position, double width, double height, double mass);
    // Input is an ordered convex outline; position is the desired center of mass.
    static Shapes createPolygon(Vec2 position, std::vector<Vec2> vertices, double mass);
    void setMass(double newMass);
    double boundingRadius() const;
    bool containsPoint(Vec2 point) const;
    double inverseMass() const;
    double inverseInertia() const;
    std::vector<Vec2> getWorldVertices() const;
};
