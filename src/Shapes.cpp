#include "Shapes.h"
#include <cmath>
#include <stdexcept>

Shapes Shapes::createCircle(
    Vec2 position, double radius, double mass)
{
    if (radius <= 0.0 || mass < 0.0)
        throw std::invalid_argument("Invalid circle");

    Shapes shape;

    shape.type = ShapeType::Circle;
    shape.position = position;
    shape.radius = radius;
    shape.mass = mass;

    shape.momentOfInertia = 0.5 * mass * radius * radius;

    return shape;
}

Shapes Shapes::createRectangle(
    Vec2 position, double width,
    double height, double mass)
{
    if (width <= 0.0 || height <= 0.0 || mass < 0.0)
        throw std::invalid_argument("Invalid rectangle");

    Shapes shape;

    shape.type = ShapeType::Polygon;
    shape.position = position;
    shape.mass = mass;

    shape.vertices = {
        Vec2(-width / 2, -height / 2),
        Vec2( width / 2, -height / 2),
        Vec2( width / 2,  height / 2),
        Vec2(-width / 2,  height / 2)
    };

    shape.momentOfInertia =
        mass * (width * width + height * height) / 12.0;

    return shape;
}

double Shapes::inverseMass() const
{
    if (mass == 0.0)
        return 0.0;

    return 1.0 / mass;
}

double Shapes::inverseInertia() const
{
    if (momentOfInertia == 0.0)
        return 0.0;

    return 1.0 / momentOfInertia;
}

std::vector<Vec2> Shapes::getWorldVertices() const
{
    std::vector<Vec2> worldVertices;

    double c = std::cos(rotation);
    double s = std::sin(rotation);

    for (const Vec2& v : vertices)
    {
        Vec2 rotated(
            c * v.x - s * v.y,
            s * v.x + c * v.y
        );

        worldVertices.push_back(rotated + position);
    }

    return worldVertices;
}