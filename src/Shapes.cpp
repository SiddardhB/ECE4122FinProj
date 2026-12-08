#include "Shapes.h"
#include <algorithm>
#include <stdexcept>
#include <utility>

Shapes Shapes::createCircle(Vec2 position, double radius, double mass)
{
    if (!std::isfinite(radius) || radius <= 0.0)
        throw std::invalid_argument("Invalid circle radius");
    Shapes shape;
    shape.type = ShapeType::Circle;
    shape.position = position;
    shape.radius = radius;
    shape.setMass(mass);
    return shape;
}

Shapes Shapes::createRectangle(Vec2 position, double width, double height, double mass)
{
    if (!std::isfinite(width) || !std::isfinite(height) || width <= 0 || height <= 0)
        throw std::invalid_argument("Invalid rectangle dimensions");
    return createPolygon(position, {{-width/2,-height/2}, {width/2,-height/2},
                                    {width/2,height/2}, {-width/2,height/2}}, mass);
}

Shapes Shapes::createPolygon(Vec2 position, std::vector<Vec2> vertices, double mass)
{
    if (vertices.size() < 3) throw std::invalid_argument("Polygon needs at least three vertices");
    double area2 = 0.0;
    for (size_t i = 0; i < vertices.size(); ++i)
    {
        if (!std::isfinite(vertices[i].x) || !std::isfinite(vertices[i].y))
            throw std::invalid_argument("Invalid polygon vertex");
        area2 += vertices[i].cross(vertices[(i+1)%vertices.size()]);
    }
    if (!std::isfinite(area2) || std::abs(area2) < 1e-12)
        throw std::invalid_argument("Degenerate polygon");
    if (area2 < 0) std::reverse(vertices.begin(), vertices.end());
    // Require all other vertices to be strictly left of each directed edge.
    for (size_t i = 0; i < vertices.size(); ++i)
    {
        size_t j = (i+1)%vertices.size();
        Vec2 edge = vertices[j] - vertices[i];
        for (size_t k = 0; k < vertices.size(); ++k)
            if (k != i && k != j && edge.cross(vertices[k]-vertices[i]) <= 1e-12)
                throw std::invalid_argument("Polygon must be strictly convex and ordered");
    }
    Vec2 centroid;
    area2 = 0;
    for (size_t i = 0; i < vertices.size(); ++i)
    {
        const Vec2& a = vertices[i];
        const Vec2& b = vertices[(i+1)%vertices.size()];
        double cross = a.cross(b);
        area2 += cross;
        centroid += (a+b)*cross;
    }
    centroid = centroid / (3*area2);
    for (Vec2& v : vertices) v = v - centroid;
    Shapes shape;
    shape.type = ShapeType::Polygon;
    shape.position = position;
    shape.vertices = std::move(vertices);
    shape.setMass(mass);
    return shape;
}

void Shapes::setMass(double newMass)
{
    if (!std::isfinite(newMass) || newMass < 0) throw std::invalid_argument("Invalid mass");
    mass = newMass;
    if (type == ShapeType::Circle)
        momentOfInertia = 0.5 * mass * radius * radius;
    else
    {
        double area2 = 0, numerator = 0;
        for (size_t i = 0; i < vertices.size(); ++i)
        {
            const Vec2& a = vertices[i];
            const Vec2& b = vertices[(i+1)%vertices.size()];
            double cross = a.cross(b);
            area2 += cross;
            numerator += cross * (a.dot(a) + a.dot(b) + b.dot(b));
        }
        momentOfInertia = mass * numerator / (6*area2);
    }
    if (mass == 0) { velocity = Vec2(); angularVelocity = 0; acceleration = Vec2(); }
}

double Shapes::inverseMass() const { return mass > 0 ? 1/mass : 0; }
double Shapes::inverseInertia() const { return mass > 0 && momentOfInertia > 0 ? 1/momentOfInertia : 0; }

std::vector<Vec2> Shapes::getWorldVertices() const
{
    std::vector<Vec2> result;
    result.reserve(vertices.size());
    double c = std::cos(rotation), s = std::sin(rotation);
    for (const Vec2& v : vertices)
        result.push_back(Vec2(c*v.x-s*v.y, s*v.x+c*v.y)+position);
    return result;
}

// Radius of the smallest center-based enclosing circle; rotation invariant.
double Shapes::boundingRadius() const
{
    if (type == ShapeType::Circle) return radius;
    double squared = 0.0;
    for (const Vec2& v : vertices) squared = std::max(squared, v.lengthSquared());
    return std::sqrt(squared);
}

bool Shapes::containsPoint(Vec2 point) const
{
    if (type == ShapeType::Circle)
        return (point-position).lengthSquared() <= radius*radius;
    auto world = getWorldVertices();
    for (std::size_t i = 0; i < world.size(); ++i)
        if ((world[(i+1)%world.size()]-world[i]).cross(point-world[i]) < -1e-10)
            return false;
    return world.size() >= 3;
}
