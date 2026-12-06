#include "Collisions.h"

#include <cmath>
#include <algorithm>
#include <stdexcept>

CollisionManifold Collisions::circleCircle(
    const Shapes& a, const Shapes& b)
{
    CollisionManifold result;

    Vec2 delta = b.position - a.position;

    double radiusSum = a.radius + b.radius;
    double distanceSquared = delta.lengthSquared();

    if (distanceSquared > radiusSum * radiusSum)
        return result;

    double distance = std::sqrt(distanceSquared);

    result.collided = true;
    result.penetration = radiusSum - distance;

    if (distance > 1e-10)
        result.normal = delta / distance;
    else
        result.normal = Vec2(1.0, 0.0);

    result.contacts[0] = a.position
        + result.normal *
        (a.radius - result.penetration / 2.0);

    result.contactCount = 1;

    return result;
}

CollisionManifold Collisions::detect(
    const Shapes& a, const Shapes& b)
{
    if (a.type == ShapeType::Circle &&
        b.type == ShapeType::Circle)
    {
        return circleCircle(a, b);
    }

    throw std::logic_error(
        "Polygon collision detection not implemented");
}

Vec2 Collisions::angularCross(
    double omega, const Vec2& r)
{
    return Vec2(-omega * r.y, omega * r.x);
}

void Collisions::resolve(
    Shapes& a, Shapes& b,
    const CollisionManifold& collision)
{
    if (!collision.collided || collision.contactCount == 0)
        return;

    if (collision.contactCount != 1)
        throw std::logic_error(
            "Multiple contact points not implemented");

    Vec2 n = collision.normal;

    // Displacement from center of mass to contact
    Vec2 rA = collision.contacts[0] - a.position;
    Vec2 rB = collision.contacts[0] - b.position;

    // Velocity at each contact point
    Vec2 vA = a.velocity + angularCross(a.angularVelocity, rA);
    Vec2 vB = b.velocity + angularCross(b.angularVelocity, rB);

    Vec2 relativeVelocity = vB - vA;

    double normalVelocity = relativeVelocity.dot(n);

    // Do not apply an impulse if objects are separating
    if (normalVelocity >= 0.0)
        return;

    double invMassA = a.inverseMass();
    double invMassB = b.inverseMass();

    double invIA = a.inverseInertia();
    double invIB = b.inverseInertia();

    double crossA = rA.cross(n);
    double crossB = rB.cross(n);

    double denominator = invMassA + invMassB
        + crossA * crossA * invIA
        + crossB * crossB * invIB;

    if (denominator <= 0.0)
        return;

    // Coefficient of restitution
    double e = std::clamp(
        std::min(a.restitution, b.restitution), 0.0, 1.0);

    // Calculate collision impulse
    double j = -(1.0 + e) * normalVelocity / denominator;

    Vec2 impulse = n * j;

    // Update linear velocities
    a.velocity = a.velocity - impulse * invMassA;
    b.velocity += impulse * invMassB;

    // Update angular velocities
    a.angularVelocity -= rA.cross(impulse) * invIA;
    b.angularVelocity += rB.cross(impulse) * invIB;
}

void Collisions::correctPenetration(
    Shapes& a, Shapes& b,
    const CollisionManifold& collision)
{
    if (!collision.collided)
        return;

    double invMassA = a.inverseMass();
    double invMassB = b.inverseMass();

    double invMassSum = invMassA + invMassB;

    if (invMassSum == 0.0)
        return;

    const double correctionPercent = 0.8;
    const double penetrationTolerance = 0.001;

    double depth = std::max(
        collision.penetration - penetrationTolerance, 0.0);

    Vec2 correction = collision.normal *
        (correctionPercent * depth / invMassSum);

    a.position = a.position - correction * invMassA;
    b.position += correction * invMassB;
}

