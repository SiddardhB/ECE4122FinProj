#pragma once

#include "Shapes.h"
#include <vector>

struct CollisionManifold
{
    bool collided = false;

    Vec2 normal;
    double penetration = 0.0;

    Vec2 contacts[2];
    int contactCount = 0;
};

class Collisions
{
private:

    // Collision detection for different shape combinations
    static CollisionManifold circleCircle(
        const Shapes& a, const Shapes& b);

    static CollisionManifold circlePolygon(
        const Shapes& circle, const Shapes& polygon);

    static CollisionManifold polygonPolygon(
        const Shapes& a, const Shapes& b);

    // Project polygon vertices onto an axis for SAT
    static void projectPolygon(
        const std::vector<Vec2>& vertices,
        const Vec2& axis,
        double& min, double& max);

    // Calculate rotational velocity at a contact point
    static Vec2 angularCross(double omega, const Vec2& r);

public:

    // Determine collision geometry
    static CollisionManifold detect(
        const Shapes& a, const Shapes& b);

    // Calculate and apply collision impulses
    static void resolve(
        Shapes& a, Shapes& b,
        const CollisionManifold& collision);

    // Correct overlapping objects
    static void correctPenetration(
        Shapes& a, Shapes& b,
        const CollisionManifold& collision);
};