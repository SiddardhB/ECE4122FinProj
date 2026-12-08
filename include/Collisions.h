#pragma once
#include "Shapes.h"
#include <vector>
#include <utility>
#include <cstddef>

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
    static CollisionManifold circleCircle(const Shapes& a, const Shapes& b);
    static CollisionManifold circlePolygon(const Shapes& circle, const Shapes& polygon);
    static CollisionManifold polygonPolygon(const Shapes& a, const Shapes& b);
    static Vec2 angularCross(double omega, const Vec2& r);
public:
    static CollisionManifold detect(const Shapes& a, const Shapes& b);
    static void resolve(Shapes& a, Shapes& b, const CollisionManifold& collision, double friction = -1.0);
    static void correctPenetration(Shapes& a, Shapes& b, const CollisionManifold& collision);
};
