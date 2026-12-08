#include "SandboxScene.h"
#include "Collisions.h"
#include <algorithm>
#include <cmath>
#include <limits>

namespace SandboxScene
{
bool fits(const Shapes& body)
{
    if (body.type == ShapeType::Circle)
        return std::abs(body.position.x)+body.radius <= halfWidth &&
               std::abs(body.position.y)+body.radius <= halfHeight;
    for (const Vec2& v : body.getWorldVertices())
        if (std::abs(v.x)>halfWidth || std::abs(v.y)>halfHeight) return false;
    return true;
}

bool canPlace(const Shapes& body, const std::vector<Shapes>& objects, std::size_t ignore)
{
    if (!fits(body)) return false;
    const double radius = body.boundingRadius();
    for (std::size_t i = 0; i < objects.size(); ++i)
    {
        if (i == ignore) continue;
        const Shapes& other = objects[i];
        double reach = radius + other.boundingRadius();
        if ((body.position-other.position).lengthSquared() > reach*reach) continue;
        auto m = Collisions::detect(body, other);
        if (m.collided && m.penetration > 1e-9) return false;
    }
    return true;
}

std::size_t pick(const std::vector<Shapes>& objects, Vec2 point)
{
    // Last drawn body is visually on top.
    for (std::size_t i = objects.size(); i > 0; --i)
        if (objects[i-1].containsPoint(point)) return i-1;
    return objects.size();
}

void applyWalls(Shapes& body, double floorFriction)
{
    if (body.mass == 0.0) return;
    const Vec2 normals[] = {{1,0},{-1,0},{0,1},{0,-1}};
    const double limits[] = {halfWidth,halfWidth,halfHeight,halfHeight};
    // Treat each boundary as an infinite immovable plane. This avoids placing
    // giant wall rectangles into the spatial grid or counting them as bodies.
    Shapes wall = Shapes::createCircle({}, 1.0, 0.0);
    const double reach = body.boundingRadius();
    for (int i = 0; i < 4; ++i)
    {
        Vec2 n = normals[i];
        if (body.position.dot(n)+reach < limits[i]) continue;
        CollisionManifold m;
        m.normal = n;
        if (body.type == ShapeType::Circle)
        {
            double depth = body.position.dot(n)+body.radius-limits[i];
            if (depth < 0) continue;
            m.penetration = depth;
            m.contacts[0] = body.position+n*(body.radius-depth/2);
            m.contactCount = 1;
        }
        else
        {
            auto vertices = body.getWorldVertices();
            double farthest = -std::numeric_limits<double>::infinity();
            for (const Vec2& v : vertices) farthest = std::max(farthest,v.dot(n));
            if (farthest < limits[i]) continue;
            m.penetration = farthest-limits[i];
            // A flat face has two extreme vertices; a tilted polygon has one.
            for (const Vec2& v : vertices)
                if (farthest-v.dot(n) <= 1e-9 && m.contactCount < 2)
                    m.contacts[m.contactCount++] = v-n*((v.dot(n)-limits[i])*0.5);
        }
        m.collided = true;
        Collisions::resolve(body,wall,m,i == 3 ? std::max(0.0,floorFriction) : 0.0);
        // Exact geometric projection along the wall normal, no velocity change.
        body.position = body.position-n*m.penetration;
    }
}

std::size_t spawnSand(std::vector<Shapes>& objects, Vec2 center,
                      std::size_t count, double radius, double friction)
{
    if (!std::isfinite(radius) || radius <= 0 || !std::isfinite(friction)) return 0;
    count = std::min({count, std::size_t(1000), maxBodies-std::min(maxBodies,objects.size())});
    if (!count) return 0;
    const std::size_t cols = static_cast<std::size_t>(std::ceil(std::sqrt(count)));
    const std::size_t rows = (count+cols-1)/cols;
    const double spacing = 2.15*radius;
    std::size_t added = 0;
    for (std::size_t i=0; i<count; ++i)
    {
        Vec2 p = center + Vec2((double(i%cols)-0.5*(cols-1))*spacing,
                              (double(i/cols)-0.5*(rows-1))*spacing);
        // Uniform 2D areal density, with mass proportional to grain area.
        Shapes grain = Shapes::createCircle(p,radius,20.0*3.141592653589793*radius*radius);
        grain.sand = true;
        grain.grainFriction = std::clamp(friction,0.0,2.0);
        grain.restitution = 0.05;
        if (canPlace(grain,objects)) { objects.push_back(grain); ++added; }
    }
    return added;
}

void populateStressScene(std::vector<Shapes>& objects, std::size_t count)
{
    count = std::min(count,maxBodies);
    objects.clear();
    if (!count) return;
    objects.reserve(count);
    std::size_t cols = static_cast<std::size_t>(std::ceil(std::sqrt(count*halfWidth/halfHeight)));
    std::size_t rows = (count+cols-1)/cols;
    double dx = 2*halfWidth/cols, dy = 2*halfHeight/rows;
    double radius = 0.35*std::min(dx,dy);
    for (std::size_t i=0; i<count; ++i)
        objects.push_back(Shapes::createCircle({-halfWidth+(i%cols+0.5)*dx,
                                               -halfHeight+(i/cols+0.5)*dy},radius,1.0));
}
}
