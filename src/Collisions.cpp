#include "Collisions.h"
#include <algorithm>
#include <cmath>
#include <limits>

namespace
{
    Vec2 outward(const Vec2& edge) { return Vec2(edge.y,-edge.x).normalized(); }

    // Largest face separation. A positive value indicates a separating axis.
    double faceSeparation(const std::vector<Vec2>& a, const std::vector<Vec2>& b, size_t& face)
    {
        double best = -std::numeric_limits<double>::infinity();
        for (size_t i = 0; i < a.size(); ++i)
        {
            Vec2 n = outward(a[(i+1)%a.size()] - a[i]);
            double separation = std::numeric_limits<double>::infinity();
            for (const Vec2& v : b) separation = std::min(separation, (v-a[i]).dot(n));
            if (separation > best) { best = separation; face = i; }
        }
        return best;
    }

    // Clip a segment to the half-plane dot(n,p) <= offset.
    std::vector<Vec2> clip(const std::vector<Vec2>& points, Vec2 n, double offset)
    {
        std::vector<Vec2> result;
        if (points.empty()) return result;
        if (points.size() == 1)
        {
            if (points[0].dot(n) <= offset) result.push_back(points[0]);
            return result;
        }
        double d0 = points[0].dot(n)-offset, d1 = points[1].dot(n)-offset;
        if (d0 <= 0) result.push_back(points[0]);
        if ((d0 < 0 && d1 > 0) || (d0 > 0 && d1 < 0))
            result.push_back(points[0]+(points[1]-points[0])*(d0/(d0-d1)));
        if (d1 <= 0) result.push_back(points[1]);
        return result;
    }
}

CollisionManifold Collisions::circleCircle(const Shapes& a, const Shapes& b)
{
    CollisionManifold result;
    Vec2 delta = b.position-a.position;
    double radiusSum = a.radius+b.radius;
    double distanceSquared = delta.lengthSquared();
    if (distanceSquared > radiusSum*radiusSum) return result;
    double distance = std::sqrt(distanceSquared);
    result.collided = true;
    result.penetration = radiusSum-distance;
    result.normal = distance > 1e-10 ? delta/distance : Vec2(1,0);
    result.contacts[0] = a.position+result.normal*(a.radius-result.penetration/2);
    result.contactCount = 1;
    return result;
}

CollisionManifold Collisions::circlePolygon(const Shapes& circle, const Shapes& polygon)
{
    CollisionManifold result;
    auto vertices = polygon.getWorldVertices();
    bool inside = true;
    double best = std::numeric_limits<double>::infinity();
    Vec2 closest, faceNormal;
    for (size_t i = 0; i < vertices.size(); ++i)
    {
        Vec2 a = vertices[i], edge = vertices[(i+1)%vertices.size()]-a;
        Vec2 n = outward(edge);
        if ((circle.position-a).dot(n) > 0) inside = false;
        double t = std::clamp((circle.position-a).dot(edge)/edge.lengthSquared(),0.0,1.0);
        Vec2 p = a+edge*t;
        double distance2 = (p-circle.position).lengthSquared();
        if (distance2 < best) { best = distance2; closest = p; faceNormal = n; }
    }
    if (!inside && best > circle.radius*circle.radius) return result;
    double distance = std::sqrt(best);
    Vec2 towardBoundary = distance > 1e-10 ? (closest-circle.position)/distance : faceNormal;
    result.collided = true;
    // A is the circle: correction moves A opposite the normal.
    result.normal = inside ? towardBoundary*(-1) : towardBoundary;
    if (distance <= 1e-10) result.normal = faceNormal*(-1);
    result.penetration = inside ? circle.radius+distance : circle.radius-distance;
    result.contacts[0] = closest;
    result.contactCount = 1;
    return result;
}

CollisionManifold Collisions::polygonPolygon(const Shapes& a, const Shapes& b)
{
    CollisionManifold result;
    auto va = a.getWorldVertices(), vb = b.getWorldVertices();
    size_t faceA = 0, faceB = 0;
    double sepA = faceSeparation(va,vb,faceA);
    if (sepA > 0) return result;
    double sepB = faceSeparation(vb,va,faceB);
    if (sepB > 0) return result;

    bool flip = sepB > sepA;
    const auto& ref = flip ? vb : va;
    const auto& inc = flip ? va : vb;
    size_t face = flip ? faceB : faceA;
    Vec2 p0 = ref[face], p1 = ref[(face+1)%ref.size()];
    Vec2 tangent = (p1-p0).normalized();
    Vec2 n = outward(p1-p0);
    size_t incidentFace = 0;
    double minDot = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < inc.size(); ++i)
    {
        double dot = outward(inc[(i+1)%inc.size()]-inc[i]).dot(n);
        if (dot < minDot) { minDot = dot; incidentFace = i; }
    }
    std::vector<Vec2> points = {inc[incidentFace], inc[(incidentFace+1)%inc.size()]};
    points = clip(points,tangent*(-1),-tangent.dot(p0));
    points = clip(points,tangent,tangent.dot(p1));
    result.collided = true;
    result.normal = flip ? n*(-1) : n;
    result.penetration = -std::max(sepA,sepB);
    for (const Vec2& p : points)
    {
        double separation = (p-p0).dot(n);
        if (separation <= 1e-9 && result.contactCount < 2)
            result.contacts[result.contactCount++] = p-n*(separation*0.5);
    }
    // Rare numerical/degenerate clipping fallback: use incident support point.
    if (result.contactCount == 0)
    {
        const Vec2* support = &inc[0];
        for (const Vec2& p : inc) if (p.dot(n) < support->dot(n)) support = &p;
        result.contacts[0] = *support;
        result.contactCount = 1;
    }
    return result;
}

CollisionManifold Collisions::detect(const Shapes& a, const Shapes& b)
{
    if (a.type == ShapeType::Circle && b.type == ShapeType::Circle) return circleCircle(a,b);
    if (a.type == ShapeType::Circle) return circlePolygon(a,b);
    if (b.type == ShapeType::Circle)
    {
        CollisionManifold result = circlePolygon(b,a);
        result.normal = result.normal*(-1);
        return result;
    }
    return polygonPolygon(a,b);
}

Vec2 Collisions::angularCross(double omega, const Vec2& r) { return Vec2(-omega*r.y,omega*r.x); }

void Collisions::resolve(Shapes& a, Shapes& b, const CollisionManifold& collision, double friction)
{
    if (!collision.collided || collision.contactCount < 1 || collision.contactCount > 2) return;
    double ma = a.inverseMass(), mb = b.inverseMass();
    double ia = a.inverseInertia(), ib = b.inverseInertia();
    if (ma+mb == 0) return;
    Vec2 n = collision.normal;
    Vec2 ra[2], rb[2];
    double ca[2] = {}, cb[2] = {}, rhs[2] = {}, j[2] = {};
    double K[2][2] = {};
    double e = std::clamp(std::min(a.restitution,b.restitution),0.0,1.0);
    int count = collision.contactCount;
    for (int i = 0; i < count; ++i)
    {
        ra[i] = collision.contacts[i]-a.position;
        rb[i] = collision.contacts[i]-b.position;
        ca[i] = ra[i].cross(n);
        cb[i] = rb[i].cross(n);
        Vec2 va = ma > 0 ? a.velocity+angularCross(a.angularVelocity,ra[i]) : Vec2();
        Vec2 vb = mb > 0 ? b.velocity+angularCross(b.angularVelocity,rb[i]) : Vec2();
        double vn = (vb-va).dot(n);
        // Target separating speed from restitution, based on pre-impact velocity.
        rhs[i] = -vn-e*std::min(vn,0.0);
    }
    for (int i = 0; i < count; ++i)
        for (int k = 0; k < count; ++k)
            K[i][k] = ma+mb+ia*ca[i]*ca[k]+ib*cb[i]*cb[k];

    if (count == 1) j[0] = std::max(0.0,rhs[0]/K[0][0]);
    else
    {
        // Two-contact complementarity solve: try both active, then each alone.
        double det = K[0][0]*K[1][1]-K[0][1]*K[1][0];
        bool solved = false;
        if (det > 1e-12*K[0][0]*K[1][1])
        {
            double j0 = (rhs[0]*K[1][1]-rhs[1]*K[0][1])/det;
            double j1 = (K[0][0]*rhs[1]-K[1][0]*rhs[0])/det;
            if (j0 >= 0 && j1 >= 0) { j[0]=j0; j[1]=j1; solved=true; }
        }
        if (!solved)
        {
            for (int i = 0; i < 2; ++i)
            {
                int k = 1-i;
                double ji = rhs[i]/K[i][i];
                if (ji >= 0 && K[k][i]*ji >= rhs[k]-1e-10)
                { j[i]=ji; solved=true; break; }
            }
        }
        if (!solved && (rhs[0]>0 || rhs[1]>0))
        {
            // Near-singular duplicate contacts: use a single representative constraint.
            int i = rhs[1]>rhs[0] ? 1 : 0;
            j[i] = std::max(0.0,rhs[i]/K[i][i]);
        }
    }
    for (int i = 0; i < count; ++i)
    {
        Vec2 impulse = n*j[i];
        a.velocity = a.velocity-impulse*ma;
        b.velocity += impulse*mb;
        a.angularVelocity -= ca[i]*j[i]*ia;
        b.angularVelocity += cb[i]*j[i]*ib;
    }
    // Negative override selects grain friction; ordinary body pairs stay frictionless.
    double mu = friction >= 0.0 ? friction :
        (a.sand && b.sand ? std::min(a.grainFriction,b.grainFriction) :
         a.sand ? a.grainFriction : b.sand ? b.grainFriction : 0.0);
    if (mu <= 0.0) return;
    Vec2 t(-n.y,n.x);
    // Sequential tangential constraints, bounded by each normal impulse.
    for (int i = 0; i < count; ++i)
    {
        if (j[i] <= 0.0) continue;
        Vec2 va = ma > 0 ? a.velocity+angularCross(a.angularVelocity,ra[i]) : Vec2();
        Vec2 vb = mb > 0 ? b.velocity+angularCross(b.angularVelocity,rb[i]) : Vec2();
        double ta = ra[i].cross(t), tb = rb[i].cross(t);
        double k = ma+mb+ia*ta*ta+ib*tb*tb;
        double jt = std::clamp(-(vb-va).dot(t)/k,-mu*j[i],mu*j[i]);
        Vec2 impulse = t*jt;
        a.velocity = a.velocity-impulse*ma;
        b.velocity += impulse*mb;
        a.angularVelocity -= ta*jt*ia;
        b.angularVelocity += tb*jt*ib;
    }
}

void Collisions::correctPenetration(Shapes& a, Shapes& b, const CollisionManifold& collision)
{
    if (!collision.collided) return;
    double ma = a.inverseMass(), mb = b.inverseMass();
    if (ma+mb == 0) return;
    Vec2 correction = collision.normal*(0.8*std::max(collision.penetration-0.001,0.0)/(ma+mb));
    a.position = a.position-correction*ma;
    b.position += correction*mb;
}

