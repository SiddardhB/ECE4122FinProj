#pragma once

#include "Shapes.h"
#include <vector>

class PhysicsToolbox
{
private:
    Vec2 gravity = Vec2(0.0, -9.81);

    Vec2 calculateAcceleration(const Shapes& object) const;

public:
    static constexpr double timeStep = 1.0 / 120.0;

    void setGravity(Vec2 g);

    void updateObject(Shapes& object, double dt) const;

    void step(
        std::vector<Shapes>& objects,
        double dt = timeStep) const;
    
    double kineticEnergy(const Shapes& object) const;

    double potentialEnergy(const Shapes& object) const;

    double totalEnergy(const std::vector<Shapes>& objects) const;

    Vec2 totalMomentum(const std::vector<Shapes>& objects) const;
};