#pragma once

#include "Shapes.h"
#include "ThreadManager.h"
#include "SpatialGrid.h"
#include <vector>

struct PhysicsStepStats
{
    std::size_t candidatePairs = 0, detectedContacts = 0, resolvedContacts = 0;
};

class PhysicsToolbox
{
private:
    ThreadManager threads;
    SpatialGrid grid;
    PhysicsStepStats stats;
    Vec2 gravity = Vec2(0.0, -9.81);

    Vec2 calculateAcceleration(const Shapes& object) const;

public:
    explicit PhysicsToolbox(std::size_t threadCount = 1) : threads(threadCount) {}
    void setThreadCount(std::size_t count) { threads.setThreadCount(count); }
    std::size_t getThreadCount() const { return threads.threadCount(); }
    const PhysicsStepStats& getStepStats() const { return stats; }

    static constexpr double timeStep = 1.0 / 120.0;

    void setGravity(Vec2 g);

    void updateObject(Shapes& object, double dt) const;

    void step(
        std::vector<Shapes>& objects,
        double dt = timeStep);

    // Original all-pairs solver, retained for reference comparisons.
    void stepBruteForce(std::vector<Shapes>& objects, double dt = timeStep) const;
    
    double kineticEnergy(const Shapes& object) const;

    double potentialEnergy(const Shapes& object) const;

    double totalEnergy(const std::vector<Shapes>& objects) const;

    Vec2 totalMomentum(const std::vector<Shapes>& objects) const;
};