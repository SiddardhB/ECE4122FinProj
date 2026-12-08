#include "PhysicsToolbox.h"
#include "Collisions.h"
#include <algorithm>
#include <utility>
#include <stdexcept>

void PhysicsToolbox::setGravity(Vec2 g)
{
    gravity = g;
}

Vec2 PhysicsToolbox::calculateAcceleration(
    const Shapes& object) const
{
    if (object.mass == 0.0)
        return Vec2(0.0, 0.0);

    return gravity;
}

void PhysicsToolbox::updateObject(
    Shapes& object, double dt) const
{
    if (object.mass == 0.0)
        return;

    // Velocity Verlet integration
    Vec2 oldAcceleration = calculateAcceleration(object);

    object.position += object.velocity * dt
        + oldAcceleration * (0.5 * dt * dt);

    Vec2 newAcceleration = calculateAcceleration(object);

    object.velocity +=
        (oldAcceleration + newAcceleration) * (0.5 * dt);

    object.acceleration = newAcceleration;

    // Rotational motion
    object.rotation += object.angularVelocity * dt;
}

void PhysicsToolbox::step(std::vector<Shapes>& objects, double dt)
{
    if (!std::isfinite(dt) || dt <= 0.0) throw std::invalid_argument("Invalid time step");
    stats = {};
    if (objects.empty()) return;
    // Small scenes avoid waking workers for work that is cheaper to do inline.
    const bool parallel = objects.size() >= 128 && threads.threadCount() > 1;
    auto run = [&](const ThreadManager::Task& task) {
        if (parallel) threads.parallelFor(objects.size(), task);
        else task(0, 0, objects.size());
    };

    // Each worker owns a disjoint range of bodies. No shared writes.
    run([&](std::size_t, std::size_t begin, std::size_t end) {
        for (auto i = begin; i < end; ++i) updateObject(objects[i], dt);
    });

    // Barrier above: positions are stable during grid construction and queries.
    grid.build(objects);
    using Pair = std::pair<std::size_t, std::size_t>;
    struct LocalResult { std::vector<Pair> contacts; std::size_t candidates = 0; };
    std::vector<LocalResult> local(parallel ? threads.threadCount() : 1);
    run([&](std::size_t worker, std::size_t begin, std::size_t end) {
        auto& out = local[worker];
        for (auto i = begin; i < end; ++i)
            grid.visit(i, [&](std::size_t j) {
                const auto& a = objects[i];
                const auto& b = objects[j];
                if (a.mass == 0.0 && b.mass == 0.0) return;
                ++out.candidates;
                if (Collisions::detect(a, b).collided) out.contacts.emplace_back(i, j);
            });
        // A consistent pair order makes results independent of worker count.
        std::sort(out.contacts.begin(), out.contacts.end());
    });

    // Workers have finished reading the bodies. Sequential impulse resolution
    // avoids races between contacts sharing a body. Re-detect each contact
    // because an earlier positional correction may change its geometry.
    for (const auto& out : local)
    {
        stats.candidatePairs += out.candidates;
        stats.detectedContacts += out.contacts.size();
        for (const auto& pair : out.contacts)
        {
            auto& a = objects[pair.first];
            auto& b = objects[pair.second];
            const auto collision = Collisions::detect(a, b);
            if (!collision.collided) continue;
            Collisions::resolve(a, b, collision);
            Collisions::correctPenetration(a, b, collision);
            ++stats.resolvedContacts;
        }
    }
}

void PhysicsToolbox::stepBruteForce(
    std::vector<Shapes>& objects, double dt) const
{
    if (!std::isfinite(dt) || dt <= 0.0) throw std::invalid_argument("Invalid time step");
    // Velocity Verlet integration
    for (Shapes& object : objects)
    {
        updateObject(object, dt);
    }

    // Check every unique pair of objects
    for (size_t i = 0; i < objects.size(); i++)
    {
        for (size_t j = i + 1; j < objects.size(); j++)
        {
            Shapes& a = objects[i];
            Shapes& b = objects[j];

            if (a.mass == 0.0 && b.mass == 0.0)
                continue;

            CollisionManifold collision =
                Collisions::detect(a, b);

            if (collision.collided)
            {
                Collisions::resolve(a, b, collision);

                Collisions::correctPenetration(a, b, collision);
            }
        }
    }
}

double PhysicsToolbox::kineticEnergy(
    const Shapes& object) const
{
    double translational =
        0.5 * object.mass * object.velocity.lengthSquared();

    double rotational =
        0.5 * object.momentOfInertia
        * object.angularVelocity * object.angularVelocity;

    return translational + rotational;
}

double PhysicsToolbox::potentialEnergy(
    const Shapes& object) const
{
    return -object.mass * gravity.dot(object.position);
}

double PhysicsToolbox::totalEnergy(
    const std::vector<Shapes>& objects) const
{
    double energy = 0.0;

    for (const Shapes& object : objects)
    {
        energy += kineticEnergy(object)
            + potentialEnergy(object);
    }

    return energy;
}

Vec2 PhysicsToolbox::totalMomentum(
    const std::vector<Shapes>& objects) const
{
    Vec2 momentum;

    for (const Shapes& object : objects)
    {
        momentum += object.velocity * object.mass;
    }

    return momentum;
}