#include "PhysicsToolbox.h"
#include "Collisions.h"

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

void PhysicsToolbox::step(
    std::vector<Shapes>& objects, double dt) const
{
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