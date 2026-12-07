#include "Camera2D.h"
#include "PhysicsToolbox.h"
#include <cmath>
#include <iostream>
#include <stdexcept>

void near(double actual, double expected)
{
    if (std::abs(actual - expected) > 1e-8)
        throw std::runtime_error("Unexpected value");
}

int main()
{
    Camera2D camera;
    camera.setViewport(1280, 720);
    near(camera.screenToWorld(640, 360).x, 0);
    near(camera.screenToWorld(640, 360).y, 0);
    near(camera.screenToWorld(640, 0).y, 11);
    Vec2 point = camera.screenToWorld(300, 240);
    camera.zoomAt(2, 300, 240);
    near(camera.screenToWorld(300, 240).x, point.x);
    near(camera.screenToWorld(300, 240).y, point.y);
    point = camera.screenToWorld(300, 240);
    camera.panPixels(40, 20);
    near(camera.screenToWorld(340, 260).x, point.x);
    near(camera.screenToWorld(340, 260).y, point.y);
    camera.reset();
    near(camera.getZoom(), 1);
    near(camera.getCenter().x, 0);
    near(camera.getCenter().y, 0);

    PhysicsToolbox physics;
    std::vector<Shapes> bodies{Shapes::createCircle(Vec2(0, 0), 0.5, 1)};
    bodies[0].velocity = Vec2(3, 4);
    for (int i = 0; i < 120; ++i) physics.step(bodies);
    near(bodies[0].position.x, 3);
    near(bodies[0].position.y, 4 - 4.905);
    near(bodies[0].velocity.y, 4 - 9.81);

    physics.setGravity(Vec2());
    bodies = {Shapes::createCircle(Vec2(-0.5, 0), 0.5, 1),
              Shapes::createCircle(Vec2(0.5, 0), 0.5, 1)};
    bodies[0].velocity.x = 1;
    bodies[1].velocity.x = -1;
    physics.step(bodies);
    near(bodies[0].velocity.x, -1);
    near(bodies[1].velocity.x, 1);
    near(physics.totalMomentum(bodies).x, 0);
    near(physics.totalEnergy(bodies), 1);
    Shapes rectangle = Shapes::createRectangle(Vec2(2, 3), 2, 4, 1);
    rectangle.rotation = 3.14159265358979323846 / 2;
    auto vertices = rectangle.getWorldVertices();
    near(vertices[0].x, 4);
    near(vertices[0].y, 2);
    std::cout << "Camera, projectile, elastic collision, and rectangle transform tests passed\n";
}
