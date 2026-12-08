#include <GL/glew.h>
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include "Renderer.h"
#include "GUIManager.h"
#include "SandboxScene.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <random>
#include <stdexcept>
#include <utility>

namespace
{
using namespace SandboxScene;
constexpr int maxStepsPerFrame = 16;
using Clock = std::chrono::steady_clock;

double elapsedMs(Clock::time_point start)
{
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

Shapes makeBody(Vec2 p, const SimulationControls& c)
{
    const double pi = 3.14159265358979323846;
    double mass = c.staticBody ? 0.0 : c.mass;
    Shapes s;
    if (c.shape == 1) s = Shapes::createRectangle(p,c.width,c.height,mass);
    else if (c.shape == 2)
    {
        std::vector<Vec2> vertices;
        for (int i=0; i<c.sides; ++i)
        {
            double a = 2*pi*i/c.sides;
            vertices.emplace_back(c.radius*std::cos(a),c.radius*std::sin(a));
        }
        s = Shapes::createPolygon(p,vertices,mass);
    }
    else s = Shapes::createCircle(p,c.radius,mass);
    s.rotation = c.angle*pi/180.0;
    s.restitution = c.restitution;
    if (!c.staticBody)
    {
        s.velocity = Vec2(c.velocityX,c.velocityY);
        s.angularVelocity = c.angularVelocity;
    }
    return s;
}

bool spawnBody(std::vector<Shapes>& objects, Vec2 p, const SimulationControls& c)
{
    if (objects.size() >= maxBodies) return false;
    Shapes s = makeBody(p,c);
    if (!canPlace(s,objects)) return false;
    objects.push_back(std::move(s));
    return true;
}

void resetScene(std::vector<Shapes>& objects)
{
    objects.clear();
    SimulationControls initial;
    initial.radius = 0.65f;
    for (int i = 0; i < 12; ++i)
    {
        initial.velocityX = (i % 2 == 0 ? 1.5f : -1.5f);
        initial.angularVelocity = (i % 2 == 0 ? 2.0f : -2.0f);
        spawnBody(objects, Vec2(-6.5 + (i % 6) * 2.6, 3.0 + (i / 6) * 2.0), initial);
    }
    initial.shape = 1;
    initial.width = 2.0f; initial.height = 0.8f;
    initial.angularVelocity = 1.0f;
    spawnBody(objects, Vec2(-2.0, 0.0), initial);
    initial.shape = 2; initial.sides = 3;
    spawnBody(objects, Vec2(2.0, 0.0), initial);
    initial.shape = 0;
    initial.staticBody = true;
    initial.radius = 1.1f;
    spawnBody(objects, Vec2(-4.0, -4.0), initial);
    spawnBody(objects, Vec2(4.0, -4.0), initial);
}

void spawnBatch(std::vector<Shapes>& objects, const SimulationControls& c)
{
    static std::mt19937 rng(4122);
    double r = makeBody({},c).boundingRadius();
    std::uniform_real_distribution<double> x(-halfWidth + r, halfWidth - r);
    std::uniform_real_distribution<double> y(-halfHeight + r, halfHeight - r);
    int added = 0;
    for (int attempts = 0; attempts < c.batchCount * 50 && added < c.batchCount
         && objects.size() < maxBodies; ++attempts)
        if (spawnBody(objects, Vec2(x(rng), y(rng)), c)) ++added;
}

void run(GLFWwindow* window)
{
    Renderer renderer;
    renderer.initialize();
    GUIManager gui;
    if (!gui.initialize(window)) throw std::runtime_error("ImGui initialization failed");
    try
    {
        Camera2D camera;
        PhysicsToolbox physics;
        SimulationControls controls;
        FrameStats stats;
        std::vector<Shapes> objects;
        resetScene(objects);
        const std::size_t noSelection = static_cast<std::size_t>(-1);
        std::size_t selected = noSelection;
        double accumulator = 0.0;
        double previous = glfwGetTime();
        bool lastVsync = controls.vsync;
        glfwSwapInterval(1);
        while (!glfwWindowShouldClose(window))
        {
            glfwPollEvents();
            double now = glfwGetTime();
            double frameDt = std::clamp(now - previous, 0.0, 0.1);
            previous = now;
            int width, height, fbWidth, fbHeight;
            glfwGetWindowSize(window, &width, &height);
            glfwGetFramebufferSize(window, &fbWidth, &fbHeight);
            if (fbWidth == 0 || fbHeight == 0 || width == 0 || height == 0)
            {
                glfwWaitEventsTimeout(0.05);
                previous = glfwGetTime();
                continue;
            }
            camera.setViewport(width, height);
            gui.beginFrame();
            GUIActions actions = gui.draw(controls, camera, objects, physics, stats);
            if (lastVsync != controls.vsync)
            {
                glfwSwapInterval(controls.vsync ? 1 : 0);
                lastVsync = controls.vsync;
            }
            if (controls.tool != 2) selected = noSelection;
            if (actions.reset || actions.clear || actions.loadStress)
            {
                if (actions.reset) resetScene(objects);
                else if (actions.loadStress)
                {
                    populateStressScene(objects,static_cast<std::size_t>(controls.stressCount));
                    controls.paused = true;
                }
                else objects.clear();
                selected = noSelection;
                accumulator = 0.0;
                stats.simulatedSeconds = 0.0;
                frameDt = 0.0;
            }
            if (actions.spawnAtCursor) spawnBody(objects, actions.spawnPosition, controls);
            if (actions.spawnBatch) spawnBatch(objects, controls);
            if (actions.sandAtCursor || actions.pourSand)
            {
                Vec2 p = actions.sandAtCursor ? actions.spawnPosition : Vec2(0.0, 4.0);
                spawnSand(objects,p,controls.sandCount,controls.sandRadius,controls.sandFriction);
            }
            if (actions.removeAtCursor)
            {
                auto i = pick(objects,actions.spawnPosition);
                if (i < objects.size()) objects.erase(objects.begin()+i);
                selected = noSelection;
            }
            if (actions.moveAtCursor)
            {
                if (selected >= objects.size())
                {
                    auto i = pick(objects,actions.spawnPosition);
                    selected = i < objects.size() ? i : noSelection;
                }
                else
                {
                    Shapes moved = objects[selected];
                    moved.position = actions.spawnPosition;
                    if (canPlace(moved,objects,selected))
                    {
                        objects[selected] = std::move(moved);
                        selected = noSelection;
                    }
                }
            }
            physics.setThreadCount(static_cast<std::size_t>(controls.threadCount));
            physics.setGravity(Vec2(controls.gravityX, controls.gravityY));
            const auto start = Clock::now();
            stats.steps = 0;
            stats.candidatePairs = stats.detectedContacts = stats.resolvedContacts = 0;
            auto step = [&] {
                physics.step(objects, PhysicsToolbox::timeStep);
                const auto& stepStats = physics.getStepStats();
                stats.candidatePairs += stepStats.candidatePairs;
                stats.detectedContacts += stepStats.detectedContacts;
                stats.resolvedContacts += stepStats.resolvedContacts;
                for (Shapes& s : objects) applyWalls(s,controls.floorFriction);
                ++stats.steps;
                stats.simulatedSeconds += PhysicsToolbox::timeStep;
            };
            if (controls.paused)
            {
                accumulator = 0.0;
                if (actions.step) step();
            }
            else
            {
                accumulator += frameDt * controls.speed;
                while (accumulator >= PhysicsToolbox::timeStep && stats.steps < maxStepsPerFrame)
                {
                    step();
                    accumulator -= PhysicsToolbox::timeStep;
                }
                // Avoid an unbounded catch-up spiral when overloaded.
                if (accumulator >= PhysicsToolbox::timeStep) accumulator = 0.0;
            }
            stats.physicsMs = elapsedMs(start);
            const auto renderStart = Clock::now();
            renderer.render(objects, camera, fbWidth, fbHeight, controls.showGrid,
                            controls.showVelocity, halfWidth, halfHeight, controls.showPaths,
                            Vec2(controls.gravityX,controls.gravityY), selected);
            gui.render();
            stats.renderMs = elapsedMs(renderStart);
            glfwSwapBuffers(window);
        }
    }
    catch (...) { gui.shutdown(); throw; }
    gui.shutdown();
}
}

int main()
{
    if (!glfwInit()) { std::cerr << "GLFW initialization failed\n"; return 1; }
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
#ifdef __APPLE__
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);
#endif
    GLFWwindow* window = glfwCreateWindow(1280, 800, "ECE 4122 | Physics Sandbox", nullptr, nullptr);
    if (!window) { std::cerr << "OpenGL 3.3 window creation failed\n"; glfwTerminate(); return 1; }
    glfwMakeContextCurrent(window);
    glewExperimental = GL_TRUE;
    if (glewInit() != GLEW_OK)
    {
        std::cerr << "GLEW initialization failed\n";
        glfwDestroyWindow(window); glfwTerminate(); return 1;
    }
    glGetError(); // Some GLEW versions leave an error after core context initialization.
    int status = 0;
    try { run(window); }
    catch (const std::exception& e) { std::cerr << e.what() << '\n'; status = 1; }
    glfwDestroyWindow(window);
    glfwTerminate();
    return status;
}
