#include <GL/glew.h>
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include "Renderer.h"
#include "GUIManager.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <random>
#include <stdexcept>

namespace
{
constexpr double halfWidth = 16.0, halfHeight = 9.0;
constexpr std::size_t maxBodies = 5000; // Interactive cap; larger scenes use the headless benchmark.
constexpr int maxStepsPerFrame = 16;
using Clock = std::chrono::steady_clock;

double elapsedMs(Clock::time_point start)
{
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

// Temporary sandbox wall handling: separate from the supplied collision engine.
// Replace with the engine's boundary handling when available.
void applyWalls(Shapes& s)
{
    if (s.mass == 0.0 || s.type != ShapeType::Circle) return;
    double xLimit = halfWidth - s.radius, yLimit = halfHeight - s.radius;
    double e = std::clamp(s.restitution, 0.0, 1.0);
    if (s.position.x < -xLimit || s.position.x > xLimit)
    {
        if (s.position.x * s.velocity.x > 0.0) s.velocity.x *= -e;
        s.position.x = std::clamp(s.position.x, -xLimit, xLimit);
    }
    if (s.position.y < -yLimit || s.position.y > yLimit)
    {
        if (s.position.y * s.velocity.y > 0.0) s.velocity.y *= -e;
        s.position.y = std::clamp(s.position.y, -yLimit, yLimit);
    }
}

bool spawnCircle(std::vector<Shapes>& objects, Vec2 p, const SimulationControls& c)
{
    if (objects.size() >= maxBodies) return false;
    if (std::abs(p.x) + c.radius > halfWidth || std::abs(p.y) + c.radius > halfHeight)
        return false;
    for (const Shapes& other : objects)
    {
        if (other.type != ShapeType::Circle) continue;
        double minDistance = other.radius + c.radius;
        if ((other.position - p).lengthSquared() < minDistance * minDistance)
            return false;
    }
    Shapes s = Shapes::createCircle(p, c.radius, c.staticBody ? 0.0 : c.mass);
    s.restitution = c.restitution;
    if (!c.staticBody)
    {
        s.velocity = Vec2(c.velocityX, c.velocityY);
        s.angularVelocity = c.angularVelocity;
    }
    objects.push_back(s);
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
        spawnCircle(objects, Vec2(-6.5 + (i % 6) * 2.6, 3.0 + (i / 6) * 2.0), initial);
    }
    initial.staticBody = true;
    initial.radius = 1.1f;
    spawnCircle(objects, Vec2(-4.0, -4.0), initial);
    spawnCircle(objects, Vec2(4.0, -4.0), initial);
}

void spawnBatch(std::vector<Shapes>& objects, const SimulationControls& c)
{
    static std::mt19937 rng(4122);
    std::uniform_real_distribution<double> x(-halfWidth + c.radius, halfWidth - c.radius);
    std::uniform_real_distribution<double> y(-halfHeight + c.radius, halfHeight - c.radius);
    int added = 0;
    for (int attempts = 0; attempts < c.batchCount * 50 && added < c.batchCount
         && objects.size() < maxBodies; ++attempts)
        if (spawnCircle(objects, Vec2(x(rng), y(rng)), c)) ++added;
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
            if (actions.reset || actions.clear)
            {
                if (actions.reset) resetScene(objects); else objects.clear();
                accumulator = 0.0;
                stats.simulatedSeconds = 0.0;
                frameDt = 0.0;
            }
            if (actions.spawnAtCursor) spawnCircle(objects, actions.spawnPosition, controls);
            if (actions.spawnBatch) spawnBatch(objects, controls);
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
                for (Shapes& s : objects) applyWalls(s);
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
                            controls.showVelocity, halfWidth, halfHeight);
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
