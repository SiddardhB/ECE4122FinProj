#pragma once

#include "Camera2D.h"
#include "PhysicsToolbox.h"
#include <vector>

struct GLFWwindow;

struct SimulationControls
{
    bool paused = false;
    bool showGrid = true;
    bool showVelocity = false;
    bool vsync = true;
    float gravityX = 0.0f, gravityY = -9.81f;
    float speed = 1.0f;
    float radius = 0.45f, mass = 1.0f, restitution = 0.85f;
    float velocityX = 0.0f, velocityY = 0.0f, angularVelocity = 0.0f;
    bool staticBody = false;
    int batchCount = 20;
    int threadCount = 4;
};

struct GUIActions
{
    bool step = false, clear = false, reset = false;
    bool spawnBatch = false, spawnAtCursor = false;
    Vec2 spawnPosition;
};

struct FrameStats
{
    double physicsMs = 0.0;
    double renderMs = 0.0;
    double simulatedSeconds = 0.0;
    int steps = 0;
    std::size_t candidatePairs = 0, detectedContacts = 0, resolvedContacts = 0;
};

class GUIManager
{
public:
    bool initialize(GLFWwindow* window);
    void shutdown();
    void beginFrame();
    GUIActions draw(SimulationControls& controls, Camera2D& camera,
                    const std::vector<Shapes>& objects,
                    const PhysicsToolbox& physics, const FrameStats& stats);
    void render();
};
