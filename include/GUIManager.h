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
    bool showPaths = false;
    bool vsync = true;
    float gravityX = 0.0f, gravityY = -9.81f;
    float speed = 1.0f;
    int shape = 0; // circle, rectangle, regular convex polygon
    int sides = 3;
    int tool = 0; // spawn, remove, move, sand
    float floorFriction = 0.0f;
    float sandRadius = 0.08f, sandFriction = 0.5f;
    int sandCount = 150;
    float width = 1.0f, height = 1.0f, angle = 0.0f;
    int stressCount = 1000;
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
    bool sandAtCursor = false, pourSand = false;
    bool removeAtCursor = false, moveAtCursor = false, loadStress = false;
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
