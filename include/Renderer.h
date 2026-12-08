#pragma once

#include "Camera2D.h"
#include "Shapes.h"
#include <vector>
#include <cstddef>

// Requires an active OpenGL 3.3 context and initialized GLEW.
// Destroy the renderer before destroying the OpenGL context.
class Renderer
{
public:
    Renderer() = default;
    ~Renderer();
    Renderer(const Renderer&) = delete;
    Renderer& operator=(const Renderer&) = delete;

    void initialize();
    void shutdown();
    void render(const std::vector<Shapes>& objects, const Camera2D& camera,
                int framebufferWidth, int framebufferHeight,
                bool showGrid, bool showVelocity, double halfWidth,
                double halfHeight, bool showPaths = false, Vec2 gravity = {},
                std::size_t selected = static_cast<std::size_t>(-1));

private:
    struct Color { float r, g, b; };
    struct Vertex { float x, y, r, g, b; };
    unsigned int program = 0, vao = 0, vbo = 0;
    int centerUniform = -1, halfUniform = -1;
    std::vector<Vertex> triangles, lines;

    void addVertex(std::vector<Vertex>& batch, Vec2 point, Color color);
    void addLine(Vec2 a, Vec2 b, Color color);
    void addTriangle(Vec2 a, Vec2 b, Vec2 c, Color color);
    void drawShape(const Shapes& shape, bool showVelocity);
    void drawGrid(const Camera2D& camera);
    void drawBatch(const std::vector<Vertex>& batch, unsigned int mode);
};
