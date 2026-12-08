#include <GL/glew.h>
#include "Renderer.h"
#include <array>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>

namespace
{
constexpr int circleSegments = 32;
constexpr double pi = 3.14159265358979323846;

const char* vertexSource = R"GLSL(#version 330 core
layout(location = 0) in vec2 position;
layout(location = 1) in vec3 color;
uniform vec2 center;
uniform vec2 halfExtents;
out vec3 vertexColor;
void main() {
    gl_Position = vec4((position - center) / halfExtents, 0.0, 1.0);
    vertexColor = color;
}
)GLSL";

const char* fragmentSource = R"GLSL(#version 330 core
in vec3 vertexColor;
out vec4 fragColor;
void main() { fragColor = vec4(vertexColor, 1.0); }
)GLSL";

GLuint compileShader(GLenum type, const char* source)
{
    GLuint shader = glCreateShader(type);
    glShaderSource(shader, 1, &source, nullptr);
    glCompileShader(shader);
    GLint success = 0;
    glGetShaderiv(shader, GL_COMPILE_STATUS, &success);
    if (!success)
    {
        char log[2048] = {};
        glGetShaderInfoLog(shader, sizeof(log), nullptr, log);
        glDeleteShader(shader);
        throw std::runtime_error(std::string("Shader compilation: ") + log);
    }
    return shader;
}

// Cache the unit-circle geometry instead of recomputing trig for each body.
const auto unitCircle = [] {
    std::array<Vec2, circleSegments> points{};
    for (int i = 0; i < circleSegments; ++i)
    {
        double a = 2.0 * pi * i / circleSegments;
        points[i] = Vec2(std::cos(a), std::sin(a));
    }
    return points;
}();
}

Renderer::~Renderer() { shutdown(); }

void Renderer::initialize()
{
    if (program) return;
    GLuint vs = compileShader(GL_VERTEX_SHADER, vertexSource);
    GLuint fs;
    try { fs = compileShader(GL_FRAGMENT_SHADER, fragmentSource); }
    catch (...) { glDeleteShader(vs); throw; }
    program = glCreateProgram();
    glAttachShader(program, vs);
    glAttachShader(program, fs);
    glLinkProgram(program);
    glDeleteShader(vs);
    glDeleteShader(fs);
    GLint success = 0;
    glGetProgramiv(program, GL_LINK_STATUS, &success);
    if (!success)
    {
        char log[2048] = {};
        glGetProgramInfoLog(program, sizeof(log), nullptr, log);
        shutdown();
        throw std::runtime_error(std::string("Shader linking: ") + log);
    }
    centerUniform = glGetUniformLocation(program, "center");
    halfUniform = glGetUniformLocation(program, "halfExtents");
    glGenVertexArrays(1, &vao);
    glGenBuffers(1, &vbo);
    glBindVertexArray(vao);
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, sizeof(Vertex), nullptr);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex),
                          reinterpret_cast<void*>(offsetof(Vertex, r)));
    glEnableVertexAttribArray(1);
    glBindVertexArray(0);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
}

void Renderer::shutdown()
{
    if (vbo) glDeleteBuffers(1, &vbo);
    if (vao) glDeleteVertexArrays(1, &vao);
    if (program) glDeleteProgram(program);
    vbo = vao = program = 0;
}

void Renderer::addVertex(std::vector<Vertex>& batch, Vec2 p, Color c)
{
    batch.push_back({static_cast<float>(p.x), static_cast<float>(p.y),
                     c.r, c.g, c.b});
}

void Renderer::addLine(Vec2 a, Vec2 b, Color color)
{
    addVertex(lines, a, color);
    addVertex(lines, b, color);
}

void Renderer::addTriangle(Vec2 a, Vec2 b, Vec2 c, Color color)
{
    addVertex(triangles, a, color);
    addVertex(triangles, b, color);
    addVertex(triangles, c, color);
}

void Renderer::drawShape(const Shapes& s, bool showVelocity)
{
    const Color outline{0.78f, 0.88f, 0.96f};
    Color fill = s.mass == 0.0 ? Color{0.36f, 0.40f, 0.47f} :
        (s.type == ShapeType::Circle ? Color{0.16f, 0.65f, 0.82f}
                                     : Color{0.91f, 0.60f, 0.28f});
    if (s.type == ShapeType::Circle)
    {
        if (s.sand) fill = Color{0.88f,0.73f,0.42f};
        const int stride = s.sand ? 4 : 1;
        for (int i = 0; i < circleSegments; i += stride)
        {
            Vec2 a = s.position + unitCircle[i] * s.radius;
            Vec2 b = s.position + unitCircle[(i + stride) % circleSegments] * s.radius;
            addTriangle(s.position, a, b, fill);
            if (!s.sand) addLine(a, b, outline);
        }
        // Orientation indicator makes angular motion visible on a circle.
        if (!s.sand) addLine(s.position, s.position + Vec2(std::cos(s.rotation),
                std::sin(s.rotation)) * s.radius, outline);
    }
    else
    {
        const auto vertices = s.getWorldVertices();
        if (vertices.size() < 3) return;
        // Triangle fan works for the engine's convex polygons.
        for (std::size_t i = 1; i + 1 < vertices.size(); ++i)
            addTriangle(vertices[0], vertices[i], vertices[i + 1], fill);
        for (std::size_t i = 0; i < vertices.size(); ++i)
            addLine(vertices[i], vertices[(i + 1) % vertices.size()], outline);
    }
    if (showVelocity && s.mass > 0.0)
        addLine(s.position, s.position + s.velocity * 0.2,
                Color{1.0f, 0.84f, 0.30f});
}

void Renderer::drawGrid(const Camera2D& camera)
{
    Vec2 c = camera.getCenter(), h = camera.halfExtents();
    double spacing = camera.getZoom() < 0.5 ? 5.0 : 1.0;
    Color grid{0.16f, 0.20f, 0.25f}, axis{0.32f, 0.39f, 0.47f};
    for (double x = std::floor((c.x - h.x) / spacing) * spacing;
         x <= c.x + h.x; x += spacing)
        addLine(Vec2(x, c.y - h.y), Vec2(x, c.y + h.y), x == 0 ? axis : grid);
    for (double y = std::floor((c.y - h.y) / spacing) * spacing;
         y <= c.y + h.y; y += spacing)
        addLine(Vec2(c.x - h.x, y), Vec2(c.x + h.x, y), y == 0 ? axis : grid);
}

void Renderer::drawBatch(const std::vector<Vertex>& batch, unsigned int mode)
{
    if (batch.empty()) return;
    glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(batch.size() * sizeof(Vertex)),
                 batch.data(), GL_STREAM_DRAW);
    glDrawArrays(mode, 0, static_cast<GLsizei>(batch.size()));
}

void Renderer::render(const std::vector<Shapes>& objects, const Camera2D& camera,
                      int w, int h, bool showGrid, bool showVelocity,
                      double halfWidth, double halfHeight, bool showPaths, Vec2 gravity,
                      std::size_t selected)
{
    if (w <= 0 || h <= 0) return;
    glViewport(0, 0, w, h);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    glDisable(GL_SCISSOR_TEST);
    glClearColor(0.075f, 0.095f, 0.13f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
    glUseProgram(program);
    Vec2 c = camera.getCenter(), e = camera.halfExtents();
    glUniform2f(centerUniform, static_cast<float>(c.x), static_cast<float>(c.y));
    glUniform2f(halfUniform, static_cast<float>(e.x), static_cast<float>(e.y));
    glBindVertexArray(vao);
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    triangles.clear();
    lines.clear();
    if (showGrid) drawGrid(camera);
    Color border{0.43f, 0.58f, 0.72f};
    Vec2 a(-halfWidth, -halfHeight), b(halfWidth, -halfHeight);
    Vec2 d(-halfWidth, halfHeight), f(halfWidth, halfHeight);
    addLine(a, b, border); addLine(b, f, border);
    addLine(f, d, border); addLine(d, a, border);
    drawBatch(lines, GL_LINES);
    lines.clear();
    for (const Shapes& s : objects) drawShape(s, showVelocity);
    if (showPaths)
    {
        // Bound the optional preview cost in large scenes.
        std::size_t shown = 0;
        for (const Shapes& s : objects)
        {
            if (s.mass == 0.0) continue;
            if (shown++ >= 100) break;
            Vec2 prev = s.position;
            for (int i=1; i<=20; ++i)
            {
                double t = i/20.0;
                Vec2 next = s.position+s.velocity*t+gravity*(0.5*t*t);
                addLine(prev,next,{0.35f,0.82f,0.55f});
                prev = next;
            }
        }
    }
    if (selected < objects.size())
    {
        const Shapes& s = objects[selected];
        double r = s.boundingRadius()+0.12;
        for (int i=0; i<circleSegments; ++i)
            addLine(s.position+unitCircle[i]*r,
                    s.position+unitCircle[(i+1)%circleSegments]*r,{1.0f,0.9f,0.2f});
    }
    drawBatch(triangles, GL_TRIANGLES);
    drawBatch(lines, GL_LINES);
    glBindVertexArray(0);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glUseProgram(0);
}
