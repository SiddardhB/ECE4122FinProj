#include "Camera2D.h"
#include <algorithm>

void Camera2D::setViewport(int w, int h)
{
    width = std::max(w, 1);
    height = std::max(h, 1);
}

void Camera2D::reset()
{
    center = Vec2();
    zoom = 1.0;
}

Vec2 Camera2D::halfExtents() const
{
    double halfHeight = 11.0 / zoom;
    return Vec2(halfHeight * width / height, halfHeight);
}

Vec2 Camera2D::screenToWorld(double x, double y) const
{
    Vec2 half = halfExtents();
    return center + Vec2((2.0 * x / width - 1.0) * half.x,
                         (1.0 - 2.0 * y / height) * half.y);
}

void Camera2D::panPixels(double dx, double dy)
{
    Vec2 half = halfExtents();
    center += Vec2(-2.0 * dx * half.x / width,
                    2.0 * dy * half.y / height);
}

void Camera2D::zoomAt(double factor, double x, double y)
{
    Vec2 before = screenToWorld(x, y);
    zoom = std::clamp(zoom * factor, 0.2, 8.0);
    center += before - screenToWorld(x, y);
}
