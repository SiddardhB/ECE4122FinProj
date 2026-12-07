#pragma once

#include "vec2.h"

// Camera coordinates are in world units, with positive y pointing up.
class Camera2D
{
public:
    void setViewport(int width, int height);
    void reset();
    void panPixels(double dx, double dy);
    void zoomAt(double factor, double screenX, double screenY);
    Vec2 screenToWorld(double x, double y) const;
    Vec2 halfExtents() const;
    Vec2 getCenter() const { return center; }
    double getZoom() const { return zoom; }

private:
    Vec2 center;
    double zoom = 1.0;
    int width = 1280;
    int height = 720;
};
