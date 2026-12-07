#pragma once

#include <cmath>

struct Vec2
{
    double x = 0.0;
    double y = 0.0;

    Vec2() = default;

    Vec2(double x, double y) : x(x), y(y) {}

    Vec2 operator+(const Vec2& v) const
    {
        return Vec2(x + v.x, y + v.y);
    }

    Vec2 operator-(const Vec2& v) const
    {
        return Vec2(x - v.x, y - v.y);
    }

    Vec2 operator*(double s) const
    {
        return Vec2(x * s, y * s);
    }

    Vec2 operator/(double s) const
    {
        return Vec2(x / s, y / s);
    }

    Vec2& operator+=(const Vec2& v)
    {
        x += v.x;
        y += v.y;
        return *this;
    }

    double dot(const Vec2& v) const
    {
        return x * v.x + y * v.y;
    }

    double cross(const Vec2& v) const
    {
        return x * v.y - y * v.x;
    }

    double lengthSquared() const
    {
        return x * x + y * y;
    }

    double length() const
    {
        return std::sqrt(lengthSquared());
    }

    Vec2 normalized() const
    {
        double l = length();

        if (l == 0.0)
            return Vec2();

        return *this / l;
    }
};