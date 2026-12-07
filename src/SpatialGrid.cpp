#include "SpatialGrid.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

void SpatialGrid::build(const std::vector<Shapes>& bodies)
{
    double width = 1e-6;
    for (const auto& body : bodies)
    {
        if (body.type != ShapeType::Circle)
            throw std::logic_error("Spatial grid currently supports circles only");
        if (!std::isfinite(body.radius) || body.radius < 0)
            throw std::invalid_argument("Invalid circle radius");
        width = std::max(width, 2 * body.radius);
    }
    if (!std::isfinite(width)) throw std::invalid_argument("Circle diameter too large");
    cells.clear();
    cells.reserve(bodies.size());
    locations.resize(bodies.size());
    auto coordinate = [width](double value) {
        const double cell = std::floor(value / width);
        // Conservative bound avoids integer overflow, including neighbor offsets.
        if (!std::isfinite(cell) || std::abs(cell) > 1e15)
            throw std::invalid_argument("Invalid grid coordinate");
        return static_cast<std::int64_t>(cell);
    };
    for (Index i = 0; i < bodies.size(); ++i)
    {
        const auto& p = bodies[i].position;
        locations[i] = {coordinate(p.x), coordinate(p.y)};
        cells[locations[i]].push_back(i);
    }
}
