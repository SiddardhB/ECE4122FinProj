#include "SpatialGrid.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

void SpatialGrid::build(const std::vector<Shapes>& bodies)
{
    double width = 1e-6;
    std::vector<double> diameters;
    diameters.reserve(bodies.size());
    double largest = width;
    bool hasDynamic = false;
    for (const auto& body : bodies)
    {
        if (!std::isfinite(body.position.x) || !std::isfinite(body.position.y))
            throw std::invalid_argument("Invalid body position");
        double diameter = 2 * body.boundingRadius();
        if (!std::isfinite(diameter) || diameter <= 0)
            throw std::invalid_argument("Invalid body dimensions");
        diameters.push_back(diameter);
        largest = std::max(largest, diameter);
        if (body.mass > 0) { width = std::max(width, diameter); hasDynamic = true; }
    }
    if (!hasDynamic) width = largest;
    if (!std::isfinite(width)) throw std::invalid_argument("Body diameter too large");
    cells.clear();
    cells.reserve(bodies.size());
    locations.resize(bodies.size());
    large.assign(bodies.size(), 0);
    oversized.clear();
    auto coordinate = [width](double value) {
        const double cell = std::floor(value / width);
        // Conservative bound avoids integer overflow, including neighbor offsets.
        if (!std::isfinite(cell) || std::abs(cell) > 1e15)
            throw std::invalid_argument("Invalid grid coordinate");
        return static_cast<std::int64_t>(cell);
    };
    for (Index i = 0; i < bodies.size(); ++i)
    {
        if (diameters[i] > width)
        {
            large[i] = 1;
            oversized.push_back(i);
            continue;
        }
        const auto& p = bodies[i].position;
        locations[i] = {coordinate(p.x), coordinate(p.y)};
        cells[locations[i]].push_back(i);
    }
}
