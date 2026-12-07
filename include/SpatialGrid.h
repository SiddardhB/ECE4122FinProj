#pragma once
#include "Shapes.h"
#include <cstdint>
#include <unordered_map>
#include <vector>

// Center-cell grid for circles. Cell width >= largest diameter, so any
// overlapping circles must occupy either the same cell or adjacent cells.
class SpatialGrid
{
public:
    using Index = std::size_t;
    void build(const std::vector<Shapes>& bodies);
    // Calls visitor once for each possible pair (i,j) with j > i.
    template<class Visitor>
    void visit(Index i, Visitor&& visitor) const
    {
        const auto cell = locations[i];
        for (int dy = -1; dy <= 1; ++dy)
            for (int dx = -1; dx <= 1; ++dx)
            {
                const auto it = cells.find({cell.x + dx, cell.y + dy});
                if (it == cells.end()) continue;
                for (auto j : it->second) if (j > i) visitor(j);
            }
    }
private:
    struct Cell
    {
        std::int64_t x, y;
        bool operator==(const Cell& b) const { return x == b.x && y == b.y; }
    };
    struct Hash
    {
        std::size_t operator()(const Cell& c) const noexcept
        {
            auto a = std::hash<std::int64_t>{}(c.x), b = std::hash<std::int64_t>{}(c.y);
            return a ^ (b + 0x9e3779b9u + (a << 6) + (a >> 2));
        }
    };
    std::unordered_map<Cell, std::vector<Index>, Hash> cells;
    std::vector<Cell> locations;
};
