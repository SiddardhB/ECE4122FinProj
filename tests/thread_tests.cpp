#include "PhysicsToolbox.h"
#include "Collisions.h"
#include <atomic>
#include <cmath>
#include <iostream>
#include <random>
#include <set>
#include <stdexcept>
#include <limits>

void require(bool ok, const char* message) { if (!ok) throw std::runtime_error(message); }
void same(double a, double b) { require(std::isfinite(a) && std::isfinite(b) && a == b, "Thread-count state mismatch"); }

int main()
{
    ThreadManager pool(8);
    for (auto n : {0u, 1u, 2u, 7u, 8u, 9u, 257u})
    {
        std::vector<int> counts(n);
        pool.parallelFor(n, [&](auto, auto begin, auto end) { for (auto i = begin; i < end; ++i) ++counts[i]; });
        for (int v : counts) require(v == 1, "Range was skipped or repeated");
    }
    bool caught = false;
    try { pool.parallelFor(100, [](auto id, auto, auto) { if (id == 3) throw std::runtime_error("worker exception"); }); }
    catch (const std::runtime_error&) { caught = true; }
    require(caught, "Worker exception was lost");
    for (auto n : {1u, 2u, 4u, 8u, 1u})
    {
        pool.setThreadCount(n);
        require(pool.threadCount() == n, "Wrong thread count");
        std::atomic<int> total{0};
        pool.parallelFor(101, [&](auto, auto b, auto e) { total += static_cast<int>(e-b); });
        require(total == 101, "Pool failed after resize or exception");
    }

    // Test the grid against exhaustive geometry, including negative coordinates,
    // unequal radii, and touching cell boundaries.
    std::mt19937 rng(4122);
    std::uniform_real_distribution<double> pos(-12, 12), radius(0.05, 1.2), vel(-2, 2);
    std::vector<Shapes> initial;
    for (int i = 0; i < 320; ++i)
    {
        auto s = Shapes::createCircle({pos(rng), pos(rng)}, radius(rng), i % 13 == 0 ? 0 : 1);
        if (s.mass != 0) s.velocity = {vel(rng), vel(rng)};
        initial.push_back(s);
    }
    initial.push_back(Shapes::createCircle({-2.4, 0}, 1.2, 1));
    initial.push_back(Shapes::createCircle({0, 0}, 1.2, 1));
    initial.push_back(Shapes::createCircle({0, 0}, .01, 1));
    SpatialGrid grid;
    grid.build(initial);
    for (std::size_t i = 0; i < initial.size(); ++i)
    {
        std::set<std::size_t> found;
        grid.visit(i, [&](auto j) { require(j > i && found.insert(j).second, "Duplicate or reversed grid pair"); });
        for (std::size_t j = i + 1; j < initial.size(); ++j)
            if (Collisions::detect(initial[i], initial[j]).collided)
                require(found.count(j) == 1, "Grid missed an overlapping pair");
    }

    // Dense multi-contact scene: identical snapshots for all worker counts.
    auto reference = initial;
    PhysicsToolbox serial(1);
    for (int step = 0; step < 60; ++step) serial.step(reference);
    for (auto n : {2u, 4u, 8u})
    {
        auto actual = initial;
        PhysicsToolbox parallel(n);
        for (int step = 0; step < 60; ++step) parallel.step(actual);
        for (std::size_t i = 0; i < actual.size(); ++i)
        {
            same(actual[i].position.x, reference[i].position.x);
            same(actual[i].position.y, reference[i].position.y);
            same(actual[i].velocity.x, reference[i].velocity.x);
            same(actual[i].velocity.y, reference[i].velocity.y);
            same(actual[i].rotation, reference[i].rotation);
            same(actual[i].angularVelocity, reference[i].angularVelocity);
        }
        require(parallel.getStepStats().candidatePairs == serial.getStepStats().candidatePairs, "Candidate mismatch");
        require(parallel.getStepStats().resolvedContacts == serial.getStepStats().resolvedContacts, "Contact mismatch");
    }
    // Isolated collision with enough distant bodies to exercise actual workers.
    std::vector<Shapes> isolated{Shapes::createCircle({-.5, 0}, .5, 1), Shapes::createCircle({.5, 0}, .5, 1)};
    isolated[0].velocity.x = 1; isolated[1].velocity.x = -1;
    for (int i = 0; i < 150; ++i) isolated.push_back(Shapes::createCircle({10.0 + i*3, 0}, .5, 1));
    auto brute = isolated;
    PhysicsToolbox parallel(8); parallel.setGravity({0,0});
    double e = parallel.totalEnergy(isolated);
    parallel.step(isolated); parallel.stepBruteForce(brute);
    require(std::abs(parallel.totalEnergy(isolated)-e) < 1e-8, "Energy conservation failed");
    require(std::abs(parallel.totalMomentum(isolated).x) < 1e-8, "Momentum conservation failed");
    for (std::size_t i = 0; i < isolated.size(); ++i)
    { same(isolated[i].position.x, brute[i].position.x); same(isolated[i].velocity.x, brute[i].velocity.x); }
    std::cout << "Worker coverage, exception propagation, resizing, grid completeness, deterministic 1/2/4/8 results, and isolated collision conservation passed\n";
}
