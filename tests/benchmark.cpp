#include "PhysicsToolbox.h"
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <random>
#include <stdexcept>

// Headless throughput benchmark. Scene area grows with N to maintain density.
int main(int argc, char** argv)
{
    const int steps = argc > 1 ? std::stoi(argv[1]) : 120;
    if (steps < 1 || steps > 100000) throw std::invalid_argument("steps must be 1..100000");
    using Clock = std::chrono::steady_clock;
    std::cout << "bodies,threads,steps,ms_per_step,speedup,avg_candidates,avg_detected_contacts\n";
    for (int count : {1000, 10000, 50000})
    {
        std::mt19937 rng(4122);
        std::uniform_real_distribution<double> vel(-1.5, 1.5);
        std::vector<Shapes> initial;
        int cols = static_cast<int>(std::ceil(std::sqrt(count)));
        for (int i = 0; i < count; ++i)
        {
            auto s = Shapes::createCircle({(i%cols)*1.1, (i/cols)*1.1}, .5, 1);
            s.velocity = {vel(rng), vel(rng)};
            initial.push_back(s);
        }
        double baseline = 0;
        for (int threads : {1, 2, 4, 8})
        {
            PhysicsToolbox physics(threads); physics.setGravity({0,0});
            auto bodies = initial;
            for (int i = 0; i < 10; ++i) physics.step(bodies);
            std::size_t candidates = 0, contacts = 0;
            const auto start = Clock::now();
            for (int i = 0; i < steps; ++i)
            {
                physics.step(bodies);
                candidates += physics.getStepStats().candidatePairs;
                contacts += physics.getStepStats().detectedContacts;
            }
            const double ms = std::chrono::duration<double, std::milli>(Clock::now()-start).count()/steps;
            if (threads == 1) baseline = ms;
            std::cout << count << ',' << threads << ',' << steps << ',' << std::fixed << std::setprecision(4)
                      << ms << ',' << baseline/ms << ',' << double(candidates)/steps << ',' << double(contacts)/steps << '\n';
        }
    }
}
