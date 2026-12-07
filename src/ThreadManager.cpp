#include "ThreadManager.h"
#include <algorithm>
#include <stdexcept>

ThreadManager::ThreadManager(std::size_t count) { setThreadCount(count); }
ThreadManager::~ThreadManager() { stop(); }

void ThreadManager::stop()
{
    {
        std::lock_guard<std::mutex> lock(mutex);
        stopping = true;
    }
    ready.notify_all();
    for (auto& worker : workers) worker.join();
    workers.clear();
    stopping = false;
    generation = 0;
}

void ThreadManager::setThreadCount(std::size_t count)
{
    if (count < 1 || count > 64) throw std::invalid_argument("Thread count must be 1..64");
    if (count == threadCount()) return;
    stop();
    try
    {
        for (std::size_t id = 1; id < count; ++id)
            workers.emplace_back(&ThreadManager::workerLoop, this, id);
    }
    catch (...) { stop(); throw; }
}

void ThreadManager::execute(std::size_t id) noexcept
{
    try
    {
        // Avoid overflow and distribute the remainder across the first lanes.
        const auto q = items / lanes, r = items % lanes;
        const auto begin = id * q + std::min(id, r);
        const auto end = begin + q + (id < r ? 1 : 0);
        if (begin != end) job(id, begin, end);
    }
    catch (...)
    {
        std::lock_guard<std::mutex> lock(mutex);
        if (!failure) failure = std::current_exception();
    }
}

void ThreadManager::workerLoop(std::size_t id)
{
    std::size_t seen = 0;
    std::unique_lock<std::mutex> lock(mutex);
    for (;;)
    {
        ready.wait(lock, [&] { return stopping || generation != seen; });
        if (stopping) return;
        seen = generation;
        // Inactive workers still acknowledge this generation. This prevents
        // a late worker from observing a subsequent job's parameters.
        const bool active = id < lanes;
        lock.unlock();
        if (active) execute(id);
        lock.lock();
        if (--pending == 0) finished.notify_one();
    }
}

void ThreadManager::parallelFor(std::size_t count, const Task& task)
{
    if (count == 0) return;
    if (workers.empty() || count == 1) { task(0, 0, count); return; }
    {
        std::lock_guard<std::mutex> lock(mutex);
        job = task;
        items = count;
        lanes = std::min(count, threadCount());
        pending = workers.size();
        failure = nullptr;
        ++generation;
    }
    ready.notify_all();
    execute(0);
    std::unique_lock<std::mutex> lock(mutex);
    finished.wait(lock, [&] { return pending == 0; });
    job = nullptr;
    if (failure) std::rethrow_exception(failure);
}
