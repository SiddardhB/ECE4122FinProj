#pragma once

#include <condition_variable>
#include <cstddef>
#include <exception>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

// Blocking, reusable parallel-for. The calling thread participates as worker 0.
// Only one controlling thread may call setThreadCount or parallelFor at a time.
class ThreadManager
{
public:
    using Task = std::function<void(std::size_t, std::size_t, std::size_t)>;
    explicit ThreadManager(std::size_t count = 1);
    ~ThreadManager();
    ThreadManager(const ThreadManager&) = delete;
    ThreadManager& operator=(const ThreadManager&) = delete;

    void setThreadCount(std::size_t count);
    std::size_t threadCount() const { return workers.size() + 1; }
    // task(workerIndex, beginInclusive, endExclusive); all tasks finish before return.
    void parallelFor(std::size_t count, const Task& task);

private:
    void stop();
    void workerLoop(std::size_t id);
    void execute(std::size_t id) noexcept;
    std::vector<std::thread> workers;
    std::mutex mutex;
    std::condition_variable ready, finished;
    bool stopping = false;
    std::size_t generation = 0, pending = 0, items = 0, lanes = 1;
    Task job;
    std::exception_ptr failure;
};
