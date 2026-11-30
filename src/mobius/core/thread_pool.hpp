#pragma once
#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <cstdlib>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>
#ifdef __EMSCRIPTEN__
#include <emscripten/threading.h>
#endif

namespace mobius
{
// ---------------------------------------------------------------------------
// ThreadPool — persistent worker threads for data-parallel loops.
//
// parallelFor(count, fn) calls fn(i) for every i in [0, count) across all
// workers plus the calling thread, handing out `grain`-sized chunks from a
// shared counter (so slow and fast items balance out), and returns when all
// are done. fn must be safe to run concurrently for different i.
// ---------------------------------------------------------------------------
class ThreadPool {
public:
    // threads = total threads including the caller; 0 = the DISPLACED_THREADS
    // environment variable if set, else one per hardware thread. In a browser
    // that cannot start threads (a page not cross-origin isolated: no
    // SharedArrayBuffer) the caller alone, rather than failing to start one.
    explicit ThreadPool(unsigned threads = 0) {
        if (threads == 0) {
            const char* env = std::getenv("DISPLACED_THREADS");
            threads = env ? static_cast<unsigned>(std::max(1, std::atoi(env)))
                          : std::max(1u, std::thread::hardware_concurrency());
        }
#ifdef __EMSCRIPTEN__
        if (!emscripten_has_threading_support()) threads = 1;
#endif
        for (unsigned i = 1; i < threads; i++)
            workers.emplace_back([this] { workerLoop(); });
    }

    ~ThreadPool() {
        {
            std::lock_guard<std::mutex> lock(mutex);
            stopping = true;
        }
        wake.notify_all();
        for (auto& t : workers) t.join();
    }

    ThreadPool(const ThreadPool&) = delete;
    ThreadPool& operator=(const ThreadPool&) = delete;

    unsigned threadCount() const { return static_cast<unsigned>(workers.size()) + 1; }

    void parallelFor(int count, const std::function<void(int)>& fn, int grain = 8) {
        if (count <= 0) return;
        if (workers.empty() || count <= grain) {
            for (int i = 0; i < count; i++) fn(i);
            return;
        }
        {
            std::lock_guard<std::mutex> lock(mutex);
            job = &fn;
            jobCount = count;
            jobGrain = std::max(1, grain);
            next.store(0);
            busy = static_cast<int>(workers.size());
            generation++;
        }
        wake.notify_all();
        runChunks();
        std::unique_lock<std::mutex> lock(mutex);
        done.wait(lock, [this] { return busy == 0; });
        job = nullptr;
    }

private:
    void runChunks() {
        int i;
        while ((i = next.fetch_add(jobGrain)) < jobCount) {
            int end = std::min(i + jobGrain, jobCount);
            for (int j = i; j < end; j++) (*job)(j);
        }
    }

    void workerLoop() {
        unsigned seen = 0;
        for (;;) {
            {
                std::unique_lock<std::mutex> lock(mutex);
                wake.wait(lock, [&] { return stopping || generation != seen; });
                if (stopping) return;
                seen = generation;
            }
            runChunks();
            std::lock_guard<std::mutex> lock(mutex);
            if (--busy == 0) done.notify_one();
        }
    }

    std::vector<std::thread> workers;
    std::mutex mutex;
    std::condition_variable wake, done;
    const std::function<void(int)>* job = nullptr;
    int jobCount = 0;
    int jobGrain = 1;
    std::atomic<int> next{0};
    int busy = 0;
    unsigned generation = 0;
    bool stopping = false;
};

} // namespace mobius
