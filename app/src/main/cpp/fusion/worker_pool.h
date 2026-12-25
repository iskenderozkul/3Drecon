#pragma once

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

namespace recon {

// Small persistent pool for the per-frame loops. The caller takes part in the
// work, so a pool of N helpers runs N + 1 chunks at a time. Only one thread may
// call run() at once (the engine's fusion worker).
class WorkerPool {
public:
    explicit WorkerPool(int helpers) {
        for (int i = 0; i < helpers; ++i) threads_.emplace_back([this] { loop(); });
    }
    // Leaves cores for the camera, GL and UI threads.
    static int defaultHelpers() {
        const int cores = static_cast<int>(std::thread::hardware_concurrency());
        return std::max(1, std::min(3, cores - 3));
    }
    ~WorkerPool() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stop_ = true;
        }
        wake_.notify_all();
        for (std::thread& t : threads_) t.join();
    }
    WorkerPool(const WorkerPool&) = delete;
    WorkerPool& operator=(const WorkerPool&) = delete;

    // Calls fn(begin, end) over [0, count) in chunks of `grain`.
    void run(int count, int grain, const std::function<void(int, int)>& fn) {
        if (count <= 0) return;
        if (count <= grain || threads_.empty()) {
            fn(0, count);
            return;
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            fn_ = &fn;
            count_ = count;
            grain_ = grain;
            next_.store(0);
            active_ = static_cast<int>(threads_.size());
            ++generation_;
        }
        wake_.notify_all();
        drain();
        std::unique_lock<std::mutex> lock(mutex_);
        done_.wait(lock, [this] { return active_ == 0; });
        fn_ = nullptr;
    }

private:
    void drain() {
        for (;;) {
            const int begin = next_.fetch_add(grain_);
            if (begin >= count_) return;
            (*fn_)(begin, std::min(count_, begin + grain_));
        }
    }
    void loop() {
        uint64_t seen = 0;
        for (;;) {
            {
                std::unique_lock<std::mutex> lock(mutex_);
                wake_.wait(lock, [&] { return stop_ || generation_ != seen; });
                if (stop_) return;
                seen = generation_;
            }
            drain();
            {
                std::lock_guard<std::mutex> lock(mutex_);
                --active_;
            }
            done_.notify_one();
        }
    }

    std::vector<std::thread> threads_;
    std::mutex mutex_;
    std::condition_variable wake_, done_;
    const std::function<void(int, int)>* fn_ = nullptr;
    std::atomic<int> next_{0};
    int count_ = 0, grain_ = 1, active_ = 0;
    uint64_t generation_ = 0;
    bool stop_ = false;
};

}  // namespace recon
