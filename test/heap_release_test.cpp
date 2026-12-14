// The heap release after a mission selection (docs/mission-and-behavior-layer.md,
// "Mission selection"; N93, soak-4b S022). glibc gives each thread its own
// arena and keeps what a thread frees for that thread: a burst of allocations
// on each of several long-lived threads (the executor's threads, one per CPU,
// each taking a selection in turn) leaves that much free memory resident per
// thread when one small block stays allocated above it. ReleaseFreeHeap()
// returns it to the system.

#include <gtest/gtest.h>

#include <condition_variable>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <thread>
#include <vector>

#include <iii_drone_mission/mission/heap_release.hpp>

namespace mission = iii_drone::mission;

namespace {

constexpr int kThreads = 6;
constexpr std::size_t kBlock = 32 * 1024;   // below glibc's mmap threshold: from the arena
constexpr int kBlocks = 320;                // 10 MB per thread, about one selection's worth

// Each thread in turn allocates and touches kBlocks blocks, keeps one small
// block allocated after them and frees the burst; the threads stay alive (their
// arenas stay attached) until every one has done so.
struct Bursts {
    std::mutex mutex;
    std::condition_variable cv;
    int turn = 0;
    bool release = false;
    std::vector<void *> keep;

    void run(int index) {
        std::unique_lock<std::mutex> lock(mutex);
        cv.wait(lock, [&] { return turn == index; });
        std::vector<void *> burst;
        burst.reserve(kBlocks);
        for (int i = 0; i < kBlocks; ++i) {
            void * block = std::malloc(kBlock);
            std::memset(block, 0x5a, kBlock);
            burst.push_back(block);
        }
        keep.push_back(std::malloc(64));   // a live block above the freed burst
        for (void * block : burst) {
            std::free(block);
        }
        ++turn;
        cv.notify_all();
        cv.wait(lock, [&] { return release; });
    }
};

}  // namespace

TEST(HeapRelease, ReadsResidentAndAllocatorFigures) {
    const auto usage = mission::ReadHeapUsage();
    EXPECT_GT(usage.resident_mb, 1.0);
    EXPECT_GE(usage.in_use_mb, 0.0);
    EXPECT_GE(usage.free_mb, 0.0);
}

TEST(HeapRelease, ReturnsWhatTheThreadsFreedAndKeepsWhatIsInUse) {
    // Start from a released heap so only this test's bursts are measured.
    mission::ReleaseFreeHeap();
    const auto baseline = mission::ReadHeapUsage();

    Bursts bursts;
    std::vector<std::thread> threads;
    for (int i = 0; i < kThreads; ++i) {
        threads.emplace_back([&bursts, i] { bursts.run(i); });
    }
    {
        std::unique_lock<std::mutex> lock(bursts.mutex);
        bursts.cv.wait(lock, [&] { return bursts.turn == kThreads; });
    }
    const double burst_mb = kThreads * kBlocks * static_cast<double>(kBlock) / (1024.0 * 1024.0);

    // The freed bursts stay resident, free inside the allocator.
    const auto retained = mission::ReadHeapUsage();
    EXPECT_GT(retained.resident_mb - baseline.resident_mb, 0.6 * burst_mb)
        << "resident " << baseline.resident_mb << " -> " << retained.resident_mb << " MB";
    EXPECT_GT(retained.free_mb - baseline.free_mb, 0.6 * burst_mb);
    EXPECT_LT(retained.in_use_mb - baseline.in_use_mb, 0.1 * burst_mb);

    const auto release = mission::ReleaseFreeHeap();
    EXPECT_GT(release.before.resident_mb - release.after.resident_mb, 0.6 * burst_mb)
        << mission::DescribeHeapRelease(release);
    EXPECT_LT(release.after.resident_mb - baseline.resident_mb, 0.3 * burst_mb)
        << mission::DescribeHeapRelease(release);
    // What is in use stays.
    EXPECT_NEAR(release.after.in_use_mb, release.before.in_use_mb, 1.0);
    EXPECT_LT(release.seconds, 1.0);
    EXPECT_NE(mission::DescribeHeapRelease(release).find("MB of free heap returned"), std::string::npos);

    {
        std::lock_guard<std::mutex> lock(bursts.mutex);
        bursts.release = true;
    }
    bursts.cv.notify_all();
    for (auto & thread : threads) {
        thread.join();
    }
    for (void * block : bursts.keep) {
        std::free(block);
    }
}
