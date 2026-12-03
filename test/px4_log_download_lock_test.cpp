#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <thread>
#include <vector>

#include <iii_drone_mission/px4/px4_log_download_arming_check.hpp>

using iii_drone::px4::Px4LogDownloadLock;
using namespace std::chrono_literals;

namespace {

const Px4LogDownloadLock::Clock::time_point kT0{std::chrono::seconds(1000)};

}  // namespace

TEST(Px4LogDownloadLock, NoAnnouncementHoldsNoLock) {
    Px4LogDownloadLock lock;
    EXPECT_EQ(lock.ActiveToken(kT0), 0U);
    EXPECT_EQ(lock.LatestToken(), 0U);
}

TEST(Px4LogDownloadLock, AnnouncedTokenHoldsTheLockWhileFresh) {
    Px4LogDownloadLock lock;
    lock.Update(7, kT0);
    EXPECT_EQ(lock.ActiveToken(kT0), 7U);
    EXPECT_EQ(lock.ActiveToken(kT0 + 500ms), 7U);
    EXPECT_EQ(lock.ActiveToken(kT0 + Px4LogDownloadLock::kStaleAfter), 7U);
}

TEST(Px4LogDownloadLock, ZeroReleasesTheLock) {
    Px4LogDownloadLock lock;
    lock.Update(7, kT0);
    lock.Update(0, kT0 + 500ms);
    EXPECT_EQ(lock.ActiveToken(kT0 + 600ms), 0U);
    EXPECT_EQ(lock.LatestToken(), 0U);
}

TEST(Px4LogDownloadLock, UnrefreshedLockGoesStaleAfterThreeSeconds) {
    Px4LogDownloadLock lock;
    lock.Update(7, kT0);
    EXPECT_EQ(lock.ActiveToken(kT0 + 3s + 1ms), 0U);
    EXPECT_EQ(lock.ActiveToken(kT0 + 1h), 0U);
    // The stale token is still known, e.g. for logging.
    EXPECT_EQ(lock.LatestToken(), 7U);
}

TEST(Px4LogDownloadLock, RefreshKeepsTheLockFresh) {
    Px4LogDownloadLock lock;
    for (int i = 0; i <= 20; ++i) {
        lock.Update(7, kT0 + i * 500ms);
    }
    EXPECT_EQ(lock.ActiveToken(kT0 + 10s + 2s), 7U);
    EXPECT_EQ(lock.ActiveToken(kT0 + 10s + 3s + 1ms), 0U);
}

TEST(Px4LogDownloadLock, NewTokenReplacesTheOldOne) {
    Px4LogDownloadLock lock;
    lock.Update(7, kT0);
    lock.Update(8, kT0 + 500ms);
    EXPECT_EQ(lock.ActiveToken(kT0 + 1s), 8U);
}

TEST(Px4LogDownloadLock, StaleLockComesBackWhenRefreshed) {
    Px4LogDownloadLock lock;
    lock.Update(7, kT0);
    ASSERT_EQ(lock.ActiveToken(kT0 + 5s), 0U);
    lock.Update(7, kT0 + 5s);
    EXPECT_EQ(lock.ActiveToken(kT0 + 5s + 100ms), 7U);
}

TEST(Px4LogDownloadLock, ConcurrentUpdatesAndReadsSeeOnlyAnnouncedTokens) {
    Px4LogDownloadLock lock;
    std::atomic<bool> stop{false};
    std::atomic<bool> unexpected{false};

    std::thread writer([&] {
        for (uint32_t i = 0; i < 20000; ++i) {
            lock.Update((i % 2 == 0) ? 0U : 42U, Px4LogDownloadLock::Clock::now());
        }
        stop = true;
    });
    std::vector<std::thread> readers;
    for (int r = 0; r < 3; ++r) {
        readers.emplace_back([&] {
            while (!stop) {
                const uint32_t token = lock.ActiveToken(Px4LogDownloadLock::Clock::now());
                if (token != 0U && token != 42U) {
                    unexpected = true;
                }
            }
        });
    }
    writer.join();
    for (auto & reader : readers) {
        reader.join();
    }
    EXPECT_FALSE(unexpected);
}
