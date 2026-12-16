#include <gtest/gtest.h>

#include <chrono>

#include <iii_drone_mission/px4/mode_registration_watchdog.hpp>

using iii_drone::px4::ModeRegistrationWatchdog;
using namespace std::chrono_literals;

namespace {

ModeRegistrationWatchdog::Observation Observe(
    ModeRegistrationWatchdog::Clock::time_point now,
    uint32_t mask,
    bool armed = false,
    bool refused = false
) {
    ModeRegistrationWatchdog::Observation observation;
    observation.now = now;
    observation.status_fresh = true;
    observation.armed = armed;
    observation.valid_nav_states_mask = mask;
    observation.registered_modes = {{"inspection_demo", 24}, {"cable_charging", 23}, {"III Mission", 27}};
    observation.owned_mode_refused = refused;
    return observation;
}

constexpr uint32_t kAll = (1u << 23) | (1u << 24) | (1u << 27) | 0x7u;
constexpr uint32_t kOwnedRemoved = kAll & ~(1u << 24);

}  // namespace

TEST(ModeRegistrationWatchdog, QuietWhileEveryModeIsOffered) {
    ModeRegistrationWatchdog watchdog;
    const auto t0 = ModeRegistrationWatchdog::Clock::now();
    for (int i = 0; i < 100; ++i) {
        EXPECT_EQ(watchdog.Evaluate(Observe(t0 + i * 1s, kAll)).action, ModeRegistrationWatchdog::Action::None);
    }
}

TEST(ModeRegistrationWatchdog, NoJudgementWithoutAFreshStatus) {
    ModeRegistrationWatchdog watchdog;
    const auto t0 = ModeRegistrationWatchdog::Clock::now();
    auto observation = Observe(t0, 0u);
    observation.status_fresh = false;
    EXPECT_EQ(watchdog.Evaluate(observation).action, ModeRegistrationWatchdog::Action::None);
    observation.now = t0 + 10s;
    EXPECT_EQ(watchdog.Evaluate(observation).action, ModeRegistrationWatchdog::Action::None);
}

TEST(ModeRegistrationWatchdog, ReRegistersAModeMissingForTwoSecondsWhileDisarmed) {
    ModeRegistrationWatchdog watchdog;
    const auto t0 = ModeRegistrationWatchdog::Clock::now();
    EXPECT_EQ(watchdog.Evaluate(Observe(t0, kOwnedRemoved)).action, ModeRegistrationWatchdog::Action::None);
    EXPECT_EQ(watchdog.Evaluate(Observe(t0 + 1s, kOwnedRemoved)).action, ModeRegistrationWatchdog::Action::None);
    const auto decision = watchdog.Evaluate(Observe(t0 + 2s, kOwnedRemoved));
    EXPECT_EQ(decision.action, ModeRegistrationWatchdog::Action::ReRegister);
    EXPECT_NE(decision.reason.find("inspection_demo (nav_state 24)"), std::string::npos);
    EXPECT_EQ(watchdog.attempts(), 1);
}

TEST(ModeRegistrationWatchdog, AShortGapIsNotARemoval) {
    ModeRegistrationWatchdog watchdog;
    const auto t0 = ModeRegistrationWatchdog::Clock::now();
    EXPECT_EQ(watchdog.Evaluate(Observe(t0, kOwnedRemoved)).action, ModeRegistrationWatchdog::Action::None);
    EXPECT_EQ(watchdog.Evaluate(Observe(t0 + 1s, kAll)).action, ModeRegistrationWatchdog::Action::None);
    EXPECT_EQ(watchdog.Evaluate(Observe(t0 + 2s, kOwnedRemoved)).action, ModeRegistrationWatchdog::Action::None);
    EXPECT_EQ(watchdog.Evaluate(Observe(t0 + 3s, kOwnedRemoved)).action, ModeRegistrationWatchdog::Action::None);
}

TEST(ModeRegistrationWatchdog, ArmedDefersOnceThenReRegistersAfterTheDisarm) {
    ModeRegistrationWatchdog watchdog;
    const auto t0 = ModeRegistrationWatchdog::Clock::now();
    // PX4 refused III Mission's requests in the air.
    const auto deferred = watchdog.Evaluate(Observe(t0, kAll, true, true));
    EXPECT_EQ(deferred.action, ModeRegistrationWatchdog::Action::Deferred);
    EXPECT_NE(deferred.reason.find("refused"), std::string::npos);
    EXPECT_EQ(watchdog.Evaluate(Observe(t0 + 1s, kAll, true, true)).action, ModeRegistrationWatchdog::Action::None);
    EXPECT_EQ(watchdog.attempts(), 0);
    // Landed and disarmed: registered anew at once.
    EXPECT_EQ(watchdog.Evaluate(Observe(t0 + 30s, kAll, false, true)).action,
              ModeRegistrationWatchdog::Action::ReRegister);
}

TEST(ModeRegistrationWatchdog, AtMostTwoAttemptsBackedOffThenGivesUpOnce) {
    ModeRegistrationWatchdog watchdog;
    const auto t0 = ModeRegistrationWatchdog::Clock::now();
    watchdog.Evaluate(Observe(t0, kOwnedRemoved));
    EXPECT_EQ(watchdog.Evaluate(Observe(t0 + 2s, kOwnedRemoved)).action, ModeRegistrationWatchdog::Action::ReRegister);
    // Still missing: the backoff holds the second attempt.
    for (int s = 3; s < 7; ++s) {
        EXPECT_EQ(watchdog.Evaluate(Observe(t0 + s * 1s, kOwnedRemoved)).action, ModeRegistrationWatchdog::Action::None)
            << s;
    }
    EXPECT_EQ(watchdog.Evaluate(Observe(t0 + 7s, kOwnedRemoved)).action, ModeRegistrationWatchdog::Action::ReRegister);
    EXPECT_EQ(watchdog.attempts(), 2);
    EXPECT_EQ(watchdog.Evaluate(Observe(t0 + 9s, kOwnedRemoved)).action, ModeRegistrationWatchdog::Action::None);
    EXPECT_EQ(watchdog.Evaluate(Observe(t0 + 13s, kOwnedRemoved)).action, ModeRegistrationWatchdog::Action::GaveUp);
    for (int s = 14; s < 40; ++s) {
        EXPECT_EQ(watchdog.Evaluate(Observe(t0 + s * 1s, kOwnedRemoved)).action, ModeRegistrationWatchdog::Action::None);
    }
}

TEST(ModeRegistrationWatchdog, BudgetReturnsAfterAMinuteHealthyAndOnReset) {
    ModeRegistrationWatchdog watchdog;
    const auto t0 = ModeRegistrationWatchdog::Clock::now();
    watchdog.Evaluate(Observe(t0, kOwnedRemoved));
    ASSERT_EQ(watchdog.Evaluate(Observe(t0 + 2s, kOwnedRemoved)).action, ModeRegistrationWatchdog::Action::ReRegister);
    watchdog.Evaluate(Observe(t0 + 3s, kAll));
    watchdog.Evaluate(Observe(t0 + 30s, kAll));
    EXPECT_EQ(watchdog.attempts(), 1);
    watchdog.Evaluate(Observe(t0 + 64s, kAll));
    EXPECT_EQ(watchdog.attempts(), 0);
    watchdog.Evaluate(Observe(t0 + 70s, kOwnedRemoved));
    ASSERT_EQ(watchdog.Evaluate(Observe(t0 + 72s, kOwnedRemoved)).action, ModeRegistrationWatchdog::Action::ReRegister);
    watchdog.Reset();
    EXPECT_EQ(watchdog.attempts(), 0);
}
