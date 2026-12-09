#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <limits>
#include <string>

#include <px4_ros2/components/events.hpp>

#include <iii_drone_mission/arming/arming_hold_registry.hpp>

using iii_drone::arming::ArmingHoldEventId;
using iii_drone::arming::ArmingHoldRegistry;
using namespace std::chrono_literals;

namespace {

const ArmingHoldRegistry::Clock::time_point kT0{std::chrono::seconds(1000)};

}  // namespace

TEST(ArmingHoldRegistry, NoHoldNothingActive) {
    ArmingHoldRegistry registry;
    EXPECT_FALSE(registry.AnyActive(kT0));
    EXPECT_TRUE(registry.Active(kT0).empty());
    EXPECT_TRUE(registry.ReportToPx4(kT0).empty());
}

TEST(ArmingHoldRegistry, HoldIsActiveUntilItsTtlEnds) {
    ArmingHoldRegistry registry;
    const auto result = registry.Hold("system_daemon/px4_log_download", "PX4 log download running", 10.0, kT0);
    ASSERT_TRUE(result.accepted) << result.message;
    EXPECT_DOUBLE_EQ(result.ttl_s, 10.0);
    EXPECT_TRUE(result.changed);
    EXPECT_TRUE(registry.AnyActive(kT0 + 9999ms));
    EXPECT_FALSE(registry.AnyActive(kT0 + 10s));
    const auto active = registry.Active(kT0 + 5s);
    ASSERT_EQ(active.size(), 1U);
    EXPECT_EQ(active[0].owner, "system_daemon/px4_log_download");
    EXPECT_EQ(active[0].reason, "PX4 log download running");
}

TEST(ArmingHoldRegistry, RefreshExtendsTheHoldAndKeepsItsAge) {
    ArmingHoldRegistry registry;
    ASSERT_TRUE(registry.Hold("owner", "reason", 10.0, kT0).accepted);
    for (int i = 1; i <= 10; ++i) {
        const auto refresh = registry.Hold("owner", "reason", 10.0, kT0 + i * 3s);
        ASSERT_TRUE(refresh.accepted);
        EXPECT_FALSE(refresh.changed);
    }
    // Refreshed at 30 s: active until 40 s.
    EXPECT_TRUE(registry.AnyActive(kT0 + 39s));
    EXPECT_FALSE(registry.AnyActive(kT0 + 40s));
    const auto active = registry.Active(kT0 + 39s);
    ASSERT_EQ(active.size(), 1U);
    EXPECT_EQ(active[0].placed_at, kT0);
}

TEST(ArmingHoldRegistry, ARefreshMayChangeTheReason) {
    ArmingHoldRegistry registry;
    ASSERT_TRUE(registry.Hold("runtime/clock", "onboard clock is not settled: offset 4 s", 10.0, kT0).accepted);
    const auto refresh = registry.Hold("runtime/clock", "onboard clock is not settled: offset 1 s", 10.0, kT0 + 1s);
    ASSERT_TRUE(refresh.accepted);
    EXPECT_TRUE(refresh.changed);
    EXPECT_EQ(registry.Active(kT0 + 1s)[0].reason, "onboard clock is not settled: offset 1 s");
}

TEST(ArmingHoldRegistry, ExpireRemovesAndReturnsHoldsNotRefreshed) {
    ArmingHoldRegistry registry;
    ASSERT_TRUE(registry.Hold("dead", "owner died", 2.0, kT0).accepted);
    ASSERT_TRUE(registry.Hold("alive", "owner refreshes", 2.0, kT0).accepted);
    ASSERT_TRUE(registry.Hold("alive", "owner refreshes", 2.0, kT0 + 1500ms).accepted);
    const auto gone = registry.Expire(kT0 + 2s);
    ASSERT_EQ(gone.size(), 1U);
    EXPECT_EQ(gone[0].owner, "dead");
    const auto active = registry.Active(kT0 + 2s);
    ASSERT_EQ(active.size(), 1U);
    EXPECT_EQ(active[0].owner, "alive");
    EXPECT_TRUE(registry.Expire(kT0 + 2s).empty());
}

TEST(ArmingHoldRegistry, AnExpiredHoldHeldAgainIsNew) {
    ArmingHoldRegistry registry;
    ASSERT_TRUE(registry.Hold("owner", "reason", 1.0, kT0).accepted);
    ASSERT_EQ(registry.ReportToPx4(kT0).size(), 1U);
    const auto again = registry.Hold("owner", "reason", 1.0, kT0 + 5s);
    ASSERT_TRUE(again.accepted);
    EXPECT_TRUE(again.changed);
    const auto active = registry.Active(kT0 + 5s);
    ASSERT_EQ(active.size(), 1U);
    EXPECT_EQ(active[0].placed_at, kT0 + 5s);
    EXPECT_FALSE(active[0].reported_to_px4);
}

TEST(ArmingHoldRegistry, ReleaseEndsTheHoldAtOnce) {
    ArmingHoldRegistry registry;
    ASSERT_TRUE(registry.Hold("owner", "reason", 30.0, kT0).accepted);
    EXPECT_TRUE(registry.Release("owner", kT0 + 1s));
    EXPECT_FALSE(registry.AnyActive(kT0 + 1s));
    EXPECT_FALSE(registry.Release("owner", kT0 + 1s));
    EXPECT_FALSE(registry.Release("never", kT0 + 1s));
}

TEST(ArmingHoldRegistry, MultipleOwnersHoldIndependently) {
    ArmingHoldRegistry registry;
    ASSERT_TRUE(registry.Hold("system_daemon/lifecycle", "III system start running", 10.0, kT0).accepted);
    ASSERT_TRUE(registry.Hold("runtime/custom_operation_selected", "Custom Operation is still selected", 10.0,
                              kT0 + 1s).accepted);
    ASSERT_TRUE(registry.Hold("system_daemon/px4_log_download", "PX4 log download running", 10.0,
                              kT0 + 2s).accepted);
    auto active = registry.Active(kT0 + 2s);
    ASSERT_EQ(active.size(), 3U);
    // Oldest first.
    EXPECT_EQ(active[0].owner, "system_daemon/lifecycle");
    EXPECT_EQ(active[1].owner, "runtime/custom_operation_selected");
    EXPECT_EQ(active[2].owner, "system_daemon/px4_log_download");

    // One owner's release leaves the others.
    EXPECT_TRUE(registry.Release("system_daemon/lifecycle", kT0 + 3s));
    active = registry.Active(kT0 + 3s);
    ASSERT_EQ(active.size(), 2U);
    EXPECT_TRUE(registry.AnyActive(kT0 + 3s));
}

TEST(ArmingHoldRegistry, ReportToPx4MarksTheHoldsReportedAndTheirReasons) {
    ArmingHoldRegistry registry;
    ASSERT_TRUE(registry.Hold("a", "first reason", 10.0, kT0).accepted);
    ASSERT_TRUE(registry.Hold("b", "second reason", 10.0, kT0 + 1s).accepted);
    EXPECT_FALSE(registry.Active(kT0 + 1s)[0].reported_to_px4);
    const auto reported = registry.ReportToPx4(kT0 + 1s);
    ASSERT_EQ(reported.size(), 2U);
    EXPECT_EQ(reported[0].reason, "first reason");
    EXPECT_EQ(reported[1].reason, "second reason");
    for (const auto & entry : registry.Active(kT0 + 1s)) {
        EXPECT_TRUE(entry.reported_to_px4);
    }
    // A refresh keeps it reported; a hold placed later is not until the next report.
    ASSERT_TRUE(registry.Hold("a", "first reason", 10.0, kT0 + 2s).accepted);
    ASSERT_TRUE(registry.Hold("c", "third reason", 10.0, kT0 + 2s).accepted);
    auto active = registry.Active(kT0 + 2s);
    ASSERT_EQ(active.size(), 3U);
    EXPECT_TRUE(active[0].reported_to_px4);
    EXPECT_FALSE(active[2].reported_to_px4);
    // A lost PX4 registration forgets every report.
    registry.ClearReported();
    for (const auto & entry : registry.Active(kT0 + 2s)) {
        EXPECT_FALSE(entry.reported_to_px4);
    }
}

TEST(ArmingHoldRegistry, TheTtlIsBounded) {
    ArmingHoldRegistry registry;
    const auto result = registry.Hold("greedy", "forever", 3600.0, kT0);
    ASSERT_TRUE(result.accepted);
    EXPECT_DOUBLE_EQ(result.ttl_s, ArmingHoldRegistry::kMaxTtlSeconds);
    EXPECT_NE(result.message.find("the most"), std::string::npos);
    EXPECT_TRUE(registry.AnyActive(kT0 + 29s));
    EXPECT_FALSE(registry.AnyActive(kT0 + 30s));
}

TEST(ArmingHoldRegistry, InvalidHoldsAreRefused) {
    ArmingHoldRegistry registry;
    EXPECT_FALSE(registry.Hold("", "reason", 10.0, kT0).accepted);
    EXPECT_FALSE(registry.Hold("owner", "", 10.0, kT0).accepted);
    EXPECT_FALSE(registry.Hold(std::string(65, 'o'), "reason", 10.0, kT0).accepted);
    EXPECT_FALSE(registry.Hold("owner", std::string(161, 'r'), 10.0, kT0).accepted);
    EXPECT_FALSE(registry.Hold("owner\n", "reason", 10.0, kT0).accepted);
    EXPECT_FALSE(registry.Hold("owner", "reason", 0.0, kT0).accepted);
    EXPECT_FALSE(registry.Hold("owner", "reason", -1.0, kT0).accepted);
    EXPECT_FALSE(registry.Hold("owner", "reason", std::nan(""), kT0).accepted);
    EXPECT_FALSE(registry.Hold("owner", "reason", std::numeric_limits<double>::infinity(), kT0).accepted);
    EXPECT_FALSE(registry.AnyActive(kT0));
}

TEST(ArmingHoldRegistry, TheNumberOfOwnersIsBounded) {
    ArmingHoldRegistry registry;
    for (std::size_t i = 0; i < ArmingHoldRegistry::kMaxHolds; ++i) {
        ASSERT_TRUE(registry.Hold("owner" + std::to_string(i), "reason", 10.0, kT0).accepted);
    }
    EXPECT_FALSE(registry.Hold("one_more", "reason", 10.0, kT0).accepted);
    // An existing owner still refreshes; an expired slot frees room.
    EXPECT_TRUE(registry.Hold("owner0", "reason", 10.0, kT0 + 1s).accepted);
    EXPECT_TRUE(registry.Hold("one_more", "reason", 10.0, kT0 + 10s).accepted);
}

TEST(ArmingHoldEventId, IsPx4sIdOfTheOwnersEventName) {
    EXPECT_EQ(ArmingHoldEventId("px4_log_download"), px4_ros2::events::ID("iii_arming_hold_px4_log_download"));
    EXPECT_EQ(
        ArmingHoldEventId("system_daemon/px4_log_download"),
        px4_ros2::events::ID("iii_arming_hold_system_daemon_px4_log_download")
    );
    EXPECT_NE(ArmingHoldEventId("a"), ArmingHoldEventId("b"));
}
