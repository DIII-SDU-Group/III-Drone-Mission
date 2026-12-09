// The C++ hold client against III's arming authority over real ROS: a hold is
// placed and answered, refreshed beyond its ttl, released, scoped, sent again
// after an authority restart, and reported when no authority answers.

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>

#include <iii_drone_mission/arming/arming_authority.hpp>
#include <iii_drone_mission/arming/arming_hold_client.hpp>

#include "ros_test_isolation.hpp"

using iii_drone::arming::ArmingAuthority;
using iii_drone::arming::ArmingHoldClient;
using namespace std::chrono_literals;

namespace {

constexpr const char * kOwner = "mission_executor/mission_selection";

class ArmingHoldClientTest : public ::testing::Test {
protected:
    static void SetUpTestSuite() { iii_drone_test::IsolatedInit(); }
    static void TearDownTestSuite() { rclcpp::shutdown(); }

    void TearDown() override { stopAuthority(); }

    void startAuthority() {
        authority_node_ = std::make_shared<rclcpp::Node>("arming_authority", "/arming_authority");
        ArmingAuthority::Options options;
        options.register_with_px4 = false;
        authority_ = std::make_unique<ArmingAuthority>(authority_node_, options);
        executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
        executor_->add_node(authority_node_);
        spinning_ = true;
        spin_thread_ = std::thread([this]() {
            while (spinning_) {
                executor_->spin_some(50ms);
                std::this_thread::sleep_for(5ms);
            }
        });
        authority_->Start();
    }

    void stopAuthority() {
        if (authority_) authority_->Stop();
        spinning_ = false;
        if (spin_thread_.joinable()) spin_thread_.join();
        if (executor_ && authority_node_) executor_->remove_node(authority_node_);
        authority_.reset();
        executor_.reset();
        authority_node_.reset();
    }

    bool held(const std::string & owner) {
        for (const auto & hold : authority_->registry().Active(ArmingAuthority::Clock::now())) {
            if (hold.owner == owner) return true;
        }
        return false;
    }

    static bool eventually(const std::function<bool()> & condition, std::chrono::milliseconds timeout = 5000ms) {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (std::chrono::steady_clock::now() < deadline) {
            if (condition()) return true;
            std::this_thread::sleep_for(20ms);
        }
        return condition();
    }

    static ArmingHoldClient::Options fastOptions() {
        ArmingHoldClient::Options options;
        options.ttl_s = 1.5;
        options.refresh = 400ms;
        options.reply_timeout = 3000ms;
        return options;
    }

    rclcpp::Node::SharedPtr authority_node_;
    std::unique_ptr<ArmingAuthority> authority_;
    std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
    std::atomic<bool> spinning_{false};
    std::thread spin_thread_;
};

TEST_F(ArmingHoldClientTest, HoldIsAnsweredRefreshedBeyondItsTtlAndReleased) {
    startAuthority();
    ArmingHoldClient client("hold_client_test", "/test", fastOptions());
    ASSERT_TRUE(eventually([&]() {
        return client.Hold(kOwner, "mission selection being applied").accepted;
    }));
    EXPECT_TRUE(held(kOwner));

    // Three ttls later the hold is still active: the client refreshed it.
    std::this_thread::sleep_for(4500ms);
    EXPECT_TRUE(held(kOwner));

    client.Release(kOwner);
    EXPECT_TRUE(eventually([&]() { return !held(kOwner); }));
    EXPECT_TRUE(client.Held().empty());
}

TEST_F(ArmingHoldClientTest, ScopedHoldIsReleasedAtTheEndOfItsScope) {
    startAuthority();
    ArmingHoldClient client("hold_client_test", "/test", fastOptions());
    ASSERT_TRUE(eventually([&]() {
        ArmingHoldClient::Scoped probe(client, "test/probe", "probe");
        return probe.placement().accepted;
    }));
    {
        ArmingHoldClient::Scoped hold(client, kOwner, "mission selection being applied");
        ASSERT_TRUE(hold.placement().accepted) << hold.placement().message;
        EXPECT_TRUE(held(kOwner));
    }
    EXPECT_TRUE(eventually([&]() { return !held(kOwner); }));
}

TEST_F(ArmingHoldClientTest, NoAuthorityIsReportedAndTheHoldIsSentOnceItIsBack) {
    ArmingHoldClient client("hold_client_test", "/test", fastOptions());
    const auto started = std::chrono::steady_clock::now();
    const auto placement = client.Hold(kOwner, "mission selection being applied");
    EXPECT_FALSE(placement.accepted);
    EXPECT_FALSE(placement.answered);
    EXPECT_NE(placement.message.find("arming authority"), std::string::npos) << placement.message;
    EXPECT_LT(std::chrono::steady_clock::now() - started, 3500ms);

    // The authority starts (or restarts): the refresh places the wanted hold.
    startAuthority();
    EXPECT_TRUE(eventually([&]() { return held(kOwner); }, 8000ms));

    // An authority restart loses its holds; the client sends it again.
    stopAuthority();
    startAuthority();
    EXPECT_TRUE(eventually([&]() { return held(kOwner); }, 8000ms));
    client.Release(kOwner);
    EXPECT_TRUE(eventually([&]() { return !held(kOwner); }));
}

}  // namespace
