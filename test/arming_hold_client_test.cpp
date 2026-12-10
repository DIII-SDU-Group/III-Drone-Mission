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
        ArmingHoldClient::Scoped probe(client, "test/probe", "probe", 10s);
        return probe.placement().accepted;
    }));
    std::string owner;
    {
        ArmingHoldClient::Scoped hold(client, kOwner, "mission selection being applied", 10s);
        ASSERT_TRUE(hold.placement().accepted) << hold.placement().message;
        owner = hold.owner();
        EXPECT_EQ(owner.rfind(std::string(kOwner) + "/", 0), 0u) << owner;
        EXPECT_TRUE(held(owner));
    }
    EXPECT_TRUE(eventually([&]() { return !held(owner); }));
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

// Arming audit: overlapping operations never release each other's hold.
TEST_F(ArmingHoldClientTest, OverlappingOperationsHaveTheirOwnOwners) {
    startAuthority();
    ArmingHoldClient client("hold_client_test", "/test", fastOptions());
    ASSERT_TRUE(eventually([&]() { return client.Hold("test/probe", "probe").accepted; }));
    client.Release("test/probe");
    const auto first = client.Acquire(kOwner, "first selection", 10s);
    const auto second = client.Acquire(kOwner, "second selection", 10s);
    ASSERT_TRUE(first.placement.accepted && second.placement.accepted);
    EXPECT_NE(first.owner, second.owner);
    EXPECT_TRUE(held(first.owner) && held(second.owner));
    client.Release(first.owner);
    EXPECT_TRUE(eventually([&]() { return !held(first.owner); }));
    EXPECT_TRUE(held(second.owner));
    client.Release(second.owner);
}

// D7: an operation that never returns does not hold arming past its timeout.
TEST_F(ArmingHoldClientTest, AnOperationHoldEndsAtItsTimeout) {
    startAuthority();
    ArmingHoldClient client("hold_client_test", "/test", fastOptions());
    ASSERT_TRUE(eventually([&]() { return client.Hold("test/probe", "probe").accepted; }));
    client.Release("test/probe");
    const auto operation = client.Acquire(kOwner, "a hung selection", 1200ms);
    ASSERT_TRUE(operation.placement.accepted) << operation.placement.message;
    EXPECT_TRUE(held(operation.owner));
    // Released at 1.2 s (not merely left to its 1.5 s ttl and refreshed).
    EXPECT_TRUE(eventually([&]() { return !held(operation.owner); }, 4000ms));
    EXPECT_TRUE(client.Held().empty());
}

// An authority that is starting gets the reply window to offer its service.
TEST_F(ArmingHoldClientTest, AHoldWaitsForAnAuthorityThatIsStarting) {
    ArmingHoldClient client("hold_client_test", "/test", fastOptions());
    std::thread starter([this]() {
        std::this_thread::sleep_for(500ms);
        startAuthority();
    });
    const auto operation = client.Acquire(kOwner, "selection right after a boot", 10s);
    starter.join();
    EXPECT_TRUE(operation.placement.accepted) << operation.placement.message;
    client.Release(operation.owner);
}

// The fail-safe policy of a ground-only operation (mission selection).
TEST(ArmingHoldClientNodeTest, TheClientNodeKeepsItsOwnName) {
    // SIM rehearsal 2026-12-10: the mission executor's `__node:=` remap renamed
    // the hold client's node to mission_executor as well.
    const rclcpp::NodeOptions options = ArmingHoldClient::NodeOptions();
    EXPECT_FALSE(options.use_global_arguments());
    EXPECT_FALSE(options.start_parameter_services());
    EXPECT_FALSE(options.start_parameter_event_publisher());
}

TEST(ArmingHoldClientRefusalTest, OnlyAnAcceptedHoldLetsAGroundOnlyOperationRun) {
    ArmingHoldClient::Placement accepted;
    accepted.accepted = true;
    accepted.answered = true;
    EXPECT_EQ(ArmingHoldClient::RequiredHoldRefusal(accepted), "");

    ArmingHoldClient::Placement silent;
    silent.message = "III's arming authority did not answer within 1500 ms";
    EXPECT_EQ(ArmingHoldClient::RequiredHoldRefusal(silent), silent.message);

    ArmingHoldClient::Placement refused;
    refused.answered = true;
    refused.message = "owner must not be empty";
    EXPECT_NE(ArmingHoldClient::RequiredHoldRefusal(refused).find("refused the hold"), std::string::npos);

    EXPECT_NE(ArmingHoldClient::RequiredHoldRefusal(ArmingHoldClient::Placement{}), "");
}

}  // namespace
