#include <algorithm>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include <iii_drone_mission/behavior/condition_nodes/verify_gripper_closed_condition_node.hpp>
#include <iii_drone_mission/behavior/gripper_safety.hpp>
#include <rcutils/logging.h>
#include "ros_test_isolation.hpp"

using iii_drone::behavior::VerifyGripperClosedConditionNode;
using magnetic_charger_gripper_interfaces::msg::GripperStatus;

namespace {

// Captures formatted rcutils log lines for the scope of one test.
class ScopedLogCapture {
public:
    ScopedLogCapture() : previous_(rcutils_logging_get_output_handler()) {
        std::lock_guard<std::mutex> lock(mutex());
        entries().clear();
        rcutils_logging_set_output_handler(&ScopedLogCapture::handler);
    }
    ~ScopedLogCapture() { rcutils_logging_set_output_handler(previous_); }

    size_t count(int severity, const std::string & needle) const {
        std::lock_guard<std::mutex> lock(mutex());
        return static_cast<size_t>(std::count_if(entries().begin(), entries().end(),
            [severity, &needle](const auto & entry) {
                return entry.first == severity && entry.second.find(needle) != std::string::npos;
            }));
    }

private:
    static void handler(const rcutils_log_location_t *, int severity, const char *,
                        rcutils_time_point_value_t, const char * format, va_list * args) {
        va_list copy;
        va_copy(copy, *args);
        char buffer[4096];
        std::vsnprintf(buffer, sizeof(buffer), format, copy);
        va_end(copy);
        std::lock_guard<std::mutex> lock(mutex());
        entries().emplace_back(severity, buffer);
    }
    static std::mutex & mutex() { static std::mutex value; return value; }
    static std::vector<std::pair<int, std::string>> & entries() {
        static std::vector<std::pair<int, std::string>> value;
        return value;
    }
    rcutils_logging_output_handler_t previous_;
};

class VerifyGripperClosedTest : public ::testing::Test {
protected:
    void SetUp() override {
        iii_drone_test::IsolatedInit();
        node_ = std::make_shared<rclcpp::Node>("verify_gripper_closed_test");
        publisher_ = node_->create_publisher<GripperStatus>(
            "/payload/charger_gripper/gripper_status", rclcpp::QoS(rclcpp::KeepLast(1)).best_effort());
        BT::RosNodeParams params;
        params.nh = node_;
        params.default_port_value = "/payload/charger_gripper/gripper_status";
        BT::NodeConfig config;
        // The CLOSED window at its floor (2 frames over 1.5 s); the default
        // (one fresh CLOSED frame) has a test of its own.
        iii_drone::behavior::gripper_safety::LatchCriteria criteria;
        criteria.use_window = true;
        criteria.min_frames = 2;
        criteria.min_span_s = 1.5;
        iii_drone::behavior::gripper_safety::SetProcessLatchCriteria(criteria);
        condition_ = std::make_unique<VerifyGripperClosedConditionNode>("verify_gripper_closed", config, params);
    }

    void TearDown() override {
        condition_.reset();
        iii_drone::behavior::gripper_safety::SharedGripperBoard::Clear();
        publisher_.reset();
        node_.reset();
        rclcpp::shutdown();
    }

    // Publishes a board frame until the node has received it.
    void frame(uint8_t value) {
        GripperStatus message;
        message.gripper_status = value;
        const auto before = condition_->board_history().frames();
        const auto shared_before = sharedFrames();
        for (int attempt = 0; attempt < 50; ++attempt) {
            publisher_->publish(message);
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            rclcpp::spin_some(node_);
            if (condition_->board_history().frames() > before && sharedFrames() > shared_before) return;
        }
        FAIL() << "gripper status frame not received";
    }

    // CLOSED frames over 1.6 s: a confirmed latch with the floor criteria.
    void confirmedLatch() {
        for (int i = 0; i < 3; ++i) {
            if (i > 0) std::this_thread::sleep_for(std::chrono::milliseconds(800));
            frame(GripperStatus::GRIPPER_STATUS_CLOSED);
        }
    }

    rclcpp::Time now() { return node_->get_clock()->now(); }

    std::uint64_t sharedFrames() {
        return iii_drone::behavior::gripper_safety::SharedGripperBoard::For(node_, kTopic)->history().frames();
    }

    // A later check of the same process (Leave Cable), reusing or not.
    std::unique_ptr<VerifyGripperClosedConditionNode> laterCheck(bool reuse) {
        BT::RosNodeParams params;
        params.nh = node_;
        params.default_port_value = kTopic;
        BT::NodeConfig config;
        config.input_ports["reuse_confirmed_latch"] = reuse ? "true" : "false";
        return std::make_unique<VerifyGripperClosedConditionNode>("verify_gripper_latched_before_arming", config, params);
    }

    static constexpr const char * kTopic = "/payload/charger_gripper/gripper_status";

    rclcpp::Node::SharedPtr node_;
    rclcpp::Publisher<GripperStatus>::SharedPtr publisher_;
    std::unique_ptr<VerifyGripperClosedConditionNode> condition_;
};

}  // namespace

// The first tick of a fresh subscription has no sample yet and the tree
// retries the check: not a warning (2026-11-25 wind runs, one per landing retry).
TEST_F(VerifyGripperClosedTest, MissingFirstSampleFailsQuietly) {
    ScopedLogCapture logs;
    EXPECT_EQ(condition_->evaluate(now()), BT::NodeStatus::FAILURE);
    frame(GripperStatus::GRIPPER_STATUS_CLOSED);
    EXPECT_EQ(logs.count(RCUTILS_LOG_SEVERITY_WARN, "No gripper status"), 0U);
}

TEST_F(VerifyGripperClosedTest, StatusMissingForLongerIsReported) {
    ScopedLogCapture logs;
    EXPECT_EQ(condition_->evaluate(now()), BT::NodeStatus::FAILURE);
    std::this_thread::sleep_for(VerifyGripperClosedConditionNode::kMissingStatusWarnAfter + std::chrono::milliseconds(50));
    EXPECT_EQ(condition_->evaluate(now()), BT::NodeStatus::FAILURE);
    EXPECT_EQ(logs.count(RCUTILS_LOG_SEVERITY_WARN, "No gripper status message received for"), 1U);
}

TEST_F(VerifyGripperClosedTest, OpenGripperIsNotClosed) {
    frame(GripperStatus::GRIPPER_STATUS_OPEN);
    EXPECT_EQ(condition_->evaluate(now()), BT::NodeStatus::FAILURE);
}

// With cable_latch_use_closed_window one CLOSED frame is no latch.
TEST_F(VerifyGripperClosedTest, OneClosedFrameIsNotALatchWithTheWindow) {
    frame(GripperStatus::GRIPPER_STATUS_CLOSED);
    EXPECT_EQ(condition_->evaluate(now()), BT::NodeStatus::FAILURE);
}

// The default (spec 2026-12-11, A): the board's CLOSED flag only, the first
// fresh CLOSED frame confirms the latch; any OPEN frame after it is a loss,
// and the loss stays. The criteria are read at each new CLOSED run (runtime-editable).
TEST_F(VerifyGripperClosedTest, WithoutTheWindowTheFirstFreshClosedFrameIsALatch) {
    iii_drone::behavior::gripper_safety::SetProcessLatchCriteriaSource([]() {
        return iii_drone::behavior::gripper_safety::LatchCriteria{};
    });
    frame(GripperStatus::GRIPPER_STATUS_CLOSED);
    EXPECT_EQ(condition_->evaluate(now()), BT::NodeStatus::SUCCESS);
    frame(GripperStatus::GRIPPER_STATUS_OPEN);
    EXPECT_EQ(condition_->evaluate(now()), BT::NodeStatus::FAILURE);
    frame(GripperStatus::GRIPPER_STATUS_CLOSED);
    EXPECT_EQ(condition_->evaluate(now()), BT::NodeStatus::FAILURE) << "a loss after the confirmation stays";
    iii_drone::behavior::gripper_safety::SetProcessLatchCriteriaSource(nullptr);
}

// Reach Cable's outcome check (current_latch_only): a latch lost in an earlier
// attempt (the first-CLOSED rule makes a flicker a latch and its OPEN a loss)
// does not fail the latch of the latest attempt; the current run must still
// be confirmed and fresh.
TEST_F(VerifyGripperClosedTest, TheCurrentLatchOnlyIgnoresAnEarlierAttemptsLoss) {
    iii_drone::behavior::gripper_safety::SetProcessLatchCriteriaSource([]() {
        return iii_drone::behavior::gripper_safety::LatchCriteria{};
    });
    BT::RosNodeParams params;
    params.nh = node_;
    params.default_port_value = kTopic;
    BT::NodeConfig config;
    config.input_ports["current_latch_only"] = "true";
    VerifyGripperClosedConditionNode outcome("verify_gripper_latched_after_disarm", config, params);
    frame(GripperStatus::GRIPPER_STATUS_CLOSED);
    frame(GripperStatus::GRIPPER_STATUS_OPEN);  // the failed attempt's flicker
    EXPECT_EQ(outcome.evaluate(now()), BT::NodeStatus::FAILURE);
    EXPECT_EQ(condition_->evaluate(now()), BT::NodeStatus::FAILURE);
    frame(GripperStatus::GRIPPER_STATUS_CLOSED);  // the next attempt latches
    EXPECT_EQ(outcome.evaluate(now()), BT::NodeStatus::SUCCESS);
    EXPECT_EQ(condition_->evaluate(now()), BT::NodeStatus::FAILURE) << "without it the loss stays";
    EXPECT_EQ(outcome.evaluate(now() + rclcpp::Duration::from_seconds(2.6)), BT::NodeStatus::FAILURE) << "stale";
    iii_drone::behavior::gripper_safety::SetProcessLatchCriteriaSource(nullptr);
}

TEST_F(VerifyGripperClosedTest, AConfirmedRunIsALatch) {
    confirmedLatch();
    EXPECT_EQ(condition_->evaluate(now()), BT::NodeStatus::SUCCESS);
}

// A flicker (CLOSED, OPEN, CLOSED) is never a latch.
TEST_F(VerifyGripperClosedTest, AFlickerIsNotALatch) {
    frame(GripperStatus::GRIPPER_STATUS_CLOSED);
    std::this_thread::sleep_for(std::chrono::milliseconds(800));
    frame(GripperStatus::GRIPPER_STATUS_OPEN);
    std::this_thread::sleep_for(std::chrono::milliseconds(800));
    frame(GripperStatus::GRIPPER_STATUS_CLOSED);
    EXPECT_EQ(condition_->evaluate(now()), BT::NodeStatus::FAILURE);
}

// R2: a CLOSED frame the board stopped refreshing is unknown, never latched
// (the board reports at 1 Hz; 2.5 s covers two and a half periods).
TEST_F(VerifyGripperClosedTest, StaleClosedFrameIsNotLatched) {
    confirmedLatch();
    const rclcpp::Time received = now();
    EXPECT_EQ(condition_->evaluate(received + rclcpp::Duration::from_seconds(2.0)), BT::NodeStatus::SUCCESS);
    EXPECT_EQ(condition_->evaluate(received + rclcpp::Duration::from_seconds(2.6)), BT::NodeStatus::FAILURE);
}

// An OPEN frame after a confirmed latch is a latch loss, and it stays one:
// a later confirmed run is not accepted by the same node (no Land or disarm
// after a loss in the on-cable phase).
TEST_F(VerifyGripperClosedTest, ALossAfterConfirmationIsSticky) {
    confirmedLatch();
    EXPECT_EQ(condition_->evaluate(now()), BT::NodeStatus::SUCCESS);
    frame(GripperStatus::GRIPPER_STATUS_OPEN);
    EXPECT_EQ(condition_->evaluate(now()), BT::NodeStatus::FAILURE);
    confirmedLatch();
    EXPECT_EQ(condition_->evaluate(now()), BT::NodeStatus::FAILURE);
}

// The ROS tick path decides on the fresh frame, not the base class's message.
TEST_F(VerifyGripperClosedTest, TickIgnoresTheBaseClassMessage) {
    auto closed = std::make_shared<GripperStatus>();
    closed->gripper_status = GripperStatus::GRIPPER_STATUS_CLOSED;
    EXPECT_EQ(condition_->onTick(closed), BT::NodeStatus::FAILURE) << "no frame received yet";
    frame(GripperStatus::GRIPPER_STATUS_OPEN);
    EXPECT_EQ(condition_->onTick(closed), BT::NodeStatus::FAILURE);
}

// Leave Cable waited about 3 s on the cable re-counting a latch confirmed
// since the landing (2026-12-10). With reuse_confirmed_latch it is accepted
// at its first tick; without, the count starts with the check.
TEST_F(VerifyGripperClosedTest, LeaveCableReusesALatchConfirmedSinceTheLanding) {
    confirmedLatch();
    EXPECT_EQ(condition_->evaluate(now()), BT::NodeStatus::SUCCESS);
    auto reusing = laterCheck(true);
    auto counting = laterCheck(false);
    EXPECT_EQ(reusing->evaluate(now()), BT::NodeStatus::SUCCESS);
    EXPECT_EQ(counting->evaluate(now()), BT::NodeStatus::FAILURE);
}

// Reuse never accepts a stale status, and any OPEN frame since the check
// began refuses for good, a later confirmed run included.
TEST_F(VerifyGripperClosedTest, ReuseRefusesAStaleStatusAndAnyOpenSinceTheCheckBegan) {
    confirmedLatch();
    auto reusing = laterCheck(true);
    const rclcpp::Time received = now();
    EXPECT_EQ(reusing->evaluate(received + rclcpp::Duration::from_seconds(2.6)), BT::NodeStatus::FAILURE);
    EXPECT_EQ(reusing->evaluate(now()), BT::NodeStatus::SUCCESS);
    frame(GripperStatus::GRIPPER_STATUS_OPEN);
    EXPECT_EQ(reusing->evaluate(now()), BT::NodeStatus::FAILURE);
    confirmedLatch();
    EXPECT_EQ(reusing->evaluate(now()), BT::NodeStatus::FAILURE);
}

// A latch lost before the check began (the board went OPEN, then a new run
// is not yet confirmed) is not reused.
TEST_F(VerifyGripperClosedTest, ReuseNeedsTheLatchHeldNow) {
    confirmedLatch();
    frame(GripperStatus::GRIPPER_STATUS_OPEN);
    auto reusing = laterCheck(true);
    frame(GripperStatus::GRIPPER_STATUS_CLOSED);
    EXPECT_EQ(reusing->evaluate(now()), BT::NodeStatus::FAILURE);
}

// The tree re-checks at up to 10 Hz: the outcome is INFO once per change,
// not once per tick (9 lines/s at Leave Cable, 2026-12-10).
TEST_F(VerifyGripperClosedTest, TheOutcomeIsLoggedOncePerChange) {
    ScopedLogCapture logs;
    frame(GripperStatus::GRIPPER_STATUS_CLOSED);
    for (int tick = 0; tick < 5; ++tick) {
        EXPECT_EQ(condition_->evaluate(now()), BT::NodeStatus::FAILURE);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(800));
    frame(GripperStatus::GRIPPER_STATUS_CLOSED);
    std::this_thread::sleep_for(std::chrono::milliseconds(800));
    frame(GripperStatus::GRIPPER_STATUS_CLOSED);
    for (int tick = 0; tick < 5; ++tick) {
        EXPECT_EQ(condition_->evaluate(now()), BT::NodeStatus::SUCCESS);
    }
    EXPECT_EQ(logs.count(RCUTILS_LOG_SEVERITY_INFO, "gripper not latched"), 1U);
    EXPECT_EQ(logs.count(RCUTILS_LOG_SEVERITY_INFO, "gripper latched"), 1U);
}
