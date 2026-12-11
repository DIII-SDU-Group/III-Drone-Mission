/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <iii_drone_mission/behavior/condition_nodes/verify_gripper_closed_condition_node.hpp>
#include <iii_drone_mission/mission/fault_injector.hpp>

using namespace iii_drone::behavior;
using namespace BT;

/*****************************************************************************/
// Implementation
/*****************************************************************************/

namespace {
// The tree retries the check at up to 10 Hz: a repeating log is throttled.
rclcpp::Clock & LogThrottleClock() {
    static rclcpp::Clock clock(RCL_STEADY_TIME);
    return clock;
}
}  // namespace

VerifyGripperClosedConditionNode::VerifyGripperClosedConditionNode(
    const std::string & name,
    const NodeConfig & conf,
    const RosNodeParams & params
) : RosTopicSubNode<magnetic_charger_gripper_interfaces::msg::GripperStatus>(
        name,
        conf,
        params,
        rclcpp::QoS(rclcpp::KeepLast(1)).best_effort()
),  node_ptr_(params.nh.lock()),
    board_(*node_ptr_, params.default_port_value),
    shared_board_(gripper_safety::SharedGripperBoard::For(node_ptr_, params.default_port_value)),
    shared_losses_at_start_(shared_board_->history().Losses()) { }

NodeStatus VerifyGripperClosedConditionNode::onTick(const std::shared_ptr<magnetic_charger_gripper_interfaces::msg::GripperStatus> &) {
    return evaluate(node_ptr_->get_clock()->now());
}

void VerifyGripperClosedConditionNode::report(bool latched, const std::string & detail) {
    // Leave Cable re-checked the latch at 10 Hz with an INFO line each time
    // (2026-12-10): a change of the outcome is INFO, the rest DEBUG.
    if (!last_latched_ || *last_latched_ != latched) {
        last_latched_ = latched;
        RCLCPP_INFO(  // log: edge last_latched_
            node_ptr_->get_logger(), "VerifyGripperClosedConditionNode: %s: gripper %s: %s",
            name().c_str(), latched ? "latched" : "not latched", detail.c_str());
    } else {
        RCLCPP_DEBUG(
            node_ptr_->get_logger(), "VerifyGripperClosedConditionNode: %s: gripper %s: %s",
            name().c_str(), latched ? "latched" : "not latched", detail.c_str());
    }
}

NodeStatus VerifyGripperClosedConditionNode::evaluate(const rclcpp::Time & now) {

    // The board reports at 1 Hz without a stamp: only a frame received at
    // most gripper_safety::kBoardStatusMaxAgeS ago counts, and one CLOSED
    // frame is never a latch (2026-12-08). The base class's
    // last message may be one the shared subscription has held for a long
    // time; it is not used.
    const auto board = board_.history();

    // Leave Cable: a latch the process-wide board confirmed before this check
    // began (since the landing) and that has been held since, with no OPEN
    // frame and no silent board in between, and fresh now.
    bool reuse = false;
    getInput("reuse_confirmed_latch", reuse);
    std::optional<gripper_safety::GripperBoardHistory> shared;
    if (reuse && shared_board_) {
        shared = shared_board_->history();
    }
    const bool shared_held = shared && shared->Latched(now) && shared->Losses() == shared_losses_at_start_;

    if (!board.HasFrame() && !shared_held) {
        // Expected on the first tick of a fresh subscription; the tree
        // retries. A status missing for longer is reported.
        const auto steady_now = std::chrono::steady_clock::now();
        if (!missing_since_) {
            missing_since_ = steady_now;
        }
        if (steady_now - *missing_since_ >= kMissingStatusWarnAfter) {
            RCLCPP_WARN_THROTTLE(
                node_ptr_->get_logger(), LogThrottleClock(), 2000,
                "VerifyGripperClosedConditionNode::evaluate(): No gripper status message received for %.1f s",
                std::chrono::duration<double>(steady_now - *missing_since_).count()
            );
        } else {
            RCLCPP_DEBUG(
                node_ptr_->get_logger(),
                "VerifyGripperClosedConditionNode::evaluate(): No gripper status message received"
            );
        }
        return NodeStatus::FAILURE;
    }

    missing_since_.reset();

    // Fault injection (fault-* missions only; nothing is armed otherwise).
    // Only this mission-side check sees it: Core's on-cable awareness still
    // reads the real gripper status.
    auto & injector = iii_drone::mission::FaultInjector::Instance();
    if (injector.AnyArmed() && injector.Take(iii_drone::mission::FaultKind::GripperNotClosed)) {
        RCLCPP_WARN(  // log: once-per-goal
            node_ptr_->get_logger(),
            "FAULT INJECTION gripper_not_closed: reporting the gripper as not closed (real status: %s)",
            (board.HasFrame() ? board : *shared).Describe(now).c_str()
        );
        return NodeStatus::FAILURE;
    }

    // Reusing: any latch loss the process-wide board saw since this check
    // began refuses for good, even if a later run is confirmed.
    if (shared && shared->Losses() != shared_losses_at_start_) {
        report(false, "a confirmed latch was lost since this check began: " + shared->Describe(now));
        return NodeStatus::FAILURE;
    }

    // Reach Cable's outcome check: the current CLOSED run only (the latest
    // attempt's latch), confirmed and fresh.
    bool current_latch_only = false;
    getInput("current_latch_only", current_latch_only);
    if (current_latch_only) {
        const bool latched = board.Latched(now);
        report(latched, (latched ? "the current CLOSED run: " : "") + board.Describe(now));
        return latched ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
    }

    // A confirmed latch (the board's CLOSED as LatchCriteria confirms it),
    // and no latch lost since this node's history began: after a loss the
    // on-cable phase never lands or disarms.
    if (board.LatchHeld(now)) {
        report(true, board.Describe(now));
        return NodeStatus::SUCCESS;
    }
    if (shared_held) {
        report(true, "confirmed before this check and held since: " + shared->Describe(now));
        return NodeStatus::SUCCESS;
    }

    report(false, board.HasFrame() ? board.Describe(now) : shared->Describe(now));
    return NodeStatus::FAILURE;

}
