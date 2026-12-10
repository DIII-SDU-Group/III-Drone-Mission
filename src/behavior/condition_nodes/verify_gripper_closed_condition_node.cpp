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
    board_(*node_ptr_, params.default_port_value) { }

NodeStatus VerifyGripperClosedConditionNode::onTick(const std::shared_ptr<magnetic_charger_gripper_interfaces::msg::GripperStatus> &) {
    return evaluate(node_ptr_->get_clock()->now());
}

NodeStatus VerifyGripperClosedConditionNode::evaluate(const rclcpp::Time & now) {

    RCLCPP_DEBUG(
        node_ptr_->get_logger(),
        "VerifyGripperClosedConditionNode::evaluate(): Checking gripper closed"
    );

    // The board reports at 1 Hz without a stamp: only a frame received at
    // most gripper_safety::kBoardStatusMaxAgeS ago counts, and one CLOSED
    // frame is never a latch (2026-12-08). The base class's
    // last message may be one the shared subscription has held for a long
    // time; it is not used.
    const auto board = board_.history();

    if (!board.HasFrame()) {
        // Expected on the first tick of a fresh subscription; the tree
        // retries. A status missing for longer is reported.
        const auto steady_now = std::chrono::steady_clock::now();
        if (!missing_since_) {
            missing_since_ = steady_now;
        }
        if (steady_now - *missing_since_ >= kMissingStatusWarnAfter) {
            RCLCPP_WARN(
                node_ptr_->get_logger(),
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
        RCLCPP_WARN(
            node_ptr_->get_logger(),
            "FAULT INJECTION gripper_not_closed: reporting the gripper as not closed (real status: %s)",
            board.Describe(now).c_str()
        );
        return NodeStatus::FAILURE;
    }

    // A confirmed latch (a run of fresh CLOSED frames, with the charger's
    // power when required), and no latch lost since this node's history
    // began: after a loss the on-cable phase never lands or disarms.
    if (board.LatchHeld(now)) {
        RCLCPP_INFO(
            node_ptr_->get_logger(),
            "VerifyGripperClosedConditionNode::evaluate(): Gripper is latched (%s)",
            board.Describe(now).c_str()
        );
        return NodeStatus::SUCCESS;
    }

    RCLCPP_INFO(
        node_ptr_->get_logger(),
        "VerifyGripperClosedConditionNode::evaluate(): Gripper is not latched: %s",
        board.Describe(now).c_str()
    );

    return NodeStatus::FAILURE;

}
