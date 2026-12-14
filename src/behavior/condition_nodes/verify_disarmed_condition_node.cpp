/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <iii_drone_mission/behavior/condition_nodes/verify_disarmed_condition_node.hpp>

using namespace iii_drone::behavior;
using namespace BT;

namespace {
// The tree ticks at its own rate: a log on a path that repeats while the tree
// retries is throttled on this steady clock (docs/logging-conventions.md).
rclcpp::Clock & LogThrottleClock() {
    static rclcpp::Clock clock(RCL_STEADY_TIME);
    return clock;
}
}  // namespace


/*****************************************************************************/
// Implementation
/*****************************************************************************/

VerifyDisarmedConditionNode::VerifyDisarmedConditionNode(
    const std::string & name,
    const NodeConfig & conf,
    const RosNodeParams & params
) : RosTopicSubNode<px4_msgs::msg::VehicleStatus>(
        name,
        conf,
        params,
        rclcpp::QoS(rclcpp::KeepLast(1)).best_effort()
),  node_ptr_(params.nh.lock()) { }

NodeStatus VerifyDisarmedConditionNode::onTick(const std::shared_ptr<px4_msgs::msg::VehicleStatus> & last_msg) {

    if (!last_msg) {
        // Expected on the first tick of a fresh subscription; the tree retries.
        RCLCPP_DEBUG(
            node_ptr_->get_logger(),
            "VerifyDisarmedConditionNode::onTick(): No vehicle status message received"
        );
        return NodeStatus::FAILURE;
    }

    if (last_msg->arming_state != px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED) {
        RCLCPP_INFO(  // log: once-per-goal
            node_ptr_->get_logger(),
            "VerifyDisarmedConditionNode::onTick(): Vehicle is disarmed, arming_state=%u",
            last_msg->arming_state
        );
        return NodeStatus::SUCCESS;
    }

    RCLCPP_INFO_THROTTLE(
        node_ptr_->get_logger(), LogThrottleClock(), 2000,
        "VerifyDisarmedConditionNode::onTick(): Vehicle is still armed"
    );

    return NodeStatus::FAILURE;

}
