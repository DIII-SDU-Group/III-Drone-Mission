/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <iii_drone_mission/behavior/condition_nodes/px4_battery_warning_condition_node.hpp>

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

PX4BatteryWarningConditionNode::PX4BatteryWarningConditionNode(
    const std::string & name,
    const NodeConfig & conf,
    const RosNodeParams & params
) : RosTopicSubNode<px4_msgs::msg::BatteryStatus>(
        name,
        conf,
        params,
        rclcpp::QoS(rclcpp::KeepLast(1)).best_effort()
),  node_ptr_(params.nh.lock()) { }

PortsList PX4BatteryWarningConditionNode::providedPorts() {
    return providedBasicPorts({
        InputPort<int>("min_warning", 1, "Lowest PX4 battery warning that succeeds (1 low, 2 critical).")
    });
}

bool PX4BatteryWarningConditionNode::WarningReached(
    const px4_msgs::msg::BatteryStatus & status,
    int min_warning
) {
    if (min_warning < px4_msgs::msg::BatteryStatus::WARNING_LOW) {
        min_warning = px4_msgs::msg::BatteryStatus::WARNING_LOW;
    }
    return status.connected && static_cast<int>(status.warning) >= min_warning;
}

NodeStatus PX4BatteryWarningConditionNode::onTick(
    const std::shared_ptr<px4_msgs::msg::BatteryStatus> & last_msg
) {
    if (!last_msg) {
        if (!missing_reported_) {
            RCLCPP_WARN(  // log: edge missing_reported_
                node_ptr_->get_logger(),
                "PX4BatteryWarningConditionNode::onTick(): %s: no PX4 battery status yet",
                name().c_str()
            );
            missing_reported_ = true;
        }
        return NodeStatus::FAILURE;
    }
    missing_reported_ = false;

    int min_warning = px4_msgs::msg::BatteryStatus::WARNING_LOW;
    getInput("min_warning", min_warning);
    if (!WarningReached(*last_msg, min_warning)) {
        return NodeStatus::FAILURE;
    }

    RCLCPP_WARN_THROTTLE(
        node_ptr_->get_logger(), LogThrottleClock(), 10000,
        "PX4BatteryWarningConditionNode::onTick(): %s: PX4 battery warning %u at %.2f V, %.0f %% remaining",
        name().c_str(),
        static_cast<unsigned int>(last_msg->warning),
        static_cast<double>(last_msg->voltage_v),
        static_cast<double>(last_msg->remaining) * 100.0
    );
    return NodeStatus::SUCCESS;
}
