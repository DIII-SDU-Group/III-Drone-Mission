#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <memory>

#include <rclcpp/rclcpp.hpp>

#include <px4_msgs/msg/battery_status.hpp>

#include <behaviortree_ros2/bt_topic_sub_node.hpp>

/*****************************************************************************/
// Class:
/*****************************************************************************/

namespace iii_drone {
namespace behavior {

    /**
     * @brief Succeeds while PX4 reports a battery warning at or above
     * `min_warning` (px4_msgs BatteryStatus: 1 low, 2 critical, 3 emergency,
     * 4 failed) on /fmu/out/battery_status; fails without one or without a
     * sample. Reads PX4's warning only; it changes nothing in PX4.
     */
    class PX4BatteryWarningConditionNode : public BT::RosTopicSubNode<px4_msgs::msg::BatteryStatus> {
    public:
        PX4BatteryWarningConditionNode(
            const std::string & name,
            const BT::NodeConfig & conf,
            const BT::RosNodeParams & params
        );

        static BT::PortsList providedPorts();

        BT::NodeStatus onTick(const std::shared_ptr<px4_msgs::msg::BatteryStatus> & last_msg) override;

        /// The last sample stays valid between the tree's checks.
        bool latchLastMessage() const override { return true; }

        /// The verdict on one sample (tested without ROS).
        static bool WarningReached(const px4_msgs::msg::BatteryStatus & status, int min_warning);

    private:
        rclcpp::Node::SharedPtr node_ptr_;
        bool missing_reported_ = false;
    };

} // namespace behavior
} // namespace iii_drone
