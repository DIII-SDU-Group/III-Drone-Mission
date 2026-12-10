#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

/*****************************************************************************/
// ROS2:

#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <optional>

/*****************************************************************************/
// III-Drone-Mission:

// #include <iii_drone_mission/behavior/port_types.hpp>

/*****************************************************************************/
// III-Drone-Interfaces:

#include <magnetic_charger_gripper_interfaces/msg/gripper_status.hpp>

#include <iii_drone_mission/behavior/gripper_safety.hpp>

/*****************************************************************************/
// BT.CPP:

#include <behaviortree_ros2/bt_topic_sub_node.hpp>
#include <behaviortree_ros2/plugins.hpp>

/*****************************************************************************/
// Class:
/*****************************************************************************/

namespace iii_drone {
namespace behavior {

    /**
     * @brief SUCCESS only on a confirmed latch (gripper_safety::LatchCriteria:
     * consecutive fresh CLOSED frames over the minimum duration, with the
     * charger's power when required) and no latch loss (an OPEN frame or a
     * silent board after a confirmed latch) since the node's history began.
     * One CLOSED frame, an OPEN frame or a missing or older status is never
     * latched.
     */
    class VerifyGripperClosedConditionNode : public BT::RosTopicSubNode<magnetic_charger_gripper_interfaces::msg::GripperStatus> {
    public:
        VerifyGripperClosedConditionNode(
            const std::string & name, 
            const BT::NodeConfig & conf,
            const BT::RosNodeParams & params
        );

        BT::NodeStatus onTick(const std::shared_ptr<magnetic_charger_gripper_interfaces::msg::GripperStatus> & last_msg) override;

        /**
         * @brief SUCCESS when the board's latch is confirmed and held
         * (GripperBoardHistory::LatchHeld) at now.
         */
        BT::NodeStatus evaluate(const rclcpp::Time & now);

        /**
         * @brief How long the gripper status may be missing before it is
         * reported: the first tick of a fresh subscription has no sample yet
         * and the tree retries the check (2026-11-25 wind runs).
         */
        static constexpr std::chrono::milliseconds kMissingStatusWarnAfter{1000};

        /** The board's frames as this node received them. */
        gripper_safety::GripperBoardHistory board_history() const { return board_.history(); }

    private:
        rclcpp::Node::SharedPtr node_ptr_;

        gripper_safety::GripperBoardStatusSubscription board_;

        std::optional<std::chrono::steady_clock::time_point> missing_since_;

    };

} // namespace behavior
}  // namespace iii_drone