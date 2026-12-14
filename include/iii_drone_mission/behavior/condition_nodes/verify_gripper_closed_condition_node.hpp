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
     * the first fresh CLOSED frame, or the CLOSED window when enabled) and
     * no latch loss (an OPEN frame or a silent board after a confirmed latch)
     * since the node's history began (with current_latch_only: in the current
     * CLOSED run). An OPEN frame or a missing or older status is never
     * latched.
     */
    class VerifyGripperClosedConditionNode : public BT::RosTopicSubNode<magnetic_charger_gripper_interfaces::msg::GripperStatus> {
    public:
        VerifyGripperClosedConditionNode(
            const std::string & name, 
            const BT::NodeConfig & conf,
            const BT::RosNodeParams & params
        );

        /**
         * reuse_confirmed_latch (Leave Cable): also SUCCESS on a latch the
         * process-wide board (SharedGripperBoard) has seen confirmed and held
         * without a loss since this node was created, so a latch confirmed
         * since the landing is not counted again; any OPEN frame or silent
         * board since then still refuses.
         */
        /**
         * current_latch_only (Reach Cable's outcome check after PX4's
         * disarm): judge only the board's current CLOSED run, the latch of
         * the latest cable landing attempt. With the first-CLOSED rule an
         * earlier, failed attempt's flicker is a confirmed latch and its OPEN
         * a loss, which must not fail a later attempt that latched; an OPEN
         * frame or a silent board still ends the current run.
         */
        static BT::PortsList providedPorts() {
            return providedBasicPorts({
                BT::InputPort<bool>("reuse_confirmed_latch", false,
                    "Accept a latch confirmed (and held without a loss) before this check began"),
                BT::InputPort<bool>("current_latch_only", false,
                    "Judge only the current CLOSED run: a latch lost before it (an earlier attempt) does not count")
            });
        }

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
        // The process-wide board, kept from the landing (SharedGripperBoard),
        // and its loss count when this node was created.
        std::shared_ptr<gripper_safety::GripperBoardStatusSubscription> shared_board_;
        std::uint64_t shared_losses_at_start_ = 0;
        std::optional<std::chrono::steady_clock::time_point> missing_since_;
        // The last outcome logged at INFO: each change is said once.
        std::optional<bool> last_latched_;
        void report(bool latched, const std::string & detail);

    };

} // namespace behavior
}  // namespace iii_drone