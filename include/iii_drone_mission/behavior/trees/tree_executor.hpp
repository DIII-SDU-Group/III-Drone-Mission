#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

/*****************************************************************************/
// Std:

#include <chrono>
#include <map>
#include <memory>
#include <string>
#include <vector>
#include <mutex>
#include <thread>

/*****************************************************************************/
// ROS2:

#include <rclcpp/rclcpp.hpp>

#include <tf2_ros/buffer.h>

/*****************************************************************************/
// III-Drone-Configuration:

#include <iii_drone_configuration/configurator.hpp>
#include <iii_drone_configuration/configuration.hpp>

/*****************************************************************************/
// III-Drone-Core:

#include <iii_drone_core/utils/types.hpp>
#include <iii_drone_core/utils/atomic.hpp>

#include <iii_drone_core/control/maneuver/maneuver_reference_client.hpp>

/*****************************************************************************/
// III-Drone-Mission:

#include <iii_drone_mission/behavior/action_nodes/hover_maneuver_action_node.hpp>
#include <iii_drone_mission/behavior/action_nodes/hover_on_cable_maneuver_action_node.hpp>
#include <iii_drone_mission/behavior/action_nodes/hover_by_object_maneuver_action_node.hpp>
#include <iii_drone_mission/behavior/action_nodes/fly_to_object_maneuver_action_node.hpp>
#include <iii_drone_mission/behavior/action_nodes/fly_to_position_maneuver_action_node.hpp>
#include <iii_drone_mission/behavior/action_nodes/follow_waypoint_path_maneuver_action_node.hpp>
#include <iii_drone_mission/behavior/action_nodes/cable_landing_maneuver_action_node.hpp>
#include <iii_drone_mission/behavior/action_nodes/cable_takeoff_maneuver_action_node.hpp>
#include <iii_drone_mission/behavior/action_nodes/pl_mapper_command_action_node.hpp>
#include <iii_drone_mission/behavior/action_nodes/gripper_command_action_node.hpp>
#include <iii_drone_mission/behavior/action_nodes/update_powerline_overview_action_node.hpp>
#include <iii_drone_mission/behavior/action_nodes/get_powerline_overview_action_node.hpp>
#include <iii_drone_mission/behavior/action_nodes/get_pylon_overview_action_node.hpp>
#include <iii_drone_mission/behavior/action_nodes/powerline_waypoint_provider_action_node.hpp>
#include <iii_drone_mission/behavior/action_nodes/phase_waypoint_provider_action_node.hpp>
#include <iii_drone_mission/behavior/action_nodes/mode_executor_action_node.hpp>
#include <iii_drone_mission/behavior/action_nodes/log_message_action_node.hpp>
#include <iii_drone_mission/behavior/action_nodes/runtime_intent_action_nodes.hpp>
#include <iii_drone_mission/behavior/action_nodes/inspection_waypoint_progress_nodes.hpp>
#include <iii_drone_mission/behavior/action_nodes/cable_charging_monitor_action_node.hpp>
#include <iii_drone_mission/behavior/action_nodes/wait_for_px4_airborne_action_node.hpp>
#include <iii_drone_mission/behavior/gripper_safety_nodes.hpp>
#include <iii_drone_mission/behavior/action_nodes/split_point_queue_action_node.hpp>
#include <iii_drone_mission/behavior/action_nodes/partition_point_queue_action_node.hpp>
#include <iii_drone_mission/behavior/action_nodes/mission_origin_nodes.hpp>
#include <iii_drone_mission/behavior/action_nodes/inject_fault_action_node.hpp>

#include <iii_drone_mission/behavior/condition_nodes/verify_powerline_detected_condition_node.hpp>
#include <iii_drone_mission/behavior/condition_nodes/select_target_line_condition_node.hpp>
#include <iii_drone_mission/behavior/condition_nodes/target_provider_condition_node.hpp>
#include <iii_drone_mission/behavior/condition_nodes/store_current_state_condition_node.hpp>
#include <iii_drone_mission/behavior/condition_nodes/publish_powerline_waypoints_condition_node.hpp>
#include <iii_drone_mission/behavior/condition_nodes/verify_gripper_closed_condition_node.hpp>
#include <iii_drone_mission/behavior/condition_nodes/verify_disarmed_condition_node.hpp>
#include <iii_drone_mission/behavior/condition_nodes/get_gripper_alignment_yaw_condition_node.hpp>
#include <iii_drone_mission/behavior/condition_nodes/maneuver_action_status_nodes.hpp>
#include <iii_drone_mission/behavior/condition_nodes/battery_recharge_condition_node.hpp>
#include <iii_drone_mission/behavior/condition_nodes/px4_battery_warning_condition_node.hpp>

#include <iii_drone_mission/behavior/port_types.hpp>
#include <iii_drone_mission/mission/runtime_intent_buffer.hpp>

/*****************************************************************************/
// BT.CPP:

#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/blackboard.h>

#include <behaviortree_cpp/decorators/loop_node.h>

#include <behaviortree_ros2/ros_node_params.hpp>

/*****************************************************************************/
// Class:
/*****************************************************************************/

namespace iii_drone {
namespace behavior {

    class TreeExecutor {
    public:
        TreeExecutor(
            const std::string & tree_name,
            const std::string & tree_xml_file,
            iii_drone::control::maneuver::ManeuverReferenceClient::SharedPtr maneuver_reference_client,
            tf2_ros::Buffer::SharedPtr tf_buffer,
            iii_drone::configuration::Configurator<rclcpp::Node>::SharedPtr configurator,
            rclcpp::Node * node,
            BT::Blackboard::Ptr global_blackboard,
            std::shared_ptr<iii_drone::mission::RuntimeIntentBuffer> runtime_intent_buffer
        );

        ~TreeExecutor();

        void FinalizeInitialization();
        void Deinitialize();

        void StartExecution();

        void StopExecution(bool wait = true, const char * diagnostic_reason = "UNSPECIFIED");

        bool running() const;
        bool finished() const;
        bool success() const;

        /**
         * An execution was asked to stop and its worker has not finished
         * tearing the tree down yet (halting nodes, cancelling goals).
         */
        bool stopping() const;

        /**
         * A new mission run: the tree's own blackboard starts empty, so no
         * entry an earlier run wrote (for example inspection progress or a
         * stored target) is read by the next execution. Executions inside one
         * run keep it (a mode that runs again in the same run resumes its own
         * progress). A tree already created keeps the blackboard it was
         * created with.
         */
        void ResetLocalBlackboard();

        /** The blackboard the next execution's tree is created with. */
        BT::Blackboard::Ptr local_blackboard() const;

        /**
         * Whether a leaf's FAILURE is logged as a WARN: an action that did not
         * succeed. A condition's failure is control flow (a Fallback's test),
         * and so is the failure of III's test nodes registered as actions
         * (BlackboardBool, BlackboardStringEquals, StringEquals,
         * ShouldRechargeBatteryLow: the installed trees name them as Action,
         * which the catalog check ties to their registration) and of an action
         * asked as a probe (probe="true", e.g. WaitForPX4Airborne's
         * already_airborne): those are DEBUG.
         */
        static bool LeafFailureIsWarning(
            BT::NodeType type,
            const std::string & registration_name,
            const BT::PortsRemapping & input_ports
        ) {
            if (type != BT::NodeType::ACTION) {
                return false;
            }
            if (registration_name == "BlackboardBool" || registration_name == "BlackboardStringEquals" ||
                registration_name == "StringEquals" || registration_name == "ShouldRechargeBatteryLow") {
                return false;
            }
            const auto probe = input_ports.find("probe");
            return probe == input_ports.end() || probe->second != "true";
        }

        /** stopping() from the execution flags. */
        static bool ExecutionStopping(bool started, bool running, bool finished) {
            return started && !running && !finished;
        }

        const BT::BehaviorTreeFactory & factory() const;

        typedef std::shared_ptr<TreeExecutor> SharedPtr;

    private:
        std::string tree_name_;
        std::string tree_xml_file_;

        iii_drone::control::maneuver::ManeuverReferenceClient::SharedPtr maneuver_reference_client_;

        tf2_ros::Buffer::SharedPtr tf_buffer_;

        iii_drone::configuration::Configurator<rclcpp::Node>::SharedPtr configurator_;

        rclcpp::Node * node_;

        std::shared_ptr<PowerlineWaypointProviderActionNode::CombinedDroneAwarenessCache>
            combined_drone_awareness_;

        std::shared_ptr<WorldOriginCache> world_origin_;

        BT::BehaviorTreeFactory factory_;

        BT::Tree tree_;

        BT::Blackboard::Ptr global_blackboard_;
        BT::Blackboard::Ptr local_blackboard_;
        // Guards local_blackboard_ (the worker reads it when it creates its
        // tree; a new run replaces it).
        mutable std::mutex local_blackboard_mutex_;

        std::shared_ptr<iii_drone::mission::RuntimeIntentBuffer> runtime_intent_buffer_;

        std::thread execute_thread_;
        mutable std::mutex execute_thread_mutex_;

        iii_drone::utils::Atomic<bool> running_ = false;
        iii_drone::utils::Atomic<bool> finished_ = false;
        iii_drone::utils::Atomic<bool> success_ = false;
        iii_drone::utils::Atomic<bool> stop_requested_ = false;
        iii_drone::utils::Atomic<bool> started_ = false;
        uint64_t execution_generation_ = 0;
        std::vector<BT::TreeNode::StatusChangeSubscriber> status_subscribers_;

        // Leaf failures of the running tree: the last one (for the finish
        // line) and when each node UID was last logged (one line per 2 s).
        std::mutex leaf_failure_mutex_;
        std::map<uint16_t, std::chrono::steady_clock::time_point> leaf_failure_logged_;
        std::string last_failed_leaf_;

        void onLeafStatus(const BT::TreeNode & node, BT::NodeStatus new_status);

        void execute();

        void registerNodes();
        void unregisterNodes();

    };

} // namespace behavior
} // namespace iii_drone
