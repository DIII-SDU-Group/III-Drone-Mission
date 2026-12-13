#pragma once

#include <atomic>

/*****************************************************************************/
// Includes
/*****************************************************************************/

/*****************************************************************************/
// Std:

#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>

/*****************************************************************************/
// ROS2:

#include <rclcpp/rclcpp.hpp>
#include "rclcpp_action/rclcpp_action.hpp"

/*****************************************************************************/
// III-Drone-Configuration:

#include <iii_drone_configuration/configuration.hpp>

/*****************************************************************************/
// III-Drone-Core:

#include <iii_drone_core/control/maneuver/maneuver_reference_client.hpp>

#include <iii_drone_core/control/reference.hpp>

#include <iii_drone_core/adapters/combined_drone_awareness_adapter.hpp>

#include <iii_drone_core/utils/atomic.hpp>
#include <iii_drone_core/utils/history.hpp>
#include <iii_drone_core/utils/executor_thread.hpp>

/*****************************************************************************/
// III-Drone-Mission:

#include <iii_drone_mission/px4/setpoints/trajectory_setpoint.hpp>

#include <iii_drone_mission/mission/mission_specification.hpp>

#include <iii_drone_mission/px4/modes/mode_provider.hpp>

#include <iii_drone_mission/px4/mode_executors/executor_activation.hpp>
#include <iii_drone_mission/px4/mode_executors/disarm_policy.hpp>
#include <iii_drone_mission/px4/mode_executors/cable_land_policy.hpp>
#include <iii_drone_mission/behavior/gripper_safety.hpp>
#include <iii_drone_mission/behavior/latest_message_subscription.hpp>

#include <iii_drone_mission/px4/mode_executors/handoff_failsafe_deferral.hpp>

#include <iii_drone_mission/px4/stick_takeover.hpp>

#include <iii_drone_mission/mission/mission_exit.hpp>

/*****************************************************************************/
// III-Drone-Interfaces:

#include <iii_drone_interfaces/action/mode_executor_action.hpp>

#include <iii_drone_interfaces/msg/combined_drone_awareness.hpp>
#include <iii_drone_interfaces/msg/custom_operation_mode_status.hpp>
#include <iii_drone_interfaces/msg/maneuver_queue.hpp>

#include <iii_drone_interfaces/srv/pl_mapper_command.hpp>


/*****************************************************************************/
// PX4:

#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/manual_control_setpoint.hpp>

/*****************************************************************************/
// PX4-ROS2:

#include <px4_ros2/components/mode_executor.hpp>
#include <px4_ros2/components/mode.hpp>

/*****************************************************************************/
// Class:
/*****************************************************************************/

namespace iii_drone {
namespace px4 {

    class GenericModeExecutor : public px4_ros2::ModeExecutorBase {

        using ModeExecutorAction = iii_drone_interfaces::action::ModeExecutorAction;
        using GoalHandleModeExecutorAction = rclcpp_action::ServerGoalHandle<ModeExecutorAction>;

    public:
        GenericModeExecutor(
            px4_ros2::ModeBase & owned_mode,
            std::string mode_executor_name,
            iii_drone::mission::MissionSpecification::SharedPtr mission_specification,
            ModeProvider::SharedPtr mode_provider,
            iii_drone::configuration::Configuration::SharedPtr parameters
        ); 
        
        ~GenericModeExecutor() override;

        void onActivate() override;

        void onDeactivate(DeactivateReason reason) override;

        bool active() const;
        std::string current_mode_key() const;

        typedef std::shared_ptr<GenericModeExecutor> SharedPtr;

        typedef std::unique_ptr<GenericModeExecutor> UniquePtr;

    private:
        rclcpp::Node & node_;

        // The executor node's clock (ModeProvider::vehicle_clock): the board
        // frames and PX4 land samples of canLand/canDisarm are judged on it.
        rclcpp::Clock::SharedPtr vehicle_clock_;

        std::string mode_executor_name_;

        iii_drone::mission::MissionSpecification::SharedPtr mission_specification_;

        iii_drone::configuration::Configuration::SharedPtr configuration_;

        ModeProvider::SharedPtr mode_provider_;

        utils::Atomic<bool> is_active_ = false;

        // MissionControl run of the current activation.
        utils::Atomic<uint64_t> active_run_ = 0;
        utils::Atomic<bool> triggered_position_control_ = false;

        // The previous vehicle status as the re-selection check saw it
        // (default callback group only).
        bool owned_mode_selected_at_last_status_ = false;
        bool in_charge_at_last_status_ = false;
        void reactivateOnOwnedModeReselection(const px4_msgs::msg::VehicleStatus & status);

        utils::Atomic<ManeuverMode::SharedPtr> current_mode_;
        utils::Atomic<iii_drone::mission::mission_specification_entry_t> current_mode_entry_;

        void onModeCompleted(px4_ros2::Result result);

        void handleModeCompleted(px4_ros2::Result result);

        /**
         * Mission Exit: PX4 took command authority away from this executor
         * for anything the mission did not initiate. Runs the ordered cleanup
         * of MissionExitSteps once per run (first observer wins).
         */
        void triggerMissionExit(const iii_drone::mission::MissionExitDecision & decision);

        void onMissionExitVehicleStatus(const px4_msgs::msg::VehicleStatus::SharedPtr msg);

        void completeActionGoalForMissionExit();

        void sendPlMapperCommand(uint8_t command, const std::string & reason);

        std::mutex mission_exit_mutex_;
        rclcpp::CallbackGroup::SharedPtr mission_exit_callback_group_;
        rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr mission_exit_vehicle_status_sub_;
        rclcpp::Client<iii_drone_interfaces::srv::PLMapperCommand>::SharedPtr pl_mapper_command_client_;
        rclcpp::TimerBase::SharedPtr deferred_deactivation_timer_;

        // Arming for a ground start is retried briefly: PX4 denies it until
        // freshly registered modes have answered its arming checks.
        static constexpr int kActivationArmingAttempts = 6;
        static constexpr std::chrono::milliseconds kActivationArmingRetryPeriod{500};
        rclcpp::TimerBase::SharedPtr activation_arming_retry_timer_;
        void armForActivation(int attempts_left);
        // The Mission Exit monitor runs on its own executor thread so no
        // other callback of the Mission process can delay its latest sample.
        std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> mission_exit_executor_;
        // Joined by the destructor even before it entered spin() (N94).
        std::unique_ptr<iii_drone::utils::ExecutorThread> mission_exit_thread_;

        bool checkScheduleAndActionValidity();

        void logModeCompleted(
            std::string mode_name, 
            px4_ros2::Result result
        );

        bool checkPositionControlTriggered();

        bool checkNextModeSucceeded(
            px4_ros2::Result result,
            bool & action_succeeded
        );

        int missionDoneSelectModeId();

        enum schedule_t {
            schedule_next_mode,
            schedule_land,
            schedule_arm,
            schedule_takeoff,
            schedule_disarm,
            schedule_arm_before_takeoff
        };

        std::string getModeName(schedule_t schedule);

        bool scheduleActionIfAny(schedule_t & previous_schedule_current);

        void onNormalModeSuccess(bool & last_mode);

        utils::Atomic<schedule_t> schedule_next_ = schedule_next_mode;
        utils::Atomic<schedule_t> schedule_current_ = schedule_next_mode;
        iii_drone::utils::Atomic<float> takeoff_altitude_;

        rclcpp::Subscription<px4_msgs::msg::ManualControlSetpoint>::SharedPtr manual_control_setpoint_sub_;
        void manualControlSetpointCallback(const px4_msgs::msg::ManualControlSetpoint::SharedPtr msg);

        StickTakeoverDetector stick_takeover_detector_;

        /**
         * PX4 failsafes are deferred only while a mode handoff is pending:
         * from scheduling a mode until PX4 runs it.
         */
        HandoffFailsafeDeferral handoff_failsafe_deferral_;
        // A deferral release was sent and PX4 has not yet reported the
        // deferral disabled. The release is a single message to PX4, which
        // the link can lose (HIL soak run 39 lost a deferral request); it is
        // sent again while PX4's status still shows the deferral.
        std::atomic<bool> failsafe_release_unconfirmed_{false};
        rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr handoff_vehicle_status_sub_;

        void deferFailsafesForHandoff(uint8_t target_nav_state, const char * handoff);
        void releaseHandoffFailsafeDeferral(const char * reason);
        void onHandoffVehicleStatus(const px4_msgs::msg::VehicleStatus::SharedPtr msg);

        // rclcpp::Service<iii_drone_interfaces::srv::ModeExecutorScheduleRequest>::SharedPtr schedule_request_srv_;
        // void scheduleRequestCallback(
        //     const std::shared_ptr<iii_drone_interfaces::srv::ModeExecutorScheduleRequest::Request> request,
        //     std::shared_ptr<iii_drone_interfaces::srv::ModeExecutorScheduleRequest::Response> response
        // );

        rclcpp_action::Server<ModeExecutorAction>::SharedPtr mode_executor_action_server_;
        rclcpp_action::GoalResponse modeExecutorActionGoalCallback(
            const rclcpp_action::GoalUUID & uuid,
            std::shared_ptr<const ModeExecutorAction::Goal> goal
        );
        void modeExecutorActionAcceptedCallback(const std::shared_ptr<GoalHandleModeExecutorAction> goal_handle);

        void handleArmAccepted(const std::shared_ptr<GoalHandleModeExecutorAction> goal_handle);

        void handleDisarmAccepted(const std::shared_ptr<GoalHandleModeExecutorAction> goal_handle);

        void onArmCompleted(
            px4_ros2::Result result,
            const std::shared_ptr<GoalHandleModeExecutorAction> goal_handle
        );

        void onDisarmCompleted(
            px4_ros2::Result result,
            const std::shared_ptr<GoalHandleModeExecutorAction> goal_handle
        );

        utils::Atomic<std::shared_ptr<GoalHandleModeExecutorAction>> current_goal_handle_ = (std::shared_ptr<GoalHandleModeExecutorAction>)nullptr;

        void stopModeIfWaiting();

        void tryCompleteActionGoal(bool success);

        bool canLand();
        bool canArm();
        /**
         * R2/R5: a non-forced disarm only, while PX4 reports landed or maybe
         * landed and the gripper is latched (or the vehicle is on the
         * ground); see disarm_policy.hpp.
         */
        bool canDisarm(bool force_requested);
        bool canTakeoff(float altitude);

        rclcpp::Subscription<iii_drone_interfaces::msg::CombinedDroneAwareness>::SharedPtr combined_drone_awareness_sub_;
        utils::History<adapters::CombinedDroneAwarenessAdapter> combined_drone_awareness_adapter_history_;
        utils::Atomic<std::chrono::steady_clock::time_point> combined_drone_awareness_received_at_{};
        std::unique_ptr<iii_drone::behavior::LatestMessageSubscription<px4_msgs::msg::VehicleLandDetected>> land_detected_;

        void clearGlobalBlackboard(const std::string & reason);

        /**
         * Land on the cable (cable_land_policy.hpp): the executor's own view
         * of the board, the evidence, and the guard that aborts a running
         * Land on the cable into Hold when the latch is lost.
         */
        std::unique_ptr<iii_drone::behavior::gripper_safety::GripperBoardStatusSubscription> gripper_board_;
        rclcpp::TimerBase::SharedPtr cable_land_guard_timer_;
        std::atomic<bool> cable_land_guard_armed_{false};
        CableLandEvidence cableLandEvidence();
        void cableLandGuardTick();

        // N65 (2026-12-11): a mission end leaves no PL mapper the mission
        // commanded running, paused or frozen, except frozen while the
        // vehicle is perched with a confirmed latch (then stopped once it is
        // no longer). Runs whenever the executor is not active.
        rclcpp::TimerBase::SharedPtr pl_mapper_end_timer_;
        // Who else owns control: the mapper is left to the Custom Operation
        // while it owns control, and to a maneuver that uses the line while
        // one is in progress (pl_mapper_end_gate.hpp).
        rclcpp::Subscription<iii_drone_interfaces::msg::CustomOperationModeStatus>::SharedPtr custom_operation_status_sub_;
        rclcpp::Subscription<iii_drone_interfaces::msg::ManeuverQueue>::SharedPtr maneuver_queue_sub_;
        mutable std::mutex end_gate_mutex_;
        std::optional<iii_drone_interfaces::msg::CustomOperationModeStatus> custom_operation_status_;
        std::chrono::steady_clock::time_point custom_operation_status_at_{};
        std::optional<iii_drone_interfaces::msg::ManeuverQueue> maneuver_queue_;
        std::chrono::steady_clock::time_point maneuver_queue_at_{};
        std::string last_end_gate_refusal_;
        void plMapperEndTick();
        // Fresh awareness (at most 2 s old): on the cable with a confirmed
        // latch. No value without fresh awareness.
        std::optional<bool> perchedWithConfirmedLatch() const;

    };

} // namespace px4
} // namespace iii_drone
