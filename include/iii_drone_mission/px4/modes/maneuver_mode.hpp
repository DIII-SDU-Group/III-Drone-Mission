#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

/*****************************************************************************/
// Std:

#include <functional>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

/*****************************************************************************/
// ROS2:

#include <rclcpp/rclcpp.hpp>

/*****************************************************************************/
// III-Drone-Core:

#include <iii_drone_core/control/maneuver/maneuver_reference_client.hpp>

#include <iii_drone_core/control/reference.hpp>

#include <iii_drone_core/utils/atomic.hpp>

/*****************************************************************************/
// III-Drone-Mission:

#include <iii_drone_mission/px4/setpoints/trajectory_setpoint.hpp>
#include <iii_drone_mission/px4/control_mode_config_guard.hpp>

#include <iii_drone_mission/px4/modes/pending_activation_callback.hpp>

#include <iii_drone_mission/px4/modes/completion_report.hpp>
#include <iii_drone_mission/px4/modes/mode_start_plan.hpp>
#include <iii_drone_mission/mission/mission_exit.hpp>

#include <iii_drone_mission/behavior/trees/tree_executor.hpp>

/*****************************************************************************/
// III-Drone-Interfaces:

#include <iii_drone_interfaces/msg/string_stamped.hpp>

#include <iii_drone_interfaces/srv/register_offboard_mode.hpp>

/*****************************************************************************/
// PX4-ROS2:

#include <px4_ros2/components/mode.hpp>

/*****************************************************************************/
// PX4 messages:

#include <px4_msgs/msg/mode_completed.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>

/*****************************************************************************/
// Class:
/*****************************************************************************/

namespace iii_drone {
namespace px4 {

    class ManeuverMode : public px4_ros2::ModeBase {

    public:
        explicit ManeuverMode(
            rclcpp::Node & node,
            std::string mode_key,
            std::string mode_name,
            float dt,
            bool is_owned_mode,
            bool allow_activate_when_disarmed,
            uint64_t lifecycle_activation_generation
        );

        ~ManeuverMode() override;

        void Register(
            iii_drone::behavior::TreeExecutor::SharedPtr tree_executor,
            iii_drone::control::maneuver::ManeuverReferenceClient::SharedPtr maneuver_reference_client,
            FreshRunHooks fresh_run_hooks = {}
        );
        void Unregister(bool force = false);

        /**
         * Before Register(): skip px4_ros2's FMU wait and message
         * compatibility check (new endpoints and a request per message type,
         * about 0.5 s a mode on the Pi). The mode executor ran them on the
         * same node just before; repeating them per mode kept the first
         * registered modes unanswered for seconds (ModeProvider::Register()).
         */
        void SkipRegistrationChecks() { setSkipMessageCompatibilityCheck(); }

        void onActivate() override;

        void onDeactivate() override;

        void StayAliveOnNextDeactivate();
        void ClearStayAliveOnNextDeactivate();

        void RegisterOnNextActivateCallback(std::function<void()> callback);

        void StopControls();
        void StartControls();

        /**
         * Mission Exit: stop publishing setpoints and never report this run's
         * tree completion to PX4 (PX4 already left the mission).
         */
        void PrepareForMissionExit();

        void StopExecution(const char * diagnostic_reason = "MODE_STOP_EXECUTION");

        /**
         * Report this activation's completion to the mode executor. Unlike
         * ModeBase::completed(), the report is repeated until the executor
         * acknowledges it or PX4 moves the mode off (see CompletionReport).
         */
        void ReportCompletion(px4_ros2::Result result);

        /** The mode executor received this mode's completion (or cancelled it). */
        void AcknowledgeCompletion();

        void updateSetpoint(float dt) override;

        std::string mode_name() const;
        std::string mode_key() const;
        uint8_t mode_id() const;
        bool is_registered() const;
        bool active() const;
        bool tree_running() const;
        bool tree_finished() const;
        bool tree_success() const;
        bool emergency_reference_hold_active() const;
        std::string degraded_reason() const;

        /**
         * @brief True while PX4 runs this mode with a control mode other than
         * the one it registered (ControlModeConfigGuard re-sends it);
         * description then says which flags differ.
         */
        bool control_mode_mismatch(std::string * description = nullptr) const;

        typedef std::shared_ptr<ManeuverMode> SharedPtr;

        typedef std::unique_ptr<ManeuverMode> UniquePtr;
    
    private:
        // Completions go through ReportCompletion() so that they are repeated.
        using px4_ros2::ModeBase::completed;

        iii_drone::control::maneuver::ManeuverReferenceClient::SharedPtr maneuver_reference_client_;

        iii_drone::behavior::TreeExecutor::SharedPtr tree_executor_;

        std::shared_ptr<iii_drone::px4::TrajectorySetpoint> traj_setpoint_;

        // Re-sends the registered control mode while PX4 runs the mode without it.
        ControlModeConfigGuard::SharedPtr control_mode_guard_;

        std::string mode_name_;

        std::string mode_key_;

        float dt_;

        bool is_owned_mode_;

        utils::Atomic<bool> is_registered_ = false;

        utils::Atomic<bool> offboard_mode_registered_ = false;

        utils::Atomic<bool> active_ = false;

        utils::Atomic<bool> stay_alive_on_next_deactivate_ = false;

        utils::Atomic<bool> stop_controls_ = false;

        utils::Atomic<uint64_t> reference_control_owner_ = 0;

        utils::Atomic<bool> tree_completion_reported_ = false;

        utils::Atomic<bool> emergency_reference_hold_active_ = false;

        PendingActivationCallback on_next_activate_callback_;

        FreshRunHooks fresh_run_hooks_;

        // MissionControl run whose activation started the current tree (0
        // for a standalone start): only that run may resume it.
        utils::Atomic<uint64_t> tree_run_ = 0;

        // A start holding position until earlier trees have stopped
        // (px4_mode callback group only).
        utils::Atomic<bool> start_pending_ = false;
        bool start_wait_logged_ = false;
        iii_drone::mission::ModeStartAdmission pending_start_admission_ =
            iii_drone::mission::ModeStartAdmission::Refused;
        std::chrono::steady_clock::time_point start_deadline_{};

        rclcpp::Client<iii_drone_interfaces::srv::RegisterOffboardMode>::SharedPtr register_offboard_mode_client_;

        rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr vehicle_command_publisher_;

        rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr vehicle_status_subscription_;

        utils::Atomic<uint8_t> vehicle_system_id_ = 1;

        utils::Atomic<uint8_t> vehicle_component_id_ = 1;

        utils::Atomic<uint64_t> vehicle_timestamp_ = 0;

        utils::Atomic<uint8_t> executor_in_charge_ = 0;

        std::mutex completion_mutex_;

        CompletionReport completion_report_;

        rclcpp::Publisher<px4_msgs::msg::ModeCompleted>::SharedPtr mode_completed_publisher_;

        void repeatUnacknowledgedCompletion();

        rclcpp::Publisher<iii_drone_interfaces::msg::StringStamped>::SharedPtr status_publisher_;

        rclcpp::TimerBase::SharedPtr status_timer_;

        bool sendRegisterOffboardModeRequest(
            bool deregister,
            bool force = false
        );

        void publishHoldCommand();

        void startExecutionIfReady();

        // Once no earlier tree is stopping: a fresh run empties the earlier
        // runs' blackboards, has Core release every owner of earlier runs
        // and starts the tree; a run successor adopts its predecessor's live
        // terminal hold and starts the tree. Called on activation and on
        // every setpoint tick while it waits.
        void continuePendingStart();

        // Start this activation's tree (admission already decided).
        void startTree();

        // The mode cannot start: hold, report a mode failure.
        void failModeStart(const std::string & reason, bool hover_from_measured_state);

        void publishStatus(const char * trigger = "state_change");

        uint64_t lifecycle_activation_generation_;

    };


} // namespace px4
} // namespace iii_drone
