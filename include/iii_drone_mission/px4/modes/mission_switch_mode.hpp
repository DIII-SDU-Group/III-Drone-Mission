#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <rclcpp/rclcpp.hpp>

#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

#include <px4_ros2/components/mode.hpp>
#include <px4_ros2/control/setpoint_types/goto.hpp>
#include <px4_ros2/odometry/local_position.hpp>

#include <iii_drone_mission/px4/control_mode_config_guard.hpp>

#include <Eigen/Core>

#include <functional>
#include <memory>
#include <optional>
#include <string>

/*****************************************************************************/
// Class:
/*****************************************************************************/

namespace iii_drone {
namespace px4 {

    /**
     * @brief Starts the selected mission when PX4's Mission mode is requested.
     *
     * Registered with the selected mission, it replaces PX4's internal Mission
     * mode, so the RC mode switch's Mission position (and "Mission" in a
     * ground station) lands here whichever external-mode slot the mission's
     * modes have. On activation it requests the mission's owned mode, exactly
     * as the GUI's start does; that request puts the mission's mode executor
     * in charge. (Replacing Mission with the owned mode itself does not: PX4
     * then records the request as its internal Mission mode and never finds
     * the executor.)
     *
     * It activates only while armed, so the switch cannot start a mission that
     * arms and takes off from the ground; such missions start from the GUI.
     * It holds the position where it was activated for one second, then
     * requests the owned mode, repeating a few times in case PX4 missed it;
     * if PX4 still has not switched, it keeps holding and says so.
     */
    class MissionSwitchMode : public px4_ros2::ModeBase {

    public:
        static constexpr const char * kName = "III Mission";
        // Hold this long after activation before requesting the owned mode.
        static constexpr double kHandoverDelaySeconds = 1.0;
        // Repeat the request this often while still active ...
        static constexpr double kRequestRepeatSeconds = 0.5;
        // ... at most this many requests in all.
        static constexpr int kMaxRequests = 6;

        /**
         * @brief Whether a request for the owned mode is due.
         *
         * @param since_activation_s Time since this mode was activated.
         * @param requests_sent Requests sent since then.
         */
        static bool RequestDue(double since_activation_s, int requests_sent);

        MissionSwitchMode(
            rclcpp::Node & node,
            std::function<px4_ros2::ModeBase::ModeID()> owned_mode_id
        );

        /**
         * @brief The SET_NAV_STATE command that requests the owned mode.
         */
        static px4_msgs::msg::VehicleCommand OwnedModeRequest(
            px4_ros2::ModeBase::ModeID owned_mode_id,
            uint64_t timestamp_us
        );

        static Settings ModeSettings();

        void onActivate() override;
        void onDeactivate() override;
        void updateSetpoint(float dt_s) override;

        /**
         * After doRegister(): check that PX4 runs the mode with the control
         * mode px4_ros2 sent at registration (ControlModeConfigGuard).
         */
        void GuardControlMode();

    private:
        void requestOwnedMode();

        std::function<px4_ros2::ModeBase::ModeID()> owned_mode_id_;
        std::shared_ptr<px4_ros2::GotoSetpointType> goto_setpoint_;
        std::shared_ptr<px4_ros2::OdometryLocalPosition> local_position_;
        ControlModeConfigGuard::SharedPtr control_mode_guard_;
        rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr vehicle_command_publisher_;

        std::optional<Eigen::Vector3f> hold_position_;
        std::optional<float> hold_heading_;
        double since_activation_s_{0.0};
        int requests_sent_{0};
        // The selected mission was refused for a missing capability during
        // this activation; hold until the pilot leaves the Mission position.
        bool capability_refused_{false};

    };

} // namespace px4
} // namespace iii_drone
