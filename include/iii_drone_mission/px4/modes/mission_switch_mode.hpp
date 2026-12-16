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

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

/*****************************************************************************/
// Class:
/*****************************************************************************/

namespace iii_drone {
namespace px4 {

    /**
     * A mission start the pilot cancelled: PX4 left III Mission (the RC
     * switch's Mission position) during its hold, before the owned mode was
     * requested, so no mission started (field 2026-12-14 10:23).
     */
    struct MissionStartCancellation {
        std::string mission_id;
        // Time in III Mission before PX4 left it.
        double elapsed_s{0.0};
        // PX4's mode after it left (255: not known).
        uint8_t px4_nav_state{255};
        // PX4 left because the vehicle disarmed.
        bool disarmed{false};
        std::chrono::system_clock::time_point stamp{};
    };

    /**
     * The last cancelled mission start of this process, for the mission
     * status (/mission/status start_cancelled_*), which carries it to the
     * flight timeline (mission_start_cancelled) and the GUI.
     */
    class MissionStartCancellations {
    public:
        static MissionStartCancellations & Process();
        void Note(const MissionStartCancellation & cancellation);
        std::optional<MissionStartCancellation> Last() const;

    private:
        mutable std::mutex mutex_;
        std::optional<MissionStartCancellation> last_;
    };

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
            std::function<px4_ros2::ModeBase::ModeID()> owned_mode_id,
            std::string mission_id = ""
        );

        /**
         * @brief The SET_NAV_STATE command that requests the owned mode.
         */
        static px4_msgs::msg::VehicleCommand OwnedModeRequest(
            px4_ros2::ModeBase::ModeID owned_mode_id,
            uint64_t timestamp_us
        );

        static Settings ModeSettings();

        /**
         * @brief The cancelled start a deactivation means, if any: PX4 left
         * before the owned mode was requested (still in the hold) and not
         * because a missing capability refused the mission (already an ERROR).
         */
        static std::optional<MissionStartCancellation> CancelledStart(
            int requests_sent,
            bool capability_refused,
            double elapsed_s,
            const std::string & mission_id
        );

        /// PX4's name of a nav_state ("Position", "Hold", "External 2").
        static std::string Px4NavStateName(uint8_t nav_state);

        /// The WARN line of a cancelled start.
        static std::string StartCancelledMessage(const MissionStartCancellation & cancellation);

        /// WARN the cancelled start and note it for the mission status.
        static void ReportStartCancelled(const rclcpp::Logger & logger, const MissionStartCancellation & cancellation);

        void onActivate() override;
        void onDeactivate() override;
        void updateSetpoint(float dt_s) override;

        /**
         * After doRegister(): check that PX4 runs the mode with the control
         * mode px4_ros2 sent at registration (ControlModeConfigGuard).
         */
        void GuardControlMode();

        /**
         * Before doRegister(): skip px4_ros2's FMU wait and message
         * compatibility check, which the mission's mode executor ran just
         * before on the same node (MissionExecutor::Start()).
         */
        void SkipRegistrationChecks() { setSkipMessageCompatibilityCheck(); }

        /// All owned-mode requests of an activation went out and PX4 did not switch.
        bool OwnedModeRefused() const { return owned_mode_refused_.load(); }

    private:
        void requestOwnedMode();
        void onVehicleStatus(const px4_msgs::msg::VehicleStatus & status);

        std::function<px4_ros2::ModeBase::ModeID()> owned_mode_id_;
        std::shared_ptr<px4_ros2::GotoSetpointType> goto_setpoint_;
        std::shared_ptr<px4_ros2::OdometryLocalPosition> local_position_;
        ControlModeConfigGuard::SharedPtr control_mode_guard_;
        rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr vehicle_command_publisher_;

        std::optional<Eigen::Vector3f> hold_position_;
        std::optional<float> hold_heading_;
        double since_activation_s_{0.0};
        int requests_sent_{0};
        std::atomic<bool> owned_mode_refused_{false};
        // The selected mission was refused for a missing capability during
        // this activation; hold until the pilot leaves the Mission position.
        bool capability_refused_{false};

        // The selected mission's catalog id, for the cancelled-start report.
        std::string mission_id_;
        std::chrono::steady_clock::time_point activated_at_{};
        // A cancelled start waiting for the vehicle status that names PX4's
        // new mode (px4_ros2 deactivates on its own subscription's message).
        std::mutex cancel_mutex_;
        std::optional<MissionStartCancellation> pending_cancel_;
        rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr vehicle_status_sub_;

    };

} // namespace px4
} // namespace iii_drone
