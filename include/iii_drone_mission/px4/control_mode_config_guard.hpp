#pragma once

#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include <px4_msgs/msg/vehicle_control_mode.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

#include <px4_ros2/common/setpoint_base.hpp>

#include <iii_drone_mission/px4/control_mode_config.hpp>

namespace iii_drone::px4 {

/**
 * Makes PX4 run an external mode with the control mode the mode registered
 * (ControlModeConfigCheck): while PX4 runs the mode with other flags, it
 * sends the mode's config_control_setpoints again, as px4_ros2 sent it at
 * registration, until PX4 applies it.
 *
 * Logs a WARN when PX4 is found running the mode with other flags (once per
 * episode, with the flags that differ), a throttled WARN while that lasts,
 * and an INFO when PX4 applies the registered flags again.
 */
class ControlModeConfigGuard {
public:
    using SharedPtr = std::shared_ptr<ControlModeConfigGuard>;

    ControlModeConfigGuard(rclcpp::Node & node, std::string mode_name);

    /**
     * The mode registered with PX4 as nav_state mode_id; config is the
     * configuration of its active setpoint type (the one px4_ros2 sent).
     */
    void Expect(uint8_t mode_id, px4_ros2::SetpointBase::Configuration config);

    /** The mode unregistered. */
    void Clear();

    /**
     * True while PX4 runs the mode with flags other than the registered
     * ones; description then names them.
     */
    bool Mismatch(std::string * description = nullptr) const;

    /** For tests: handle the messages as the subscriptions do. */
    void HandleStatus(const px4_msgs::msg::VehicleStatus & message);
    void HandleControlMode(const px4_msgs::msg::VehicleControlMode & message);

private:
    void act(ControlModeConfigCheck::Action action);

    rclcpp::Node & node_;
    std::string mode_name_;

    mutable std::mutex mutex_;
    ControlModeConfigCheck check_;
    px4_msgs::msg::VehicleControlMode registered_message_{};

    rclcpp::Publisher<px4_msgs::msg::VehicleControlMode>::SharedPtr config_publisher_;
    rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr status_subscription_;
    rclcpp::Subscription<px4_msgs::msg::VehicleControlMode>::SharedPtr control_mode_subscription_;
};

}  // namespace iii_drone::px4
