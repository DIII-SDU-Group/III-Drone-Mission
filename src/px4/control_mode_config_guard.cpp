#include <iii_drone_mission/px4/control_mode_config_guard.hpp>

#include <px4_ros2/utils/message_version.hpp>

#include <utility>

using namespace iii_drone::px4;

ControlModeConfigGuard::ControlModeConfigGuard(rclcpp::Node & node, std::string mode_name)
: node_(node),
  mode_name_(std::move(mode_name)) {

    // The topic and QoS px4_ros2's ModeBase sends the control mode on.
    config_publisher_ = node_.create_publisher<px4_msgs::msg::VehicleControlMode>(
        "/fmu/in/config_control_setpoints" +
            px4_ros2::getMessageNameVersion<px4_msgs::msg::VehicleControlMode>(),
        1);

    status_subscription_ = node_.create_subscription<px4_msgs::msg::VehicleStatus>(
        "/fmu/out/vehicle_status" + px4_ros2::getMessageNameVersion<px4_msgs::msg::VehicleStatus>(),
        rclcpp::SensorDataQoS(),
        [this](const px4_msgs::msg::VehicleStatus::SharedPtr message) {
            HandleStatus(*message);
        });

    control_mode_subscription_ = node_.create_subscription<px4_msgs::msg::VehicleControlMode>(
        "/fmu/out/vehicle_control_mode" +
            px4_ros2::getMessageNameVersion<px4_msgs::msg::VehicleControlMode>(),
        rclcpp::SensorDataQoS(),
        [this](const px4_msgs::msg::VehicleControlMode::SharedPtr message) {
            HandleControlMode(*message);
        });
}

void ControlModeConfigGuard::Expect(uint8_t mode_id, px4_ros2::SetpointBase::Configuration config) {
    // The message px4_ros2's ModeBase::activateSetpointType() sends.
    px4_msgs::msg::VehicleControlMode message{};
    message.source_id = mode_id;
    config.fillControlMode(message);
    message.timestamp = 0;  // PX4 sets it

    std::lock_guard<std::mutex> lock(mutex_);
    registered_message_ = message;
    check_.Expect(mode_id, ControlModeFlags::From(message));
}

void ControlModeConfigGuard::Clear() {
    std::lock_guard<std::mutex> lock(mutex_);
    check_.Clear();
}

bool ControlModeConfigGuard::Mismatch(std::string * description) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!check_.mismatch()) {
        return false;
    }
    if (description != nullptr) {
        *description = "PX4 runs " + mode_name_ + " (nav_state " +
            std::to_string(static_cast<unsigned>(check_.mode_id().value_or(0))) +
            ") without the control mode it registered (" +
            (check_.applied() ? check_.applied()->DescribeDifference(check_.expected()) : std::string("unknown")) +
            "); its config_control_setpoints is being sent again (" +
            std::to_string(check_.resends()) + " sent)";
    }
    return true;
}

void ControlModeConfigGuard::HandleStatus(const px4_msgs::msg::VehicleStatus & message) {
    std::lock_guard<std::mutex> lock(mutex_);
    act(check_.OnStatus(message.nav_state, message.timestamp, ControlModeConfigCheck::Clock::now()));
}

void ControlModeConfigGuard::HandleControlMode(const px4_msgs::msg::VehicleControlMode & message) {
    std::lock_guard<std::mutex> lock(mutex_);
    act(check_.OnControlMode(
        ControlModeFlags::From(message), message.timestamp, ControlModeConfigCheck::Clock::now()));
}

// Called with mutex_ held, from the vehicle_status and vehicle_control_mode
// subscriptions; every line below is edge-triggered or throttled.
void ControlModeConfigGuard::act(ControlModeConfigCheck::Action action) {
    const auto now = ControlModeConfigCheck::Clock::now();
    const unsigned mode_id = static_cast<unsigned>(check_.mode_id().value_or(0));

    if (action == ControlModeConfigCheck::Action::kRestored) {
        RCLCPP_INFO(  // log: edge mismatch episode ends (once per episode)
            node_.get_logger(),
            "ControlModeConfigGuard: PX4 applies %s's control mode again (nav_state %u) after %d re-send(s) "
            "over %.2f s.",
            mode_name_.c_str(), mode_id, check_.resends(), check_.episode_seconds(now));
        return;
    }

    if (action != ControlModeConfigCheck::Action::kResend) {
        return;
    }

    const std::string difference = check_.applied()
        ? check_.applied()->DescribeDifference(check_.expected()) : std::string("unknown");
    if (check_.resends() == 1) {
        RCLCPP_WARN(  // log: edge mismatch episode starts (once per episode)
            node_.get_logger(),
            "ControlModeConfigGuard: PX4 runs %s (nav_state %u) without the control mode the mode registered "
            "(%s): the registration's config_control_setpoints (one best-effort message) did not take effect. "
            "Without the offboard flag PX4 never takes off from the ground or the cable in this mode. "
            "Sending it again every %.1f s until PX4 applies it.",
            mode_name_.c_str(), mode_id, difference.c_str(),
            std::chrono::duration<double>(ControlModeConfigCheck::kResendPeriod).count());
    } else {
        RCLCPP_WARN_THROTTLE(  // log: throttled 5 s while the mismatch lasts
            node_.get_logger(), *node_.get_clock(), 5000,
            "ControlModeConfigGuard: PX4 still runs %s (nav_state %u) without its control mode (%s) after %d "
            "re-send(s) over %.1f s; sending it again.",
            mode_name_.c_str(), mode_id, difference.c_str(), check_.resends() - 1, check_.episode_seconds(now));
    }

    config_publisher_->publish(registered_message_);
}
