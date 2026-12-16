/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <iii_drone_mission/px4/modes/mission_switch_mode.hpp>
#include <iii_drone_mission/mission/capabilities.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>

using namespace iii_drone::px4;

/*****************************************************************************/
// Implementation
/*****************************************************************************/

px4_ros2::ModeBase::Settings MissionSwitchMode::ModeSettings() {
    return Settings(
        kName,
        // Never from the ground: a mission whose first mode may arm would
        // otherwise take off on a flick of the switch.
        false,
        static_cast<px4_ros2::ModeBase::ModeID>(px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_MISSION)
    );
}

MissionStartCancellations & MissionStartCancellations::Process() {
    static MissionStartCancellations instance;
    return instance;
}

void MissionStartCancellations::Note(const MissionStartCancellation & cancellation) {
    std::lock_guard<std::mutex> lock(mutex_);
    last_ = cancellation;
}

std::optional<MissionStartCancellation> MissionStartCancellations::Last() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return last_;
}

std::optional<MissionStartCancellation> MissionSwitchMode::CancelledStart(
    int requests_sent,
    bool capability_refused,
    double elapsed_s,
    const std::string & mission_id
) {
    if (requests_sent > 0 || capability_refused) {
        return std::nullopt;
    }
    MissionStartCancellation cancellation;
    cancellation.mission_id = mission_id;
    cancellation.elapsed_s = std::max(0.0, elapsed_s);
    cancellation.stamp = std::chrono::system_clock::now();
    return cancellation;
}

std::string MissionSwitchMode::Px4NavStateName(uint8_t nav_state) {
    switch (nav_state) {
        case 0: return "Manual";
        case 1: return "Altitude";
        case 2: return "Position";
        case 3: return "Mission";
        case 4: return "Hold";
        case 5: return "Return";
        case 6: return "Position slow";
        case 10: return "Acro";
        case 12: return "Descend";
        case 13: return "Termination";
        case 14: return "Offboard";
        case 15: return "Stabilized";
        case 17: return "Takeoff";
        case 18: return "Land";
        case 19: return "Follow target";
        case 20: return "Precision land";
        case 21: return "Orbit";
        case 22: return "VTOL takeoff";
        case 255: return "unknown";
        default: break;
    }
    if (nav_state >= 23 && nav_state <= 30) {
        return "External " + std::to_string(nav_state - 22);
    }
    return "nav_state " + std::to_string(nav_state);
}

std::string MissionSwitchMode::StartCancelledMessage(const MissionStartCancellation & cancellation) {
    char text[512];
    std::snprintf(
        text, sizeof(text),
        "MissionSwitchMode: Mission start cancelled: PX4 left the mission mode after %.1f s of the %.1f s hold "
        "(now %s%s); no mission started (selected mission: %s).",
        cancellation.elapsed_s, kHandoverDelaySeconds,
        Px4NavStateName(cancellation.px4_nav_state).c_str(), cancellation.disarmed ? ", disarmed" : "",
        cancellation.mission_id.empty() ? "none" : cancellation.mission_id.c_str()
    );
    return text;
}

void MissionSwitchMode::ReportStartCancelled(
    const rclcpp::Logger & logger,
    const MissionStartCancellation & cancellation
) {
    RCLCPP_WARN(logger, "%s", StartCancelledMessage(cancellation).c_str());  // log: edge pending_cancel_
    MissionStartCancellations::Process().Note(cancellation);
}

MissionSwitchMode::MissionSwitchMode(
    rclcpp::Node & node,
    std::function<px4_ros2::ModeBase::ModeID()> owned_mode_id,
    std::string mission_id
) : px4_ros2::ModeBase(node, ModeSettings(), "/"),
    owned_mode_id_(std::move(owned_mode_id)),
    mission_id_(std::move(mission_id)) {

    goto_setpoint_ = std::make_shared<px4_ros2::GotoSetpointType>(*this);
    control_mode_guard_ = std::make_shared<ControlModeConfigGuard>(node, kName);
    local_position_ = std::make_shared<px4_ros2::OdometryLocalPosition>(*this);
    // It holds a position until PX4 has switched to the mission.
    modeRequirements().local_position = true;

    vehicle_command_publisher_ = node.create_publisher<px4_msgs::msg::VehicleCommand>(
        "/fmu/in/vehicle_command",
        rclcpp::SystemDefaultsQoS()
    );

    // Names PX4's new mode for a cancelled start (onDeactivate does not say).
    vehicle_status_sub_ = node.create_subscription<px4_msgs::msg::VehicleStatus>(
        "/fmu/out/vehicle_status_v1",
        rclcpp::QoS(1).best_effort(),
        [this](px4_msgs::msg::VehicleStatus::ConstSharedPtr status) { onVehicleStatus(*status); }
    );

}

bool MissionSwitchMode::RequestDue(double since_activation_s, int requests_sent) {
    if (requests_sent >= kMaxRequests) {
        return false;
    }
    return since_activation_s >= kHandoverDelaySeconds + requests_sent * kRequestRepeatSeconds;
}

px4_msgs::msg::VehicleCommand MissionSwitchMode::OwnedModeRequest(
    px4_ros2::ModeBase::ModeID owned_mode_id,
    uint64_t timestamp_us
) {
    px4_msgs::msg::VehicleCommand command{};
    command.timestamp = timestamp_us;
    command.command = px4_msgs::msg::VehicleCommand::VEHICLE_CMD_SET_NAV_STATE;
    command.param1 = static_cast<float>(owned_mode_id);
    const float unused = std::numeric_limits<float>::quiet_NaN();
    command.param2 = unused;
    command.param3 = unused;
    command.param4 = unused;
    command.param5 = unused;
    command.param6 = unused;
    command.param7 = unused;
    // 0 addresses whichever system and component PX4 is.
    command.target_system = 0;
    command.target_component = 0;
    command.source_system = 1;
    command.source_component = 1;
    command.from_external = true;
    return command;
}

void MissionSwitchMode::requestOwnedMode() {
    // III Mission starts only a mission whose capabilities are active; else
    // it keeps holding position for the rest of this activation (it never
    // starts the mission later on its own) and says why.
    if (capability_refused_) {
        return;
    }
    const std::string capability_refusal =
        iii_drone::mission::CapabilityGate::Process().ActiveMissionRefusal();
    if (!capability_refusal.empty()) {
        RCLCPP_ERROR(
            node().get_logger(),
            "MissionSwitchMode: not starting the selected mission, holding position: %s. "
            "Select a mission that does not need it (e.g. a field flight-basics mission), "
            "or switch to Position.",
            capability_refusal.c_str()
        );
        capability_refused_ = true;
        return;
    }
    const px4_ros2::ModeBase::ModeID owned = owned_mode_id_();
    if (owned == px4_ros2::ModeBase::kModeIDInvalid) {
        RCLCPP_WARN(node().get_logger(), "MissionSwitchMode: the mission's owned mode is not registered; holding.");
        return;
    }
    const uint64_t now_us = static_cast<uint64_t>(node().get_clock()->now().nanoseconds() / 1000);
    vehicle_command_publisher_->publish(OwnedModeRequest(owned, now_us));
    ++requests_sent_;
    if (requests_sent_ == 1) {
        RCLCPP_INFO(node().get_logger(), "MissionSwitchMode: requesting the mission's owned mode %u.",
                    static_cast<unsigned>(owned));
    } else if (requests_sent_ == kMaxRequests) {
        owned_mode_refused_ = true;  // the mission executor re-registers its modes once disarmed
        RCLCPP_ERROR(
            node().get_logger(),
            "MissionSwitchMode: PX4 did not switch to the mission's owned mode %u after %d requests; "
            "holding position. Switch to Position or Hold, and check the mission in the GUI.",
            static_cast<unsigned>(owned), kMaxRequests
        );
    }
}

void MissionSwitchMode::GuardControlMode() {
    if (id() != px4_ros2::ModeBase::kModeIDInvalid) {
        control_mode_guard_->Expect(id(), goto_setpoint_->getConfiguration());
    }
}

void MissionSwitchMode::onActivate() {

    hold_position_.reset();
    hold_heading_.reset();
    if (local_position_->positionXYValid() && local_position_->positionZValid()) {
        hold_position_ = local_position_->positionNed();
        hold_heading_ = local_position_->heading();
    }

    since_activation_s_ = 0.0;
    requests_sent_ = 0;
    capability_refused_ = false;
    activated_at_ = std::chrono::steady_clock::now();

    RCLCPP_INFO(
        node().get_logger(),
        "MissionSwitchMode: Mission requested; holding for %.1f s, then starting the selected mission.",
        kHandoverDelaySeconds
    );

}

void MissionSwitchMode::onDeactivate() {
    // Left during the hold: the pilot cancelled the start (or PX4 took the
    // mode away). Reported once the vehicle status names the new mode.
    const double elapsed_s =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - activated_at_).count();
    if (auto cancellation = CancelledStart(requests_sent_, capability_refused_, elapsed_s, mission_id_)) {
        std::lock_guard<std::mutex> lock(cancel_mutex_);
        pending_cancel_ = std::move(cancellation);
    }
    hold_position_.reset();
    hold_heading_.reset();
    since_activation_s_ = 0.0;
    requests_sent_ = 0;
}

void MissionSwitchMode::onVehicleStatus(const px4_msgs::msg::VehicleStatus & status) {
    std::optional<MissionStartCancellation> report;
    {
        std::lock_guard<std::mutex> lock(cancel_mutex_);
        if (!pending_cancel_) {
            return;
        }
        const bool armed = status.arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
        if (status.nav_state == id() && armed) {
            return;  // this subscription has not seen the change yet
        }
        pending_cancel_->px4_nav_state = status.nav_state;
        pending_cancel_->disarmed = !armed;
        report = pending_cancel_;
        pending_cancel_.reset();
    }
    ReportStartCancelled(node().get_logger(), *report);
}

void MissionSwitchMode::updateSetpoint(float dt_s) {

    if (!hold_position_ && local_position_->positionXYValid() && local_position_->positionZValid()) {
        hold_position_ = local_position_->positionNed();
        hold_heading_ = local_position_->heading();
    }
    if (hold_position_) {
        goto_setpoint_->update(*hold_position_, hold_heading_);
    }

    since_activation_s_ += dt_s;
    if (RequestDue(since_activation_s_, requests_sent_)) {
        requestOwnedMode();
    }

}
