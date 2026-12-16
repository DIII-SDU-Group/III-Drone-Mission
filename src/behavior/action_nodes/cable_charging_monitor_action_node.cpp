/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <iii_drone_mission/behavior/action_nodes/cable_charging_monitor_action_node.hpp>
#include <iii_drone_mission/mission/fault_injector.hpp>

using namespace iii_drone::behavior;
using namespace iii_drone::configuration;
using namespace BT;

/*****************************************************************************/
// Implementation
/*****************************************************************************/

CableChargingMonitorActionNode::CableChargingMonitorActionNode(
    const std::string & name,
    const NodeConfig & config,
    std::shared_ptr<rclcpp::Node> node,
    Configuration::SharedPtr configuration,
    BT::Blackboard::Ptr global_blackboard
) : StatefulActionNode(name, config),
    node_(node),
    configuration_(configuration),
    global_blackboard_(global_blackboard),
    charger_status_(
        *node_,
        "/payload/charger_gripper/charger_status",
        rclcpp::QoS(rclcpp::KeepLast(1)).best_effort()
    ),
    battery_voltage_(
        *node_,
        "/payload/charger_gripper/battery_voltage",
        rclcpp::QoS(rclcpp::KeepLast(1)).best_effort()
    ),
    start_time_(0, 0, node_->get_clock()->get_clock_type())
{
}

PortsList CableChargingMonitorActionNode::providedPorts() {
    return {
        InputPort<double>("minimum_stay_on_cable_s", -1.0, "Override normal minimum charging dwell.")
    };
}

double CableChargingMonitorActionNode::parameterOr(
    const std::string & name,
    double fallback
) const {
    if (configuration_ && configuration_->HasParameter(name)) {
        return configuration_->GetParameter(name).as_double();
    }
    return fallback;
}

bool CableChargingMonitorActionNode::boolParameterOr(
    const std::string & name,
    bool fallback
) const {
    if (configuration_ && configuration_->HasParameter(name)) {
        return configuration_->GetParameter(name).as_bool();
    }
    return fallback;
}

bool CableChargingMonitorActionNode::blackboardBool(
    const std::string & key,
    bool fallback
) const {
    bool value = fallback;
    // The Cable Charging executor retains its local blackboard between
    // cycles. An Inspection intent can update the shared flag after the
    // previous Cable Charging cycle wrote a local false value, so read the
    // shared value first to avoid shadowing the new cross-mode intent.
    if (global_blackboard_ && global_blackboard_->get(key, value)) {
        return value;
    }
    if (config().blackboard && config().blackboard->get(key, value)) {
        return value;
    }
    return fallback;
}

NodeStatus CableChargingMonitorActionNode::onStart() {
    start_time_ = node_->get_clock()->now();
    stop_voltage_logged_ = false;
    return evaluateChargingState();
}

NodeStatus CableChargingMonitorActionNode::onRunning() {
    return evaluateChargingState();
}

void CableChargingMonitorActionNode::onHalted() {
    start_time_ = rclcpp::Time(0, 0, node_->get_clock()->get_clock_type());
}

NodeStatus CableChargingMonitorActionNode::evaluateChargingState() {
    const rclcpp::Time now = node_->get_clock()->now();
    if (start_time_.nanoseconds() == 0) {
        start_time_ = now;
    }

    if (blackboardBool("charging.interrupt_requested", false)) {
        // An explicit operator intent, not an anomaly.
        RCLCPP_INFO(node_->get_logger(), "CableChargingMonitorActionNode::evaluateChargingState(): Charging interrupted by runtime intent.");  // log: once-per-goal
        return NodeStatus::SUCCESS;
    }

    double minimum_stay_s = parameterOr("/cable_charging/minimum_stay_on_cable_s", 10.0);
    double input_minimum_stay_s = -1.0;
    if (getInput("minimum_stay_on_cable_s", input_minimum_stay_s) && input_minimum_stay_s >= 0.0) {
        minimum_stay_s = input_minimum_stay_s;
    }

    const double dwell_s = (now - start_time_).seconds();
    if (dwell_s < minimum_stay_s) {
        return NodeStatus::RUNNING;
    }

    const bool mission_bypass_battery_checks = boolParameterOr("/mission/bypass_battery_checks", false);
    const bool bypass_full_check =
        mission_bypass_battery_checks ||
        blackboardBool("charging.bypass_battery_full_check", false) ||
        blackboardBool("charging.stay_on_cable", false);

    if (bypass_full_check) {
        return NodeStatus::RUNNING;
    }

    auto charger_status = charger_status_.latest();
    // Fault injection (fault-* missions only; nothing is armed otherwise).
    auto & injector = iii_drone::mission::FaultInjector::Instance();
    if (injector.AnyArmed() && injector.Take(iii_drone::mission::FaultKind::ChargerStatusMissing)) {
        RCLCPP_WARN_THROTTLE(
            node_->get_logger(), *node_->get_clock(), 5000,
            "FAULT INJECTION charger_status_missing: the charger status is withheld"
        );
        charger_status.reset();
    }
    if (!charger_status) {
        RCLCPP_WARN_THROTTLE(
            node_->get_logger(),
            *node_->get_clock(),
            5000,
            "CableChargingMonitorActionNode::evaluateChargingState(): Waiting for charger status."
        );
        return NodeStatus::RUNNING;
    }

    // Field 2026-12-16: charging may end at a chosen battery voltage before
    // the board's own full (25.20 V); 0 disables it. A fresh reading only.
    const double stop_voltage_v = parameterOr("/cable_charging/stop_battery_voltage_v", 0.0);
    if (stop_voltage_v > 0.0) {
        const auto voltage = battery_voltage_.latest();
        const double max_age_s = parameterOr("/inspection_demo/battery_topic_timeout_s", 3.5);
        if (voltage && (now - voltage->receive_time).seconds() <= max_age_s &&
            static_cast<double>(voltage->message.data) >= stop_voltage_v) {
            if (!stop_voltage_logged_) {
                stop_voltage_logged_ = true;
                RCLCPP_INFO(  // log: edge stop_voltage_logged_
                    node_->get_logger(),
                    "CableChargingMonitorActionNode::evaluateChargingState(): battery %.2f V reached the charging "
                    "stop voltage %.2f V after %.2f s.",
                    static_cast<double>(voltage->message.data), stop_voltage_v, dwell_s);
            }
            return NodeStatus::SUCCESS;
        }
    }
    if (charger_status->message.charger_status == magnetic_charger_gripper_interfaces::msg::ChargerStatus::CHARGER_STATUS_FULLY_CHARGED) {
        RCLCPP_INFO(  // log: once-per-goal
            node_->get_logger(),
            "CableChargingMonitorActionNode::evaluateChargingState(): Charger reports fully charged after %.2f s.",
            dwell_s
        );
        return NodeStatus::SUCCESS;
    }

    return NodeStatus::RUNNING;
}
