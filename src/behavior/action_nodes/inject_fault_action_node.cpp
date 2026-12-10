/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <iii_drone_mission/behavior/action_nodes/inject_fault_action_node.hpp>

using namespace BT;
using namespace iii_drone::behavior;
using iii_drone::mission::FaultKindFromName;
using iii_drone::mission::FaultKindName;
using iii_drone::mission::FaultSpec;

/*****************************************************************************/
// Implementation
/*****************************************************************************/

InjectFaultActionNode::InjectFaultActionNode(
    const std::string & name,
    const NodeConfig & config,
    std::shared_ptr<rclcpp::Node> node,
    iii_drone::mission::FaultInjector * injector
) : SyncActionNode(name, config),
    node_(std::move(node)),
    injector_(injector) {}

PortsList InjectFaultActionNode::providedPorts() {
    return {
        InputPort<std::string>(
            "fault",
            "battery_voltage_low, battery_voltage_missing, charger_status_missing, powerline_not_detected, "
            "cable_yaw_unsettled, cable_landing_aborted, gripper_not_closed, cable_takeoff_rejected, "
            "current_state_unavailable or operator_intent"
        ),
        InputPort<std::string>("mode", "Mission mode key the fault applies in."),
        InputPort<double>("delay_s", 0.0, "Delay after the mode first consults the fault."),
        InputPort<double>("duration_s", "Hard bound after arming, at most 900 s."),
        InputPort<int>("count", 0, "Effects before the fault is spent; 0 until its window ends."),
        InputPort<double>("value", 0.0, "battery_voltage_low: the injected voltage."),
        InputPort<std::string>("intent_flag", "", "operator_intent: the intent flag set to true.")
    };
}

rclcpp::Logger InjectFaultActionNode::logger() const {
    return node_ ? node_->get_logger() : rclcpp::get_logger("fault_injection");
}

// log: once-per-goal
NodeStatus InjectFaultActionNode::tick() {
    std::string fault_name;
    std::string mode;
    double duration_s = 0.0;
    if (!getInput("fault", fault_name) || !getInput("mode", mode) || !getInput("duration_s", duration_s)) {
        RCLCPP_ERROR(logger(), "InjectFault %s: fault, mode and duration_s are required", name().c_str());
        return NodeStatus::FAILURE;
    }
    const auto kind = FaultKindFromName(fault_name);
    if (!kind) {
        RCLCPP_ERROR(logger(), "InjectFault %s: unknown fault %s", name().c_str(), fault_name.c_str());
        return NodeStatus::FAILURE;
    }

    FaultSpec spec;
    spec.kind = *kind;
    spec.mode = mode;
    spec.duration_s = duration_s;
    getInput("delay_s", spec.delay_s);
    getInput("count", spec.count);
    getInput("value", spec.value);
    getInput("intent_flag", spec.intent_flag);

    std::string error;
    if (!injector_->Arm(spec, error)) {
        RCLCPP_ERROR(logger(), "InjectFault %s: not armed: %s", name().c_str(), error.c_str());
        return NodeStatus::FAILURE;
    }

    RCLCPP_WARN(
        logger(),
        "FAULT INJECTION armed by %s (mission %s): %s in mode %s, from %.1f s after the mode first "
        "consults it, for at most %.1f s, count %d%s%s",
        name().c_str(),
        injector_->PermittedMission().c_str(),
        FaultKindName(spec.kind).c_str(),
        spec.mode.c_str(),
        spec.delay_s,
        spec.duration_s,
        spec.count,
        spec.intent_flag.empty() ? "" : ", intent ",
        spec.intent_flag.c_str()
    );
    return NodeStatus::SUCCESS;
}
