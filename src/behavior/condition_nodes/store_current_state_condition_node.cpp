/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <cmath>

#include <iii_drone_mission/behavior/condition_nodes/store_current_state_condition_node.hpp>
#include <iii_drone_mission/mission/fault_injector.hpp>

using namespace iii_drone::behavior;
using namespace iii_drone::control;
using namespace iii_drone::adapters::px4;
using namespace iii_drone::types;

/*****************************************************************************/
// Implementation
/*****************************************************************************/

StoreCurrentStateConditionNode::StoreCurrentStateConditionNode(
    const std::string & name,
    const BT::NodeConfig & conf,
    const BT::RosNodeParams & params
) : BT::RosTopicSubNode<px4_msgs::msg::VehicleOdometry>(
    name, 
    conf, 
    params,
    rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().best_effort()
) { }

BT::PortsList StoreCurrentStateConditionNode::providedPorts() {
    return {
        BT::OutputPort<State>("current_state", "Current state"),
        BT::OutputPort<point_t>("current_position", "Current position"),
        BT::OutputPort<float>("current_yaw", "Current yaw"),
        BT::InputPort<point_t>("within_position", "If given: succeed only within within_position_m of it"),
        BT::InputPort<float>("within_yaw", "If given with within_position: and within within_yaw_rad of it"),
        BT::InputPort<double>("within_position_m", 0.1, "Position tolerance for within_position (m)"),
        BT::InputPort<double>("within_yaw_rad", 0.05, "Yaw tolerance for within_yaw (rad)")
    };
}

BT::NodeStatus StoreCurrentStateConditionNode::onTick(const std::shared_ptr<px4_msgs::msg::VehicleOdometry> & msg) {

    if (!msg) {
        RCLCPP_DEBUG(logger(), "StoreCurrentStateConditionNode::onTick(): Waiting for first vehicle odometry message");
        return BT::NodeStatus::FAILURE;
    }

    // Fault injection (fault-* missions only; nothing is armed otherwise).
    auto & injector = iii_drone::mission::FaultInjector::Instance();
    if (injector.AnyArmed()) {
        if (const auto effect = injector.Take(iii_drone::mission::FaultKind::CurrentStateUnavailable)) {
            RCLCPP_WARN(  // log: once-per-goal
                logger(),
                "FAULT INJECTION current_state_unavailable: %s: the vehicle state is withheld (%d)",
                name().c_str(),
                effect->effect_number
            );
            return BT::NodeStatus::FAILURE;
        }
    }

    RCLCPP_INFO(logger(), "StoreCurrentStateConditionNode::onTick(): Received message");  // log: once-per-goal

    VehicleOdometryAdapter adapter(*msg);

    State current_state = adapter.ToState();

    setOutput("current_state", current_state);
    setOutput("current_position", current_state.position());
    setOutput("current_yaw", (float)current_state.yaw());

    point_t within_position;
    if (getInput("within_position", within_position)) {
        double tolerance_m = 0.1;
        double tolerance_rad = 0.05;
        getInput("within_position_m", tolerance_m);
        getInput("within_yaw_rad", tolerance_rad);
        const double distance = (current_state.position() - within_position).norm();
        double yaw_error = 0.0;
        float within_yaw = 0.0F;
        if (getInput("within_yaw", within_yaw)) {
            yaw_error = std::abs(std::remainder(current_state.yaw() - static_cast<double>(within_yaw), 2.0 * M_PI));
        }
        const bool within = std::isfinite(distance) && distance <= tolerance_m && yaw_error <= tolerance_rad;
        RCLCPP_INFO(  // log: once-per-goal
            logger(),
            "StoreCurrentStateConditionNode::onTick(): %s: %.3f m and %.3f rad from the target (tolerance %.2f m, "
            "%.2f rad): %s",
            name().c_str(), distance, yaw_error, tolerance_m, tolerance_rad, within ? "within" : "not within");
        return within ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    }

    return BT::NodeStatus::SUCCESS;

}
