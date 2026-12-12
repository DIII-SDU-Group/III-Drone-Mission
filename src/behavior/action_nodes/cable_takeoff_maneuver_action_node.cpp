/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <iii_drone_mission/behavior/action_nodes/cable_takeoff_maneuver_action_node.hpp>

#include <iii_drone_core/control/cable_clearance.hpp>

using namespace iii_drone::behavior;
using namespace iii_drone::control::maneuver;

using namespace BT;

/*****************************************************************************/
// Implementation:
/*****************************************************************************/

CableTakeoffManeuverActionNode::CableTakeoffManeuverActionNode(
    const std::string & name, 
    const NodeConfig & conf,
    const RosNodeParams & params,
    ManeuverReferenceClient::SharedPtr maneuver_reference_client,
    iii_drone::configuration::Configuration::SharedPtr configuration
) : ManeuverActionNode<iii_drone_interfaces::action::CableTakeoff>(
        name, 
        conf, 
        params,
        maneuver_reference_client
),  configuration_(configuration) { }

PortsList CableTakeoffManeuverActionNode::providedPorts() {

    return providedManeuverActionNodePorts({
        InputPort<int>("target_cable_id"),
        InputPort<float>("target_cable_distance")
    });

}

bool CableTakeoffManeuverActionNode::setManeuverGoal(Goal & goal) {
    
    if (!getInput("target_cable_id", goal.target_cable_id)) {
        RCLCPP_WARN(node_ptr_->get_logger(), "CableTakeoffManeuverActionNode::setManeuverGoal(): Could not get target_cable_id.");
        return false;
    }

    if (!getInput("target_cable_distance", goal.target_cable_distance)) {
        RCLCPP_INFO(
            node_ptr_->get_logger(), 
            "CableTakeoffManeuverActionNode::setManeuverGoal(): Using default target cable distance."
        );
        goal.target_cable_distance = configuration_->GetParameter("/behavior/target_cable_distance").as_double();
    }

    if (goal.target_cable_id < 0) {
        RCLCPP_WARN(node_ptr_->get_logger(), "CableTakeoffManeuverActionNode::setManeuverGoal(): Invalid target_cable_id.");
        return false;
    }

    // target_cable_distance is a float32 field: a distance equal to a limit
    // may round a few ulps past it (1.2 is 1.20000005), as Core allows.
    const double min_distance = configuration_->GetParameter("/control/maneuver_controller/cable_takeoff_min_target_cable_distance").as_double();
    const double max_distance = configuration_->GetParameter("/control/maneuver_controller/cable_takeoff_max_target_cable_distance").as_double();
    if (!iii_drone::control::cable_clearance::AtLeastLimit(goal.target_cable_distance, min_distance)
        || !iii_drone::control::cable_clearance::AtMostLimit(goal.target_cable_distance, max_distance)) {

        RCLCPP_WARN(node_ptr_->get_logger(),
            "CableTakeoffManeuverActionNode::setManeuverGoal(): Target cable distance %.4f m is outside [%.4f, %.4f] m.",
            static_cast<double>(goal.target_cable_distance), min_distance, max_distance);
        return false;
    }

    RCLCPP_INFO(
        node_ptr_->get_logger(), 
        "CableTakeoffManeuverActionNode::setManeuverGoal(): Successfully set goal with target_cable_id=%d, target_cable_distance=%f",
        goal.target_cable_id, goal.target_cable_distance
    );

    return true;

}

bool CableTakeoffManeuverActionNode::shouldStopManeuverOnSuccessfulResult(
    const typename BT::RosActionNode<iii_drone_interfaces::action::CableTakeoff>::WrappedResult &
) const {

    const auto retention = retainCompletedTerminalHoldForCurrentGoal(500);
    if (retention == ManeuverReferenceClient::TerminalHoldRetention::Failed) {
        markSuccessfulResultOwnershipFailed();
        RCLCPP_ERROR(node_ptr_->get_logger(),
            "CableTakeoff terminal hold ownership could not be verified");
    }
    // Without a retained terminal hold the takeoff keeps its historical
    // stop-at-target cleanup; with one, the Core command stays live.
    return retention == ManeuverReferenceClient::TerminalHoldRetention::NoOffer;

}

