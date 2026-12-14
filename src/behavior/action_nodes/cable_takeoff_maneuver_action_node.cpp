/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <iii_drone_mission/behavior/action_nodes/cable_takeoff_maneuver_action_node.hpp>

#include <iii_drone_mission/behavior/action_nodes/follow_waypoint_path_maneuver_action_node.hpp>

#include <iii_drone_core/control/cable_clearance.hpp>
#include <iii_drone_core/utils/types.hpp>

#include <vector>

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
        InputPort<float>("target_cable_distance"),
        // Optional: the route flown after the take-off, exactly as the
        // FollowWaypointPath that flies it gets it (Leave Cable's return
        // route): Core pre-plans it from the take-off's frozen target.
        InputPort<BT::SharedQueue<iii_drone::types::point_t>>(
            "return_waypoints", "Optional: the waypoints of the route flown after the take-off."),
        InputPort<std::string>("return_frame_id", "world", "Frame of return_waypoints."),
        InputPort<float>("return_target_yaw", "Yaw of the return route (its FollowWaypointPath target_yaw)."),
        InputPort<std::vector<int>>(
            "return_stop_at_indices", "Optional: the return route's stop waypoints (its stop_at_indices).")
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

    goal.return_route_frame_id.clear();
    goal.return_route_waypoints.clear();
    BT::SharedQueue<iii_drone::types::point_t> return_waypoints;
    float return_target_yaw = 0.0F;
    if (config().input_ports.count("return_waypoints") != 0 &&
        getInput("return_waypoints", return_waypoints) && return_waypoints && !return_waypoints->empty() &&
        getInput("return_target_yaw", return_target_yaw) &&
        getInput("return_frame_id", goal.return_route_frame_id)) {
        std::vector<int> stop_at_indices;
        if (config().input_ports.count("return_stop_at_indices") != 0) {
            getInput("return_stop_at_indices", stop_at_indices);
        }
        // The same waypoints FollowWaypointPath sends for the route (its
        // default blend radius and no speed limit): Core uses the pre-plan
        // only for an identical route.
        for (std::size_t index = 0; index < return_waypoints->size(); ++index) {
            iii_drone_interfaces::msg::Waypoint waypoint;
            waypoint.position = iii_drone::types::pointMsgFromPoint(return_waypoints->at(index));
            waypoint.yaw = return_target_yaw;
            waypoint.transition_mode = FollowWaypointPathTransitionMode(
                index, return_waypoints->size(), false, 0, stop_at_indices);
            waypoint.blend_radius_m = 0.0F;
            waypoint.speed_limit_m_s = 0.0F;
            goal.return_route_waypoints.push_back(waypoint);
        }
    }

    RCLCPP_INFO(
        node_ptr_->get_logger(),
        "CableTakeoffManeuverActionNode::setManeuverGoal(): Successfully set goal with target_cable_id=%d, target_cable_distance=%f, %zu return-route waypoint(s) to pre-plan",
        goal.target_cable_id, goal.target_cable_distance, goal.return_route_waypoints.size()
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

