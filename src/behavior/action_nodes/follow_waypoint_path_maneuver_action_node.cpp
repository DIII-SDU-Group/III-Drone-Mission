#include <iii_drone_mission/behavior/action_nodes/follow_waypoint_path_maneuver_action_node.hpp>
#include <iii_drone_mission/mission/mission_exit.hpp>

#include <iii_drone_core/adapters/reference_adapter.hpp>
#include <iii_drone_core/utils/types.hpp>

#include <algorithm>
#include <cmath>
#include <vector>

using namespace iii_drone::behavior;
using namespace iii_drone::control;
using namespace iii_drone::control::maneuver;
using namespace iii_drone::types;

FollowWaypointPathManeuverActionNode::FollowWaypointPathManeuverActionNode(
    const std::string & name,
    const BT::NodeConfig & config,
    const BT::RosNodeParams & params,
    iii_drone::control::maneuver::ManeuverReferenceClient::SharedPtr maneuver_reference_client
) : ManeuverActionNode<Action>(name, config, params, maneuver_reference_client) {
    setGetFinalReferenceCallback(std::bind(
        &FollowWaypointPathManeuverActionNode::getFinalReference,
        this,
        std::placeholders::_1
    ));
}

BT::PortsList FollowWaypointPathManeuverActionNode::providedPorts() {
    return providedManeuverActionNodePorts({
        BT::InputPort<std::string>("frame_id"),
        BT::InputPort<BT::SharedQueue<point_t>>("waypoints"),
        BT::InputPort<int>("repeat_from_index", 0, "First waypoint in the repeating suffix."),
        BT::InputPort<float>("target_yaw"),
        BT::InputPort<bool>("repeat", true, "Repeat from repeat_from_index."),
        BT::InputPort<float>("blend_radius_m", 0.0F, "Non-positive uses configured radius."),
        BT::InputPort<float>(
            "final_yaw",
            "Optional: the yaw at the last waypoint of a non-repeating path, flown along its last segment."
        ),
        BT::InputPort<std::vector<int>>(
            "stop_at_indices",
            "Optional: waypoints the path stops at instead of blending through."
        ),
        BT::InputPort<bool>(
            "mission_end_arrival", false,
            "The mission's final maneuver: complete near the endpoint and slow (PX4 Hold takes over)."),
        BT::InputPort<std::string>("selected_route", "", "Canonical inspection route name."),
        BT::InputPort<int>("loop_route_offset", 0, "Canonical offset of waypoint zero."),
        BT::OutputPort<bool>("resume_valid"),
        BT::OutputPort<std::string>("resume_selected_route"),
        BT::OutputPort<int>("resume_waypoint_index"),
        BT::OutputPort<int>("resume_loop_start_index"),
        BT::OutputPort<int>("resume_route_offset"),
        BT::OutputPort<point_t>("resume_position"),
    });
}

bool FollowWaypointPathManeuverActionNode::setManeuverGoal(Goal & goal) {
    BT::SharedQueue<point_t> waypoints;
    int repeat_from_index = 0;
    float target_yaw = 0.0F;
    if (
        !getInput("waypoints", waypoints) || !waypoints || waypoints->empty() ||
        !getInput("repeat_from_index", repeat_from_index) ||
        !getInput("target_yaw", target_yaw)
    ) {
        return false;
    }

    if (!getInput("frame_id", goal.frame_id)) {
        return false;
    }
    getInput("repeat", goal.repeat);
    goal.mission_end_arrival = false;
    getInput("mission_end_arrival", goal.mission_end_arrival);
    if (goal.repeat) {
        goal.mission_end_arrival = false;
    }
    // The path flies at the configured interpolation limits; speed,
    // acceleration and jerk are not mission inputs.
    goal.use_final_yaw = false;
    goal.final_yaw = 0.0F;
    if (config().input_ports.count("final_yaw") != 0) {
        float final_yaw = 0.0F;
        if (!getInput("final_yaw", final_yaw) || !std::isfinite(final_yaw) || goal.repeat) {
            return false;
        }
        goal.use_final_yaw = true;
        goal.final_yaw = final_yaw;
    }
    std::vector<int> stop_at_indices;
    if (config().input_ports.count("stop_at_indices") != 0 &&
        !getInput("stop_at_indices", stop_at_indices)) {
        return false;
    }
    if (repeat_from_index < 0 || repeat_from_index >= static_cast<int>(waypoints->size())) {
        return false;
    }
    goal.repeat_from_index = static_cast<uint32_t>(repeat_from_index);

    float blend_radius = 0.0F;
    getInput("blend_radius_m", blend_radius);
    goal.waypoints.clear();
    goal.waypoints.reserve(waypoints->size());
    for (std::size_t index = 0; index < waypoints->size(); ++index) {
        iii_drone_interfaces::msg::Waypoint waypoint;
        waypoint.position = pointMsgFromPoint(waypoints->at(index));
        waypoint.yaw = target_yaw;
        waypoint.transition_mode = FollowWaypointPathTransitionMode(
            index,
            waypoints->size(),
            goal.repeat,
            static_cast<std::size_t>(repeat_from_index),
            stop_at_indices
        );
        waypoint.blend_radius_m = blend_radius;
        waypoint.speed_limit_m_s = 0.0F;
        goal.waypoints.push_back(waypoint);
    }
    return true;
}

BT::NodeStatus FollowWaypointPathManeuverActionNode::onFeedback(
    const std::shared_ptr<const Action::Feedback> feedback
) {
    std::string selected_route;
    int loop_start_index = 0;
    int loop_route_offset = 0;
    if (
        !feedback ||
        !getInput("selected_route", selected_route) || selected_route.empty() ||
        !getInput("repeat_from_index", loop_start_index) || loop_start_index < 0 ||
        !getInput("loop_route_offset", loop_route_offset) || loop_route_offset < 0
    ) {
        return BT::NodeStatus::RUNNING;
    }

    const auto & position = feedback->vehicle_pose.pose.position;
    point_t interrupted_position;
    interrupted_position << position.x, position.y, position.z;
    setOutput("resume_selected_route", selected_route);
    setOutput("resume_waypoint_index", static_cast<int>(feedback->active_waypoint_index));
    setOutput("resume_loop_start_index", loop_start_index);
    setOutput("resume_route_offset", loop_route_offset);
    setOutput("resume_position", interrupted_position);
    setOutput("resume_valid", true);
    return BT::NodeStatus::RUNNING;
}

Reference FollowWaypointPathManeuverActionNode::getFinalReference(
    const BT::RosActionNode<Action>::WrappedResult & result
) const {
    return iii_drone::adapters::ReferenceAdapter(result.result->target_reference).reference();
}

bool FollowWaypointPathManeuverActionNode::shouldStopManeuverOnSuccessfulResult(
    const typename BT::RosActionNode<Action>::WrappedResult &
) const {
    const auto retention = retainCompletedTerminalHoldForCurrentGoal(500);
    if (retention == ManeuverReferenceClient::TerminalHoldRetention::Failed) {
        markSuccessfulResultOwnershipFailed();
        RCLCPP_ERROR(node_ptr_->get_logger(),
            "FollowWaypointPath terminal hold ownership could not be verified");
    }
    return retention == ManeuverReferenceClient::TerminalHoldRetention::NoOffer;
}

void FollowWaypointPathManeuverActionNode::onHalt() {
    if (!hasCurrentGoalIdentity()) return;
    if (iii_drone::mission::missionExitClosedDispatch()) {
        // Mission Exit: PX4 owns the vehicle and Core retires every owner of
        // this consumer; there is no terminal hold to retain or prove.
        RCLCPP_INFO(node_ptr_->get_logger(),
            "FollowWaypointPath halt for Mission Exit; terminal hold released to PX4");
        clearLocalGoalBookkeeping();
        return;
    }
    // RosActionNode::halt() has already waited for cancel and result. Core
    // retains the finite stop only after its ACK and measured-motion proof.
    const auto retention = retainCompletedTerminalHoldForCurrentGoal(500);
    if (retention != ManeuverReferenceClient::TerminalHoldRetention::Retained) {
        RCLCPP_ERROR(node_ptr_->get_logger(),
            "FollowWaypointPath halt has no proved, owned finite terminal hold");
        reportTerminalRetentionFailureForCurrentGoal();
    }
    clearLocalGoalBookkeeping();
}
