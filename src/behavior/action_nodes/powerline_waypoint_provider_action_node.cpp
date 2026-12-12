/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <iii_drone_mission/behavior/action_nodes/powerline_waypoint_provider_action_node.hpp>
#include <iii_drone_mission/behavior/action_nodes/partition_point_queue_action_node.hpp>
#include <iii_drone_mission/behavior/powerline_geometry.hpp>

#include <algorithm>
#include <cmath>
#include <iterator>

using namespace iii_drone::behavior;
using namespace iii_drone::adapters;
using namespace iii_drone::control;
using namespace iii_drone::types;
using namespace iii_drone::configuration;
using namespace iii_drone::math;
using namespace BT;

namespace {
// The tree ticks at its own rate: a log on a path that repeats while the tree
// retries is throttled on this steady clock (docs/logging-conventions.md).
rclcpp::Clock & LogThrottleClock() {
    static rclcpp::Clock clock(RCL_STEADY_TIME);
    return clock;
}
}  // namespace

namespace pl_geom = iii_drone::behavior::powerline_geometry;

/*****************************************************************************/
// Implementation
/*****************************************************************************/

PowerlineWaypointProviderActionNode::PowerlineWaypointProviderActionNode(
    const std::string & name, 
    const NodeConfiguration & conf,
    tf2_ros::Buffer::SharedPtr tf_buffer,
    rclcpp::Node * node,
    Configuration::SharedPtr params,
    std::shared_ptr<CombinedDroneAwarenessCache> combined_drone_awareness,
    std::shared_ptr<WorldOriginCache> world_origin
) : SyncActionNode(name, conf),
    tf_buffer_(tf_buffer),
    node_(node),
    configuration_(params),
    combined_drone_awareness_(std::move(combined_drone_awareness)),
    world_origin_(std::move(world_origin)) {
}

PortsList PowerlineWaypointProviderActionNode::providedPorts() {

    return {
        InputPort<iii_drone_interfaces::msg::Powerline>("stored_powerline"),
        InputPort<iii_drone_interfaces::msg::LocalFrameOrigin>(
            "stored_powerline_origin",
            "PX4 origin of stored_powerline (GetPowerlineOverview); checked against the current origin."
        ),
        InputPort<iii_drone_interfaces::msg::PylonOverview>("stored_pylon_overview"),
        InputPort<State>("start_state"),
        OutputPort<SharedQueue<point_t>>("waypoints_depart"),
        OutputPort<SharedQueue<point_t>>("waypoints_return"),
        OutputPort<int>("depart_outside_boundary_index"),
        OutputPort<int>("return_outside_boundary_index"),
        OutputPort<std::vector<int>>(
            "depart_stop_indices",
            "waypoints_depart corners that must stop: their blend would cut into the corridor"
        ),
        OutputPort<std::vector<int>>(
            "return_stop_indices",
            "waypoints_return corners that must stop: their blend would cut into the corridor"
        ),
        OutputPort<float>("waypoint_target_yaw"),
        OutputPort<float>("cable_facing_yaw"),
        OutputPort<double>("corridor_axis_yaw", "World yaw of the corridor axis (pylon span, else the stored overview direction)."),
        OutputPort<int>("powerline_overview_required_line_id")
    };

}

int PowerlineWaypointProviderActionNode::lineIdForPoint(
    const PowerlineAdapter & powerline_adapter,
    const point_t & point
) const {

    for (const auto & line : powerline_adapter.single_line_adapters()) {
        if (line.position().isApprox(point, 1e-4)) {
            return line.id();
        }
    }

    return -1;

}

double PowerlineWaypointProviderActionNode::minimumWaypointZ() const {
    const double minimum_target_altitude = configuration_->GetParameter(
        "/control/maneuver_controller/minimum_target_altitude"
    ).as_double();
    const double mission_waypoint_margin = 0.5;
    const double fallback_minimum_z = minimum_target_altitude + mission_waypoint_margin;
    const auto awareness = combined_drone_awareness_->latest();
    const double ground_altitude_estimate = awareness
        ? awareness->message.ground_altitude_estimate
        : std::numeric_limits<double>::quiet_NaN();
    if (!std::isfinite(ground_altitude_estimate)) {
        RCLCPP_WARN_THROTTLE(
            node_->get_logger(), LogThrottleClock(), 5000,
            "PowerlineWaypointProviderActionNode::minimumWaypointZ(): No combined drone awareness ground estimate available; using legacy absolute minimum z %.3f",
            fallback_minimum_z
        );
        return fallback_minimum_z;
    }

    return ground_altitude_estimate + minimum_target_altitude + mission_waypoint_margin;
}

// log: once-per-goal (a SyncActionNode: one route per execution)
NodeStatus PowerlineWaypointProviderActionNode::tick() {

    // Get the stored powerline.
    iii_drone_interfaces::msg::Powerline stored_powerline;
    if (!getInput("stored_powerline", stored_powerline)) {
        RCLCPP_WARN(
            node_->get_logger(),
            "PowerlineWaypointProviderActionNode::tick(): Stored powerline not provided"
        );
        return NodeStatus::FAILURE;
    }

    State start_state;
    if (!getInput("start_state", start_state)) {
        RCLCPP_WARN(
            node_->get_logger(),
            "PowerlineWaypointProviderActionNode::tick(): Start state not provided"
        );
        return NodeStatus::FAILURE;
    }

    // The stored overviews are world coordinates of the PX4 origin they were
    // read under: refuse them if PX4 has moved its origin since.
    {
        std::optional<iii_drone_interfaces::msg::LocalFrameOrigin> powerline_origin;
        iii_drone_interfaces::msg::LocalFrameOrigin powerline_origin_value;
        if (getInput("stored_powerline_origin", powerline_origin_value)) {
            powerline_origin = powerline_origin_value;
        }
        std::optional<iii_drone_interfaces::msg::PylonOverview> pylons;
        iii_drone_interfaces::msg::PylonOverview pylons_value;
        if (getInput("stored_pylon_overview", pylons_value) && !pylons_value.pylons.empty()) {
            pylons = pylons_value;
        }
        const std::string rejection = OverviewOriginRejection(
            powerline_origin,
            pylons,
            world_origin_ ? world_origin_->latest() : std::nullopt,
            node_->now()
        );
        if (!rejection.empty()) {
            RCLCPP_ERROR(
                node_->get_logger(),
                "PowerlineWaypointProviderActionNode::tick(): Refusing the stored overview: %s; capture it again or restart the mission",
                rejection.c_str()
            );
            return NodeStatus::FAILURE;
        }
    }

    RCLCPP_INFO(
        node_->get_logger(),
        "PowerlineWaypointProviderActionNode::tick(): Computing waypoints"
    );

    PowerlineAdapter powerline_adapter(stored_powerline);

    RCLCPP_DEBUG(
        node_->get_logger(),
        "PowerlineWaypointProviderActionNode::tick(): Transforming powerline to world frame"
    );

    const std::string world_frame_id = configuration_->GetParameter("/tf/world_frame_id").as_string();
    if (!powerline_adapter.Transform(world_frame_id, tf_buffer_)) {
        RCLCPP_WARN(
            node_->get_logger(),
            "PowerlineWaypointProviderActionNode::tick(): Could not transform stored powerline to %s",
            world_frame_id.c_str()
        );
        return NodeStatus::FAILURE;
    }

    RCLCPP_DEBUG(
        node_->get_logger(),
        "PowerlineWaypointProviderActionNode::tick(): Getting powerline points."
    );

    std::vector<point_t> powerline_points = powerline_adapter.GetPoints();

    RCLCPP_DEBUG(
        node_->get_logger(),
        "PowerlineWaypointProviderActionNode::tick(): Found %lu powerline points:",
        powerline_points.size()
    );

    for (auto & point : powerline_points) {
        RCLCPP_DEBUG(
            node_->get_logger(),
            "[%f, %f, %f]",
            point[0], point[1], point[2]
        );
    }

    // for (auto & line_adapter : powerline_adapter.single_line_adapters()) {
    //     geometry_msgs::msg::PointStamped point_stamped_msg;
    //     point_stamped_msg.header.frame_id = line_adapter.frame_id();

    //     point_stamped_msg.point = pointMsgFromPoint(line_adapter.position());

    //     point_stamped_msg = tf_buffer_->transform(point_stamped_msg, "world");

    //     powerline_points.push_back(pointFromPointMsg(point_stamped_msg.point));
    // }

    RCLCPP_DEBUG(
        node_->get_logger(),
        "PowerlineWaypointProviderActionNode::tick(): Getting powerline direction."
    );

    const auto powerline_axes = pl_geom::ComputeAxes(powerline_adapter.projection_plane().normal);
    if (!powerline_axes) {
        RCLCPP_WARN(
            node_->get_logger(),
            "PowerlineWaypointProviderActionNode::tick(): Could not compute valid powerline axes"
        );
        return NodeStatus::FAILURE;
    }

    vector_t powerline_direction = powerline_axes->direction;

    pl_geom::PowerlineAxes corridor_axes = *powerline_axes;
    std::optional<point_t> pylon_a;
    std::optional<point_t> pylon_b;
    iii_drone_interfaces::msg::PylonOverview stored_pylon_overview;
    if (getInput("stored_pylon_overview", stored_pylon_overview) &&
        stored_pylon_overview.pylons.size() == 2) {
        point_t first_pylon;
        first_pylon << stored_pylon_overview.pylons.at(0).x,
            stored_pylon_overview.pylons.at(0).y, 0.0;
        point_t second_pylon;
        second_pylon << stored_pylon_overview.pylons.at(1).x,
            stored_pylon_overview.pylons.at(1).y, 0.0;

        const double max_direction_mismatch = configuration_->HasParameter(
            "/inspection_demo/max_pylon_powerline_direction_mismatch_rad"
        ) ? configuration_->GetParameter(
            "/inspection_demo/max_pylon_powerline_direction_mismatch_rad"
        ).as_double() : 0.35;
        const auto pylon_aligned_axes = pl_geom::ComputePylonAlignedAxes(
            powerline_direction,
            first_pylon,
            second_pylon
        );
        if (pylon_aligned_axes) {
            corridor_axes = *pylon_aligned_axes;
            pylon_a = first_pylon;
            pylon_b = second_pylon;
            if (!pl_geom::PylonSpanMatchesPowerlineDirection(
                    first_pylon,
                    second_pylon,
                    powerline_axes->direction_no_z,
                    max_direction_mismatch
                )) {
                RCLCPP_WARN(
                    node_->get_logger(),
                    "PowerlineWaypointProviderActionNode::tick(): Stored mapper direction differs from pylon span by more than %.3f rad; using pylon corridor direction for approach",
                    max_direction_mismatch
                );
            }
            RCLCPP_INFO(
                node_->get_logger(),
                "PowerlineWaypointProviderActionNode::tick(): Using pylon span as corridor axis [%.3f, %.3f, %.3f] instead of local mapper direction [%.3f, %.3f, %.3f]",
                corridor_axes.direction[0],
                corridor_axes.direction[1],
                corridor_axes.direction[2],
                powerline_axes->direction[0],
                powerline_axes->direction[1],
                powerline_axes->direction[2]
            );
        } else {
            RCLCPP_WARN(
                node_->get_logger(),
                "PowerlineWaypointProviderActionNode::tick(): Pylon span is degenerate; retaining stored mapper direction for approach"
            );
        }
    }

    RCLCPP_DEBUG(
        node_->get_logger(),
        "PowerlineWaypointProviderActionNode::tick(): Powerline direction:\n[%f, %f, %f]",
        powerline_direction[0], powerline_direction[1], powerline_direction[2]
    );

    // geometry_msgs::msg::Vector3Stamped powerline_direction_msg;
    // powerline_direction_msg.header.frame_id = powerline_adapter.single_line_adapters().front().frame_id();
    // powerline_direction_msg.vector = vectorMsgFromVector(powerline_direction);

    // powerline_direction_msg = tf_buffer_->transform(powerline_direction_msg, "world");

    // powerline_direction = vectorFromVectorMsg(powerline_direction_msg.vector);

    // Powerline normal is powerline direction rotated 90 degrees around the z-axis.
    RCLCPP_DEBUG(
        node_->get_logger(),
        "PowerlineWaypointProviderActionNode::tick(): Getting powerline normal."
    );
    vector_t powerline_normal = corridor_axes.cross_corridor;

    RCLCPP_DEBUG(
        node_->get_logger(),
        "PowerlineWaypointProviderActionNode::tick(): Powerline normal:\n[%f, %f, %f]",
        powerline_normal[0], powerline_normal[1], powerline_normal[2]
    );

    if (powerline_points.size() < 3) {
        RCLCPP_WARN(
            node_->get_logger(),
            "PowerlineWaypointProviderActionNode::tick(): Need at least 3 powerline points to compute cable-approach waypoints, got %lu",
            powerline_points.size()
        );
        return NodeStatus::FAILURE;
    }

    const auto highest_point = pl_geom::SelectHighestPoint(powerline_points);
    if (!highest_point) {
        RCLCPP_WARN(
            node_->get_logger(),
            "PowerlineWaypointProviderActionNode::tick(): Could not find highest powerline point"
        );
        return NodeStatus::FAILURE;
    }
    const double highest_z = (*highest_point)[2];

    // Over the top: clear every conductor's highest point in the span, not
    // the stored line's height at its capture station (the conductor sags
    // between the pylons and is higher towards them). Taken over every
    // conductor, so conductors of equal height (no single top conductor)
    // give the same altitude whichever counts as the top.
    const double top_clearance_m = configuration_->GetParameter("/behavior/top_clearance_m").as_double();
    const double sag_ratio = configuration_->GetParameter("/behavior/top_crossing_sag_ratio").as_double();
    const double unknown_span_sag_m =
        configuration_->GetParameter("/behavior/top_crossing_unknown_span_sag_m").as_double();
    std::size_t top_crossing_conductor = 0;
    const double top_crossing_z = pl_geom::TopCrossingAltitudeOverConductors(
        powerline_points, pylon_a, pylon_b, sag_ratio, unknown_span_sag_m, top_clearance_m,
        &top_crossing_conductor);
    const auto & top_crossing_line = powerline_points.at(top_crossing_conductor);
    RCLCPP_INFO(
        node_->get_logger(),
        "PowerlineWaypointProviderActionNode::tick(): Over-the-top crossing altitude %.3f = top line %.3f + sag rise %.3f (%s) + top clearance %.3f",
        top_crossing_z,
        static_cast<double>(top_crossing_line[2]),
        pl_geom::TopConductorSagRise(top_crossing_line, pylon_a, pylon_b, sag_ratio, unknown_span_sag_m),
        (pylon_a && pylon_b) ? "pylon span" : "no pylon span: fixed allowance",
        top_clearance_m
    );

    // Find the start position (TF, else odometry).
    point_t start_state_position = start_state.position();
    const std::string drone_frame_id = configuration_->GetParameter("/tf/drone_frame_id").as_string();
    try {
        const auto world_T_drone_msg = tf_buffer_->lookupTransform(
            world_frame_id,
            drone_frame_id,
            tf2::TimePointZero
        );
        const point_t tf_start_state_position = vectorFromTransformMsg(world_T_drone_msg.transform);
        RCLCPP_DEBUG(
            node_->get_logger(),
            "PowerlineWaypointProviderActionNode::tick(): Using TF start position [%f, %f, %f] instead of odometry state position [%f, %f, %f]",
            tf_start_state_position[0],
            tf_start_state_position[1],
            tf_start_state_position[2],
            start_state_position[0],
            start_state_position[1],
            start_state_position[2]
        );
        start_state_position = tf_start_state_position;
    } catch (tf2::TransformException & ex) {
        RCLCPP_WARN(
            node_->get_logger(),
            "PowerlineWaypointProviderActionNode::tick(): Could not lookup %s -> %s transform for start position, falling back to odometry state: %s",
            world_frame_id.c_str(),
            drone_frame_id.c_str(),
            ex.what()
        );
    }

    const vector_t powerline_normal_no_z = corridor_axes.cross_corridor_no_z;
    const vector_t powerline_direction_no_z = corridor_axes.direction_no_z;

    // A start inside the corridor but beyond the pylon span climbs straight
    // up to the crossing altitude first (PlanPowerlineApproach).
    bool start_beyond_pylon_span = false;
    double start_along = 0.0;
    double min_pylon_along = 0.0;
    double max_pylon_along = 0.0;
    double pylon_span_margin = 0.0;
    if (pylon_a && pylon_b) {
        point_t start_xy = start_state_position;
        start_xy[2] = 0.0F;
        const double pylon_a_along = pylon_a->dot(powerline_direction_no_z);
        const double pylon_b_along = pylon_b->dot(powerline_direction_no_z);
        start_along = start_xy.dot(powerline_direction_no_z);
        min_pylon_along = std::min(pylon_a_along, pylon_b_along);
        max_pylon_along = std::max(pylon_a_along, pylon_b_along);
        pylon_span_margin = configuration_->HasParameter("/inspection_demo/pylon_span_margin_m")
            ? configuration_->GetParameter("/inspection_demo/pylon_span_margin_m").as_double()
            : 0.0;
        start_beyond_pylon_span =
            start_along < (min_pylon_along - pylon_span_margin) ||
            start_along > (max_pylon_along + pylon_span_margin);
    }

    // The corridor frame and the route, from values a few centimetres of
    // overview noise cannot reorder (powerline_geometry.hpp, "The corridor
    // frame"). Every parameter is read here, at use.
    const double inside_corridor_threshold_m =
        configuration_->GetParameter("/behavior/inside_powerline_xy_distance_threshold_m").as_double();
    const double minimum_target_altitude = configuration_->GetParameter(
        "/control/maneuver_controller/minimum_target_altitude"
    ).as_double();
    pl_geom::ApproachPlanInputs plan_inputs;
    plan_inputs.conductors = powerline_points;
    plan_inputs.cross_corridor_no_z = powerline_normal_no_z;
    plan_inputs.direction_no_z = powerline_direction_no_z;
    plan_inputs.start = start_state_position;
    plan_inputs.top_crossing_z = top_crossing_z;
    plan_inputs.highest_z = highest_z;
    plan_inputs.top_clearance_m = top_clearance_m;
    plan_inputs.inside_corridor_threshold_m = inside_corridor_threshold_m;
    plan_inputs.completion_tolerance_m = configuration_->GetParameter(
        "/control/maneuver_controller/reached_position_euclidean_distance_threshold").as_double();
    plan_inputs.horizontal_clearance_m =
        configuration_->GetParameter("/behavior/horizontal_clearance_m").as_double();
    // The corridor boundary waypoints lie at least one blend radius outside
    // the band, so the boundary corner blends (no stop there).
    plan_inputs.blend_radius_m = configuration_->GetParameter(
        "/control/maneuver_controller/fly_to_position_blend_radius").as_double();
    plan_inputs.under_cable_clearance_m =
        configuration_->GetParameter("/behavior/under_cable_clearance_m").as_double();
    plan_inputs.minimum_waypoint_z = minimumWaypointZ();
    plan_inputs.start_beyond_pylon_span = start_beyond_pylon_span;
    const auto plan = pl_geom::PlanPowerlineApproach(plan_inputs);
    if (!plan) {
        RCLCPP_ERROR(
            node_->get_logger(),
            "PowerlineWaypointProviderActionNode::tick(): Cannot plan the approach: no corridor frame from %lu conductors or no finite outside-corridor clearance points",
            powerline_points.size()
        );
        return NodeStatus::FAILURE;
    }
    const auto & frame = plan->frame;

    // The frame decision, once per route plan: what a changed route class
    // between two flights is read from.
    RCLCPP_INFO(  // log: once-per-goal
        node_->get_logger(),
        "PowerlineWaypointProviderActionNode::tick(): Corridor frame: %s",
        pl_geom::DescribeCorridorFrame(frame).c_str()
    );
    const auto & classification = plan->start_classification;
    RCLCPP_INFO(
        node_->get_logger(),
        "PowerlineWaypointProviderActionNode::tick(): Corridor classification: lateral_distance=%.3f threshold=%.3f start_dot=%.3f positive_limit=%.3f negative_limit=%.3f start_positive=%s start_negative=%s start_z=%.3f highest_z=%.3f",
        classification.lateral_distance_to_middle,
        inside_corridor_threshold_m,
        classification.start_cross_dot,
        classification.positive_outer_cross_dot,
        classification.negative_outer_cross_dot,
        classification.on_positive_outer_side ? "true" : "false",
        classification.on_negative_outer_side ? "true" : "false",
        static_cast<double>(start_state_position[2]),
        highest_z
    );
    if (plan->vertical_escape) {
        RCLCPP_INFO(
            node_->get_logger(),
            "PowerlineWaypointProviderActionNode::tick(): Pylon-aware route: start is inside corridor but beyond pylon span (start_along=%.3f span=[%.3f, %.3f] margin=%.3f); forcing top-clearance escape.",
            start_along,
            min_pylon_along,
            max_pylon_along,
            pylon_span_margin
        );
    }

    const point_t & under_cable_target_line_point = plan->target;
    const int powerline_overview_required_line_id = lineIdForPoint(powerline_adapter, under_cable_target_line_point);
    if (powerline_overview_required_line_id < 0) {
        RCLCPP_WARN(
            node_->get_logger(),
            "PowerlineWaypointProviderActionNode::tick(): Failed to resolve under-cable target line id"
        );
        return NodeStatus::FAILURE;
    }

    // Transit preserves the start heading (waypoint_target_yaw below), so the
    // alignment at the sensing position starts from start_state.yaw(). Only
    // the cable axis matters: fold the cable-facing yaw to the nearer of
    // facing and facing + pi, a turn of at most 90 degrees.
    const auto sensing_position_yaw = pl_geom::ComputeSensingPositionYaw(
        powerline_normal_no_z,
        frame.positive_is_entry,
        start_state.yaw()
    );
    if (!sensing_position_yaw) {
        RCLCPP_WARN(
            node_->get_logger(),
            "PowerlineWaypointProviderActionNode::tick(): Could not compute a cable-facing yaw from the cross-corridor axis"
        );
        return NodeStatus::FAILURE;
    }
    const double waypoint_target_yaw = sensing_position_yaw->folded_yaw;

    // Preserve the vehicle heading during transit. A large yaw step on the
    // first blended waypoint can prevent the maneuver handoff from producing
    // references. Align with the cable axis only at the final sensing position.
    setOutput("waypoint_target_yaw", static_cast<float>(start_state.yaw()));
    setOutput("cable_facing_yaw", static_cast<float>(waypoint_target_yaw));
    setOutput("corridor_axis_yaw", std::atan2(
        static_cast<double>(corridor_axes.direction[1]),
        static_cast<double>(corridor_axes.direction[0])));
    setOutput("powerline_overview_required_line_id", powerline_overview_required_line_id);
    RCLCPP_INFO(
        node_->get_logger(),
        "PowerlineWaypointProviderActionNode::tick(): Under-cable target overview line id: %d point=[%.3f, %.3f, %.3f] start_yaw=%.3f raw_cable_facing_yaw=%.3f cable_facing_yaw=%.3f (folded to the cable axis)",
        powerline_overview_required_line_id,
        under_cable_target_line_point[0],
        under_cable_target_line_point[1],
        under_cable_target_line_point[2],
        start_state.yaw(),
        sensing_position_yaw->raw_yaw,
        waypoint_target_yaw
    );

    for (const auto & raised : plan->raised) {
        RCLCPP_INFO(
            node_->get_logger(),
            "PowerlineWaypointProviderActionNode::tick(): Raising %s[%lu] altitude from %.3f to %.3f to satisfy fly-to-position minimum target altitude %.3f above current ground estimate with mission waypoint margin",
            raised.route,
            raised.index,
            raised.from_z,
            raised.to_z,
            minimum_target_altitude
        );
    }
    if (plan->boundary) {
        RCLCPP_INFO(
            node_->get_logger(),
            "PowerlineWaypointProviderActionNode::tick(): Route %s%s: corridor boundary waypoint %.3f m from the band centre (%.3f m outside the entry outer conductor; band +-%.3f m)",
            pl_geom::ApproachRouteKindName(plan->kind),
            plan->vertical_escape ? " after a vertical escape" : "",
            plan->boundary_lateral,
            std::abs(plan->boundary_lateral) - std::abs(
                frame.positive_is_entry ? frame.positive.outer_lateral : frame.negative.outer_lateral),
            inside_corridor_threshold_m
        );
    } else {
        RCLCPP_INFO(
            node_->get_logger(),
            "PowerlineWaypointProviderActionNode::tick(): Route %s: no corridor boundary waypoint (through the passage at %.3f m from the band centre)",
            pl_geom::ApproachRouteKindName(plan->kind),
            frame.passage_lateral
        );
    }
    if (plan->boundary && plan->depart_outside_boundary_index < 0) {
        RCLCPP_WARN(
            node_->get_logger(),
            "PowerlineWaypointProviderActionNode::tick(): Clearance candidate is not a valid outside corridor boundary (lateral distance=%.3f m, threshold=%.3f m); retaining individual FlyToPosition waypoints",
            std::abs(plan->boundary_lateral),
            inside_corridor_threshold_m
        );
    }

    auto shared_queue_depart = std::make_shared<std::deque<point_t>>(plan->depart.begin(), plan->depart.end());
    auto shared_queue_return = std::make_shared<std::deque<point_t>>(
        plan->return_route.begin(), plan->return_route.end());
    setOutput("waypoints_depart", shared_queue_depart);
    setOutput("waypoints_return", shared_queue_return);
    setOutput("depart_outside_boundary_index", plan->depart_outside_boundary_index);
    setOutput("return_outside_boundary_index", plan->return_outside_boundary_index);

    // Both routes are flown as one blended FollowWaypointPath. A blended
    // corner may never cut into the corridor where the straight route does
    // not: a corner whose blend would stops instead. Each stop is a planned
    // rest of the path's reference: name the geometry that forced it, so the
    // flight record explains the rest.
    const auto log_stops = [&](const char * route, const std::optional<point_t> & start,
                               const std::vector<point_t> & points, const std::vector<int> & indices) {
        for (const auto index : indices) {
            RCLCPP_INFO(node_->get_logger(),  // log: once-per-goal (one line per planned stop)
                "PowerlineWaypointProviderActionNode::tick(): %s[%d] stops: a blend there would cut into the corridor (%s)",
                route, index, pl_geom::DescribeCornerStop(
                    start, points, static_cast<std::size_t>(index), plan_inputs.blend_radius_m,
                    frame.band_centre, powerline_normal_no_z, inside_corridor_threshold_m,
                    plan->minimum_over_corridor_z).c_str());
        }
    };
    log_stops("depart", start_state_position, plan->depart, plan->depart_stop_indices);
    log_stops("return", std::nullopt, plan->return_route, plan->return_stop_indices);
    setOutput("depart_stop_indices", plan->depart_stop_indices);
    setOutput("return_stop_indices", plan->return_stop_indices);

    auto log_waypoints = [&](const char * label, const SharedQueue<point_t> & queue) {
        RCLCPP_INFO(
            node_->get_logger(),
            "PowerlineWaypointProviderActionNode::tick(): %s waypoint count=%lu",
            label,
            queue->size()
        );
        for (size_t i = 0; i < queue->size(); ++i) {
            const auto & point = queue->at(i);
            RCLCPP_DEBUG(
                node_->get_logger(),
                "PowerlineWaypointProviderActionNode::tick(): %s[%lu]=[%.3f, %.3f, %.3f]",
                label,
                i,
                point[0],
                point[1],
                point[2]
            );
        }
    };
    log_waypoints("depart", shared_queue_depart);
    log_waypoints("return", shared_queue_return);

    return NodeStatus::SUCCESS;

}

// SharedQueue<point_t> PowerlineWaypointProviderActionNode::applyLinearInterpolation(
//     SharedQueue<point_t> points
// ) {

//     float interpolation_segment_distance = configuration_->GetParameter("/behavior/interpolation_segment_distance_m").as_double();

//     SharedQueue<point_t> interpolated_points = std::make_shared<std::deque<point_t>>();

//     for (size_t i = 0; i < points->size() - 1; i++) {
//         point_t start_point = points->at(i);
//         point_t end_point = points->at(i + 1);

//         vector_t displacement = end_point - start_point;
//         // Inside the loop where you calculate the displacement and distance

//         float distance = displacement.norm();

//         // Calculate the initial number of segments
//         float initial_segments = distance / interpolation_segment_distance;

//         // Round to the nearest whole number to get an integer number of segments
//         int segments = std::round(initial_segments);

//         // If segments is 0, it means the distance is smaller than the interpolation segment distance.
//         // In this case, set segments to 1 to ensure at least one segment.
//         if (segments == 0) segments = 1;

//         // Recalculate the segment distance so that it divides the total distance exactly
//         float adjusted_segment_distance = distance / segments;

//         // Now use adjusted_segment_distance for interpolation
//         for (int j = 0; j < segments; j++) {
//             point_t interpolated_point = start_point + (j * adjusted_segment_distance / distance) * displacement;
//             interpolated_points->push_back(interpolated_point);
//         }

//         // Make sure to add the last point to the interpolated points
//         interpolated_points->push_back(end_point);
//     }

//     return interpolated_points;

// }
