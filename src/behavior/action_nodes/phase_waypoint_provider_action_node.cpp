#include <sstream>

#include <iii_drone_core/control/cable_clearance.hpp>
/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <iii_drone_mission/behavior/action_nodes/phase_waypoint_provider_action_node.hpp>
#include <iii_drone_mission/behavior/powerline_geometry.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <iterator>
#include <limits>
#include <vector>

using namespace iii_drone::adapters;
using namespace iii_drone::behavior;
using namespace iii_drone::configuration;
using namespace iii_drone::control;
using namespace iii_drone::types;
using namespace BT;
namespace pl_geom = iii_drone::behavior::powerline_geometry;

/*****************************************************************************/
// Helpers
/*****************************************************************************/

namespace {

    constexpr double kPointEpsilonM = 1e-4;
    constexpr double kPylonAxisWarningDeg = 3.0;

    point_t xyOnly(point_t point) {
        point[2] = 0.0;
        return point;
    }

    void appendIfMoved(
        std::deque<point_t> & queue,
        const point_t & point,
        const point_t & start_position
    ) {
        const point_t & previous = queue.empty() ? start_position : queue.back();
        if ((previous - point).norm() >= kPointEpsilonM) {
            queue.push_back(point);
        }
    }

    vector_t unitDirection(const vector_t & direction) {
        const double norm = direction.norm();
        return norm > kPointEpsilonM ? vector_t(direction / norm) : vector_t(vector_t::UnitX());
    }

    double distanceToConductor(
        const point_t & point,
        const point_t & conductor,
        const vector_t & unit_direction
    ) {
        const vector_t delta = point - conductor;
        return (delta - delta.dot(unit_direction) * unit_direction).norm();
    }

    // Exact closest approach of segment a-b to any conductor (as the
    // cable-aware planner measures its edges; samples miss the closest point
    // between two of them).
    double segmentClearance(
        const point_t & a,
        const point_t & b,
        const std::vector<point_t> & conductors,
        const vector_t & unit_direction,
        std::size_t * closest_conductor = nullptr
    ) {
        namespace cable_clearance = iii_drone::control::cable_clearance;
        const Eigen::Vector3d direction = unit_direction.cast<double>().normalized();
        double minimum = std::numeric_limits<double>::infinity();
        for (std::size_t k = 0; k < conductors.size(); ++k) {
            const double distance = cable_clearance::ClosestApproach(
                a.cast<double>(), b.cast<double>(), conductors[k].cast<double>(), direction).distance_m;
            if (distance < minimum) {
                minimum = distance;
                if (closest_conductor) *closest_conductor = k;
            }
        }
        return minimum;
    }

    struct RouteCandidate {
        std::array<point_t, 8> waypoints;
        std::string name;
        bool starts_on_positive_side = false;
    };

    // The corridor sides (powerline_geometry SplitCorridorSides): the top
    // conductor is the cross-section reference and belongs to neither side;
    // the others belong to the side of the band centre (the middle of the
    // conductors' spread) they lie on. Both are stable against a few
    // centimetres of overview noise; the earlier largest-gap split and the
    // "central top conductor" fraction were not (N85).
    std::optional<pl_geom::PowerlineSideSplit> splitInspectionSideConductors(
        const std::vector<point_t> & points,
        const vector_t & cross_corridor_no_z
    ) {
        return pl_geom::SplitCorridorSides(points, cross_corridor_no_z);
    }

} // namespace

/*****************************************************************************/
// Route generation
/*****************************************************************************/

CorridorInspectionEligibility iii_drone::behavior::EvaluateCorridorInspectionStart(
    const std::vector<point_t> & powerline_points,
    const vector_t & powerline_direction,
    const point_t & pylon_a,
    const point_t & pylon_b,
    const point_t & start_position,
    double inspection_clearance_m,
    double pylon_end_clearance_m,
    double pylon_structure_extent_m,
    double pylon_span_margin_m,
    double max_pylon_direction_mismatch_rad
) {
    CorridorInspectionEligibility result;
    result.required_lateral_clearance_m = inspection_clearance_m;
    result.pylon_span_margin_m = pylon_span_margin_m;
    if (
        powerline_points.size() < 2 ||
        inspection_clearance_m <= 0.0 ||
        pylon_end_clearance_m <= 0.0 ||
        pylon_structure_extent_m < 0.0 ||
        pylon_span_margin_m < 0.0
    ) {
        result.failure_reasons.push_back("inspection geometry or configuration is invalid");
        return result;
    }

    const auto powerline_axes = pl_geom::ComputeAxes(powerline_direction);
    if (!powerline_axes) {
        result.failure_reasons.push_back("powerline direction is invalid");
        return result;
    }
    if (!pl_geom::PylonSpanMatchesPowerlineDirection(
        pylon_a,
        pylon_b,
        powerline_axes->direction_no_z,
        max_pylon_direction_mismatch_rad
    )) {
        result.failure_reasons.push_back("pylon span does not follow the powerline direction");
        return result;
    }

    vector_t corridor_direction = xyOnly(pylon_b - pylon_a);
    if (corridor_direction.dot(powerline_axes->direction_no_z) < 0.0) {
        corridor_direction *= -1.0;
    }
    const auto axes = pl_geom::ComputeAxes(corridor_direction);
    if (!axes) {
        result.failure_reasons.push_back("pylon positions do not define a corridor");
        return result;
    }
    const auto side_split = splitInspectionSideConductors(
        powerline_points,
        axes->cross_corridor_no_z
    );
    if (!side_split) {
        result.failure_reasons.push_back("conductors cannot be split into corridor sides");
        return result;
    }
    const auto positive_outer = pl_geom::OutermostLateralPoint(
        side_split->positive_points,
        axes->cross_corridor_no_z,
        true
    );
    const auto negative_outer = pl_geom::OutermostLateralPoint(
        side_split->negative_points,
        axes->cross_corridor_no_z,
        false
    );
    const auto positive_highest = pl_geom::SelectHighestPoint(side_split->positive_points);
    const auto negative_highest = pl_geom::SelectHighestPoint(side_split->negative_points);
    if (!positive_outer || !negative_outer || !positive_highest || !negative_highest) {
        result.failure_reasons.push_back("outer or top side conductors are unavailable");
        return result;
    }

    point_t pylon_start = pylon_a;
    point_t pylon_end = pylon_b;
    if ((xyOnly(pylon_end) - xyOnly(pylon_start)).dot(axes->direction_no_z) < 0.0) {
        std::swap(pylon_start, pylon_end);
    }
    const double pylon_start_along = xyOnly(pylon_start).dot(axes->direction_no_z);
    const double pylon_end_along = xyOnly(pylon_end).dot(axes->direction_no_z);
    const double current_along = xyOnly(start_position).dot(axes->direction_no_z);
    const double permitted_start = pylon_start_along - pylon_span_margin_m;
    const double permitted_end = pylon_end_along + pylon_span_margin_m;
    result.distance_from_start_boundary_m = current_along - permitted_start;
    result.distance_to_end_boundary_m = permitted_end - current_along;
    result.between_pylons =
        result.distance_from_start_boundary_m >= -kPointEpsilonM &&
        result.distance_to_end_boundary_m >= -kPointEpsilonM;

    const double start_cross = xyOnly(start_position).dot(axes->cross_corridor_no_z);
    const double positive_outer_cross = xyOnly(*positive_outer).dot(axes->cross_corridor_no_z);
    const double negative_outer_cross = xyOnly(*negative_outer).dot(axes->cross_corridor_no_z);
    const double middle_cross = xyOnly(side_split->middle_point).dot(axes->cross_corridor_no_z);
    const bool positive_side = start_cross >= middle_cross;
    result.side = positive_side ? "positive" : "negative";
    result.measured_lateral_clearance_m = positive_side
        ? start_cross - positive_outer_cross
        : negative_outer_cross - start_cross;

    const double route_start_along = pylon_start_along +
        pylon_structure_extent_m + pylon_end_clearance_m;
    const double route_end_along = pylon_end_along -
        pylon_structure_extent_m - pylon_end_clearance_m;
    if (route_start_along >= route_end_along) {
        result.failure_reasons.push_back("pylon span is too short for the configured endpoint clearances");
        return result;
    }
    result.evaluable = true;
    if (!result.between_pylons) {
        result.failure_reasons.push_back("aircraft is outside the permitted longitudinal pylon span");
    }
    if (result.measured_lateral_clearance_m + kPointEpsilonM < inspection_clearance_m) {
        result.failure_reasons.push_back(
            "aircraft is inside the corridor or lacks the required outer-conductor clearance"
        );
    }

    const double ingress_along = std::clamp(current_along, route_start_along, route_end_along);
    const double ingress_cross = positive_side
        ? positive_outer_cross + inspection_clearance_m
        : negative_outer_cross - inspection_clearance_m;
    result.ingress_point =
        axes->direction_no_z * ingress_along + axes->cross_corridor_no_z * ingress_cross;
    result.ingress_point[2] = positive_side ? (*positive_highest)[2] : (*negative_highest)[2];
    result.ingress_point_valid = true;
    result.eligible = result.failure_reasons.empty();
    return result;
}

std::optional<CorridorInspectionRoute> iii_drone::behavior::BuildCorridorInspectionRoute(
    const std::vector<point_t> & powerline_points,
    const vector_t & powerline_direction,
    const point_t & pylon_a,
    const point_t & pylon_b,
    const point_t & start_position,
    double inspection_clearance_m,
    double pylon_end_clearance_m,
    double pylon_structure_extent_m,
    double under_cable_clearance_m,
    double inside_corridor_threshold_m,
    double pylon_span_margin_m,
    double max_pylon_direction_mismatch_rad,
    const std::optional<CorridorInspectionResume> & resume,
    double resume_position_tolerance_m,
    std::string * failure_reason
) {
    const auto fail = [failure_reason](const std::string & reason)
        -> std::optional<CorridorInspectionRoute> {
        if (failure_reason) *failure_reason = reason;
        return std::nullopt;
    };
    (void)under_cable_clearance_m;
    (void)inside_corridor_threshold_m;
    if (
        powerline_points.size() < 2 ||
        inspection_clearance_m <= 0.0 ||
        pylon_end_clearance_m <= 0.0 ||
        pylon_structure_extent_m < 0.0 ||
        under_cable_clearance_m < 0.0
    ) {
        return fail("inspection geometry or configuration is invalid");
    }

    const auto powerline_axes = pl_geom::ComputeAxes(powerline_direction);
    const auto highest_conductor = pl_geom::SelectHighestPoint(powerline_points);
    if (!powerline_axes || !highest_conductor) {
        return fail("powerline direction or conductors are invalid");
    }

    if (!pl_geom::PylonSpanMatchesPowerlineDirection(
        pylon_a,
        pylon_b,
        powerline_axes->direction_no_z,
        max_pylon_direction_mismatch_rad
    )) {
        return fail("pylon span does not follow the powerline direction");
    }

    vector_t corridor_direction = xyOnly(pylon_b - pylon_a);
    if (corridor_direction.dot(powerline_axes->direction_no_z) < 0.0) {
        corridor_direction *= -1.0;
    }
    const auto axes = pl_geom::ComputeAxes(corridor_direction);
    if (!axes) {
        return fail("pylon positions do not define a corridor");
    }

    const auto side_split = splitInspectionSideConductors(
        powerline_points,
        axes->cross_corridor_no_z
    );
    if (!side_split) {
        return fail("conductors cannot be split into corridor sides");
    }

    const auto positive_outer = pl_geom::OutermostLateralPoint(
        side_split->positive_points,
        axes->cross_corridor_no_z,
        true
    );
    const auto negative_outer = pl_geom::OutermostLateralPoint(
        side_split->negative_points,
        axes->cross_corridor_no_z,
        false
    );
    if (!positive_outer || !negative_outer) {
        return fail("outer side conductors are unavailable");
    }
    const auto positive_highest = pl_geom::SelectHighestPoint(side_split->positive_points);
    const auto negative_highest = pl_geom::SelectHighestPoint(side_split->negative_points);
    if (!positive_highest || !negative_highest) {
        return fail("top side conductors are unavailable");
    }

    point_t pylon_start = pylon_a;
    point_t pylon_end = pylon_b;
    if (
        (xyOnly(pylon_end) - xyOnly(pylon_start)).dot(axes->direction_no_z) < 0.0
    ) {
        std::swap(pylon_start, pylon_end);
    }

    const double pylon_centerline_setback_m =
        pylon_structure_extent_m + pylon_end_clearance_m;
    const double start_along =
        xyOnly(pylon_start).dot(axes->direction_no_z) + pylon_centerline_setback_m;
    const double end_along =
        xyOnly(pylon_end).dot(axes->direction_no_z) - pylon_centerline_setback_m;
    if (start_along >= end_along) {
        return fail("pylon span is too short for the configured endpoint clearances");
    }
    double positive_cross =
        xyOnly(*positive_outer).dot(axes->cross_corridor_no_z) + inspection_clearance_m;
    double negative_cross =
        xyOnly(*negative_outer).dot(axes->cross_corridor_no_z) - inspection_clearance_m;
    const double crossing_z = (*highest_conductor)[2] + inspection_clearance_m;
    const double positive_inspection_z = (*positive_highest)[2];
    const double negative_inspection_z = (*negative_highest)[2];

    const auto point_from_along_cross = [&](double along, double cross, double z) {
        point_t point =
            axes->direction_no_z * along + axes->cross_corridor_no_z * cross;
        point[2] = z;
        return point;
    };

    // The legs follow the long-baseline pylon axis; where the conductors
    // run a few degrees off it (pylon capture error) a leg converges on
    // them towards one end. Move each side out until the whole leg and its
    // end climbs keep the clearance to every conductor.
    const vector_t conductor_direction = unitDirection(powerline_axes->direction_no_z);
    const auto widened_cross = [&](double cross, double z, double outward) {
        for (int iteration = 0; iteration < 20; ++iteration) {
            const point_t leg_start = point_from_along_cross(start_along, cross, z);
            const point_t leg_end = point_from_along_cross(end_along, cross, z);
            const double clearance = std::min({
                segmentClearance(leg_start, leg_end, powerline_points, conductor_direction),
                segmentClearance(
                    leg_start, point_from_along_cross(start_along, cross, crossing_z),
                    powerline_points, conductor_direction),
                segmentClearance(
                    leg_end, point_from_along_cross(end_along, cross, crossing_z),
                    powerline_points, conductor_direction),
            });
            if (clearance >= inspection_clearance_m - 1e-3) {
                break;
            }
            cross += outward * (inspection_clearance_m - clearance + 0.02);
        }
        return cross;
    };
    positive_cross = widened_cross(positive_cross, positive_inspection_z, 1.0);
    negative_cross = widened_cross(negative_cross, negative_inspection_z, -1.0);

    std::string sides_description;
    {
        const double centre_cross = xyOnly(side_split->middle_point).dot(axes->cross_corridor_no_z);
        const std::size_t side_conductors =
            side_split->positive_points.size() + side_split->negative_points.size();
        char text[512];
        std::snprintf(text, sizeof(text),
            "band centre lateral %.3f m (the middle of the conductors' spread); %s; "
            "positive side %zu conductor(s), outer %.3f m, leg %.3f m at z %.3f m; "
            "negative side %zu conductor(s), outer %.3f m, leg %.3f m at z %.3f m "
            "(laterals from the band centre; legs at each side's highest conductor)",
            centre_cross,
            side_conductors < powerline_points.size()
                ? "the top conductor is the cross-section reference (on neither side)"
                : "no top conductor (none at least 1.5 m above all others between the outer columns)",
            side_split->positive_points.size(),
            xyOnly(*positive_outer).dot(axes->cross_corridor_no_z) - centre_cross,
            positive_cross - centre_cross, positive_inspection_z,
            side_split->negative_points.size(),
            xyOnly(*negative_outer).dot(axes->cross_corridor_no_z) - centre_cross,
            negative_cross - centre_cross, negative_inspection_z);
        sides_description = text;
    }

    const point_t positive_start =
        point_from_along_cross(start_along, positive_cross, positive_inspection_z);
    const point_t positive_end =
        point_from_along_cross(end_along, positive_cross, positive_inspection_z);
    const point_t negative_start =
        point_from_along_cross(start_along, negative_cross, negative_inspection_z);
    const point_t negative_end =
        point_from_along_cross(end_along, negative_cross, negative_inspection_z);
    const point_t positive_start_high =
        point_from_along_cross(start_along, positive_cross, crossing_z);
    const point_t positive_end_high =
        point_from_along_cross(end_along, positive_cross, crossing_z);
    const point_t negative_start_high =
        point_from_along_cross(start_along, negative_cross, crossing_z);
    const point_t negative_end_high =
        point_from_along_cross(end_along, negative_cross, crossing_z);

    const std::array<RouteCandidate, 4> candidates{{
        {{positive_start, positive_start_high, negative_start_high, negative_start,
          negative_end, negative_end_high, positive_end_high, positive_end},
         "positive_start", true},
        {{positive_end, positive_end_high, negative_end_high, negative_end,
          negative_start, negative_start_high, positive_start_high, positive_start},
         "positive_end", true},
        {{negative_start, negative_start_high, positive_start_high, positive_start,
          positive_end, positive_end_high, negative_end_high, negative_end},
         "negative_start", false},
        {{negative_end, negative_end_high, positive_end_high, positive_end,
          positive_start, positive_start_high, negative_start_high, negative_start},
         "negative_end", false},
    }};

    if (
        resume &&
        resume_position_tolerance_m >= 0.0 &&
        (start_position - resume->interrupted_position).norm() <= resume_position_tolerance_m
    ) {
        const auto resumed_candidate = std::find_if(
            candidates.begin(),
            candidates.end(),
            [&](const RouteCandidate & candidate) {
                return candidate.name == resume->selected_route;
            }
        );
        // Interrupted on the one-time ingress leg: the ingress ends at the
        // loop, and the aircraft is back where it was interrupted (possibly at
        // the ingress point itself, which a fresh start rejects as inside the
        // corridor), so continue at the loop's first waypoint.
        const std::size_t active_loop_index =
            resume->active_waypoint_index >= resume->loop_start_index
                ? resume->active_waypoint_index - resume->loop_start_index
                : 0;
        if (
            resumed_candidate != candidates.end() &&
            active_loop_index < resumed_candidate->waypoints.size()
        ) {
            CorridorInspectionRoute route;
            route.selected_route = resumed_candidate->name;
            route.resumed = true;
            route.sides_description = sides_description;
            route.loop_route_offset =
                (resume->loop_route_offset + active_loop_index) %
                resumed_candidate->waypoints.size();
            route.loop_start_index = 0;
            for (std::size_t index = 0; index < resumed_candidate->waypoints.size(); ++index) {
                route.waypoints.push_back(resumed_candidate->waypoints.at(
                    (route.loop_route_offset + index) % resumed_candidate->waypoints.size()
                ));
            }
            return route;
        }
    }

    std::string resume_note;
    if (resume) {
        std::ostringstream note;
        note << "resume (route=" << resume->selected_route
             << " waypoint=" << resume->active_waypoint_index
             << " loop_start=" << resume->loop_start_index
             << " distance_m=" << (start_position - resume->interrupted_position).norm()
             << ") not applied; ";
        resume_note = note.str();
    }
    const auto eligibility = EvaluateCorridorInspectionStart(
        powerline_points,
        powerline_direction,
        pylon_a,
        pylon_b,
        start_position,
        inspection_clearance_m,
        pylon_end_clearance_m,
        pylon_structure_extent_m,
        pylon_span_margin_m,
        max_pylon_direction_mismatch_rad
    );
    if (!eligibility.evaluable || !eligibility.eligible || !eligibility.ingress_point_valid) {
        std::string reasons;
        for (const auto & reason : eligibility.failure_reasons) {
            reasons += (reasons.empty() ? "" : "; ") + reason;
        }
        return fail(resume_note + "fresh start rejected: " +
            (reasons.empty() ? std::string("ingress point unavailable") : reasons));
    }

    const bool positive_side = eligibility.side == "positive";
    const RouteCandidate * selected = nullptr;
    double closest_distance = std::numeric_limits<double>::infinity();
    for (const auto & candidate : candidates) {
        if (candidate.starts_on_positive_side != positive_side) {
            continue;
        }
        const double distance =
            (xyOnly(candidate.waypoints.front()) - xyOnly(eligibility.ingress_point)).norm();
        if (distance < closest_distance) {
            selected = &candidate;
            closest_distance = distance;
        }
    }
    if (selected == nullptr) {
        return fail(resume_note + "no route candidate starts on the " + eligibility.side + " side");
    }

    // The ingress joins the (possibly widened) leg of its side.
    const point_t ingress_point = point_from_along_cross(
        xyOnly(eligibility.ingress_point).dot(axes->direction_no_z),
        positive_side ? positive_cross : negative_cross,
        eligibility.ingress_point[2]);

    CorridorInspectionRoute route;
    route.sides_description = sides_description;
    route.selected_route = selected->name;
    appendIfMoved(route.waypoints, ingress_point, start_position);

    const bool ingress_is_loop_start =
        !route.waypoints.empty() &&
        (route.waypoints.back() - selected->waypoints.front()).norm() < kPointEpsilonM;
    route.loop_start_index = ingress_is_loop_start
        ? route.waypoints.size() - 1
        : route.waypoints.size();
    route.waypoints.insert(
        route.waypoints.end(),
        ingress_is_loop_start ? std::next(selected->waypoints.begin()) : selected->waypoints.begin(),
        selected->waypoints.end()
    );
    return route;
}

/*****************************************************************************/
// Behavior-tree node
/*****************************************************************************/

std::optional<std::string> iii_drone::behavior::FindCorridorRouteClearanceViolation(
    const std::deque<point_t> & waypoints,
    const std::vector<point_t> & conductor_points,
    const std::vector<int> & conductor_ids,
    const vector_t & powerline_direction,
    double required_clearance_m,
    double tolerance_m
) {
    if (waypoints.empty() || conductor_points.empty()) {
        return std::nullopt;
    }
    // The conductors run along the horizontal powerline direction, as the
    // route builder (and Core's cable-aware planner) models them.
    vector_t horizontal_direction = powerline_direction;
    horizontal_direction[2] = 0.0;
    const vector_t unit_direction = unitDirection(horizontal_direction);
    const auto describe = [&](const std::string & where, double distance, std::size_t conductor) {
        const int id = conductor < conductor_ids.size() ? conductor_ids[conductor] : static_cast<int>(conductor);
        char buffer[240];
        std::snprintf(
            buffer, sizeof(buffer), "%s passes %.4f m from conductor id %d, clearance %.3f m (tolerance %.3f m)",
            where.c_str(), distance, id, required_clearance_m, tolerance_m);
        return std::string(buffer);
    };
    for (std::size_t i = 0; i < waypoints.size(); ++i) {
        std::size_t conductor = 0;
        const point_t & from = i == 0 ? waypoints[0] : waypoints[i - 1];
        const double distance = segmentClearance(
            from, waypoints[i], conductor_points, unit_direction, &conductor);
        if (distance < required_clearance_m - tolerance_m) {
            return describe(
                i == 0 ? "route waypoint 0" :
                    "route segment " + std::to_string(i) + " (waypoint " + std::to_string(i - 1) +
                    " to " + std::to_string(i) + ")",
                distance, conductor);
        }
    }
    return std::nullopt;
}

PhaseWaypointProviderActionNode::PhaseWaypointProviderActionNode(
    const std::string & name,
    const NodeConfig & config,
    rclcpp::Node * node,
    Configuration::SharedPtr configuration,
    std::shared_ptr<WorldOriginCache> world_origin
) : SyncActionNode(name, config),
    node_(node),
    configuration_(configuration),
    world_origin_(std::move(world_origin)) { }

PortsList PhaseWaypointProviderActionNode::providedPorts() {
    return {
        InputPort<iii_drone_interfaces::msg::Powerline>("stored_powerline"),
        InputPort<iii_drone_interfaces::msg::LocalFrameOrigin>(
            "stored_powerline_origin",
            "PX4 origin of stored_powerline (GetPowerlineOverview); checked against the current origin."
        ),
        InputPort<iii_drone_interfaces::msg::PylonOverview>("stored_pylon_overview"),
        InputPort<State>("start_state"),
        InputPort<bool>("resume_valid", false, "Use persisted inspection progress when valid."),
        InputPort<std::string>("resume_selected_route"),
        InputPort<int>("resume_waypoint_index"),
        InputPort<int>("resume_loop_start_index"),
        InputPort<int>("resume_route_offset"),
        InputPort<point_t>("resume_position"),
        OutputPort<SharedQueue<point_t>>("waypoints"),
        OutputPort<int>("loop_start_index"),
        OutputPort<int>("loop_route_offset"),
        OutputPort<float>("waypoint_target_yaw"),
        OutputPort<std::string>("selected_route")
    };
}

double PhaseWaypointProviderActionNode::parameterOr(
    const std::string & name,
    double fallback
) const {
    if (configuration_ && configuration_->HasParameter(name)) {
        return configuration_->GetParameter(name).as_double();
    }
    return fallback;
}

// log: once-per-goal (a SyncActionNode: one route per execution)
NodeStatus PhaseWaypointProviderActionNode::tick() {
    iii_drone_interfaces::msg::Powerline stored_powerline;
    if (!getInput("stored_powerline", stored_powerline)) {
        RCLCPP_WARN(node_->get_logger(), "PhaseWaypointProviderActionNode::tick(): stored_powerline missing");
        return NodeStatus::FAILURE;
    }

    iii_drone_interfaces::msg::PylonOverview stored_pylon_overview;
    if (!getInput("stored_pylon_overview", stored_pylon_overview)) {
        RCLCPP_WARN(node_->get_logger(), "PhaseWaypointProviderActionNode::tick(): stored_pylon_overview missing");
        return NodeStatus::FAILURE;
    }
    if (stored_pylon_overview.pylons.size() != 2) {
        RCLCPP_WARN(
            node_->get_logger(),
            "PhaseWaypointProviderActionNode::tick(): Expected exactly 2 pylons, got %lu",
            stored_pylon_overview.pylons.size()
        );
        return NodeStatus::FAILURE;
    }

    State start_state;
    if (!getInput("start_state", start_state)) {
        RCLCPP_WARN(node_->get_logger(), "PhaseWaypointProviderActionNode::tick(): start_state missing");
        return NodeStatus::FAILURE;
    }

    {
        std::optional<iii_drone_interfaces::msg::LocalFrameOrigin> powerline_origin;
        iii_drone_interfaces::msg::LocalFrameOrigin powerline_origin_value;
        if (getInput("stored_powerline_origin", powerline_origin_value)) {
            powerline_origin = powerline_origin_value;
        }
        const std::string rejection = OverviewOriginRejection(
            powerline_origin,
            stored_pylon_overview,
            world_origin_ ? world_origin_->latest() : std::nullopt,
            node_->now()
        );
        if (!rejection.empty()) {
            RCLCPP_ERROR(
                node_->get_logger(),
                "PhaseWaypointProviderActionNode::tick(): Refusing the stored overviews: %s; capture them again or restart the mission",
                rejection.c_str()
            );
            return NodeStatus::FAILURE;
        }
    }

    PowerlineAdapter powerline_adapter(stored_powerline);
    const std::vector<point_t> powerline_points = powerline_adapter.GetPoints();
    point_t pylon_a;
    pylon_a << stored_pylon_overview.pylons.at(0).x, stored_pylon_overview.pylons.at(0).y, 0.0;
    point_t pylon_b;
    pylon_b << stored_pylon_overview.pylons.at(1).x, stored_pylon_overview.pylons.at(1).y, 0.0;

    std::optional<CorridorInspectionResume> resume;
    bool resume_valid = false;
    getInput("resume_valid", resume_valid);
    if (resume_valid) {
        CorridorInspectionResume candidate;
        int active_waypoint_index = -1;
        int loop_start_index = -1;
        int loop_route_offset = -1;
        if (
            getInput("resume_selected_route", candidate.selected_route) &&
            getInput("resume_waypoint_index", active_waypoint_index) &&
            getInput("resume_loop_start_index", loop_start_index) &&
            getInput("resume_route_offset", loop_route_offset) &&
            getInput("resume_position", candidate.interrupted_position) &&
            active_waypoint_index >= 0 &&
            loop_start_index >= 0 &&
            loop_route_offset >= 0
        ) {
            candidate.active_waypoint_index = static_cast<std::size_t>(active_waypoint_index);
            candidate.loop_start_index = static_cast<std::size_t>(loop_start_index);
            candidate.loop_route_offset = static_cast<std::size_t>(loop_route_offset);
            resume = candidate;
        }
    }

    const double inspection_clearance_m = parameterOr(
        "/inspection_demo/inspection_clearance_m", 1.5
    );
    const double pylon_end_clearance_m = parameterOr(
        "/inspection_demo/pylon_end_clearance_m", 2.0
    );
    const double pylon_structure_extent_m = parameterOr(
        "/inspection_demo/pylon_structure_extent_m", 2.0
    );
    const double pylon_span_margin_m = parameterOr(
        "/inspection_demo/pylon_span_margin_m", 0.5
    );
    const double max_direction_mismatch_rad = parameterOr(
        "/inspection_demo/max_pylon_powerline_direction_mismatch_rad", 0.35
    );
    const auto eligibility = EvaluateCorridorInspectionStart(
        powerline_points,
        powerline_adapter.projection_plane().normal,
        pylon_a,
        pylon_b,
        start_state.position(),
        inspection_clearance_m,
        pylon_end_clearance_m,
        pylon_structure_extent_m,
        pylon_span_margin_m,
        max_direction_mismatch_rad
    );
    if (!resume && !eligibility.eligible) {
        for (const auto & reason : eligibility.failure_reasons) {
            RCLCPP_WARN(
                node_->get_logger(),
                "PhaseWaypointProviderActionNode: fresh inspection start rejected: %s",
                reason.c_str()
            );
        }
        return NodeStatus::FAILURE;
    }

    {
        // The route follows the pylon axis; a few degrees between it and the
        // conductors usually means a pylon capture error.
        vector_t line_direction = powerline_adapter.projection_plane().normal;
        line_direction[2] = 0.0;
        vector_t pylon_direction = pylon_b - pylon_a;
        pylon_direction[2] = 0.0;
        if (line_direction.norm() > 1e-6 && pylon_direction.norm() > 1e-6) {
            const double cosine = std::abs(line_direction.normalized().dot(pylon_direction.normalized()));
            const double angle_deg = std::acos(std::min(1.0, cosine)) * 180.0 / M_PI;
            if (angle_deg > kPylonAxisWarningDeg) {
                RCLCPP_WARN(
                    node_->get_logger(),
                    "PhaseWaypointProviderActionNode::tick(): The pylon axis is %.1f deg off the stored "
                    "conductors' direction (more than %.0f deg): check the pylon overview; the legs are "
                    "moved out to keep the clearance",
                    angle_deg, kPylonAxisWarningDeg);
            }
        }
    }

    std::string route_failure;
    const auto route = BuildCorridorInspectionRoute(
        powerline_points,
        powerline_adapter.projection_plane().normal,
        pylon_a,
        pylon_b,
        start_state.position(),
        inspection_clearance_m,
        pylon_end_clearance_m,
        pylon_structure_extent_m,
        parameterOr("/behavior/under_cable_clearance_m", 1.0),
        parameterOr("/behavior/inside_powerline_xy_distance_threshold_m", 2.0),
        pylon_span_margin_m,
        max_direction_mismatch_rad,
        resume,
        0.75,
        &route_failure
    );
    if (!route) {
        RCLCPP_WARN(
            node_->get_logger(),
            "PhaseWaypointProviderActionNode::tick(): Failed to generate corridor inspection route "
            "from [%.3f, %.3f, %.3f]: %s",
            start_state.position()(0), start_state.position()(1), start_state.position()(2),
            route_failure.c_str()
        );
        return NodeStatus::FAILURE;
    }

    std::vector<int> conductor_ids;
    conductor_ids.reserve(stored_powerline.lines.size());
    for (const auto & line : stored_powerline.lines) {
        conductor_ids.push_back(line.id);
    }
    if (const auto violation = FindCorridorRouteClearanceViolation(
            route->waypoints,
            powerline_points,
            conductor_ids,
            powerline_adapter.projection_plane().normal,
            inspection_clearance_m)) {
        RCLCPP_WARN(
            node_->get_logger(),
            "PhaseWaypointProviderActionNode::tick(): Refusing the corridor inspection route: %s",
            violation->c_str()
        );
        return NodeStatus::FAILURE;
    }

    const vector_t pylon_span = pylon_b - pylon_a;
    const auto waypoint_target_yaw = pl_geom::ComputePowerlineAlignedYaw(
        pylon_span,
        start_state.yaw()
    );
    if (!waypoint_target_yaw) {
        RCLCPP_WARN(
            node_->get_logger(),
            "PhaseWaypointProviderActionNode::tick(): Failed to compute powerline-aligned yaw"
        );
        return NodeStatus::FAILURE;
    }

    auto waypoints = std::make_shared<std::deque<point_t>>(route->waypoints);
    setOutput("waypoints", waypoints);
    setOutput("loop_start_index", static_cast<int>(route->loop_start_index));
    setOutput("loop_route_offset", static_cast<int>(route->loop_route_offset));
    setOutput("waypoint_target_yaw", static_cast<float>(*waypoint_target_yaw));
    setOutput("selected_route", route->selected_route);

    RCLCPP_INFO(
        node_->get_logger(),
        "PhaseWaypointProviderActionNode::tick(): Corridor sides: %s",
        route->sides_description.c_str()
    );
    RCLCPP_INFO(
        node_->get_logger(),
        "PhaseWaypointProviderActionNode::tick(): Generated %lu waypoint(s), loop_start=%lu, route=%s, resumed=%s, route_offset=%lu, target_yaw=%.3f",
        waypoints->size(),
        route->loop_start_index,
        route->selected_route.c_str(),
        route->resumed ? "true" : "false",
        route->loop_route_offset,
        *waypoint_target_yaw
    );
    for (size_t i = 0; i < waypoints->size(); ++i) {
        const auto & waypoint = waypoints->at(i);
        RCLCPP_DEBUG(
            node_->get_logger(),
            "PhaseWaypointProviderActionNode::tick(): waypoint[%lu]=[%.3f, %.3f, %.3f]",
            i,
            waypoint[0],
            waypoint[1],
            waypoint[2]
        );
    }

    return NodeStatus::SUCCESS;
}
