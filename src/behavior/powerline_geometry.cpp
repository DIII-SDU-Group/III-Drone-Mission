/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <iii_drone_mission/behavior/powerline_geometry.hpp>

#include <iii_drone_core/utils/math.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>

using namespace iii_drone::behavior::powerline_geometry;
using namespace iii_drone::types;

/*****************************************************************************/
// Helpers
/*****************************************************************************/

namespace {

    point_t xyOnly(point_t point) {
        point[2] = 0.0;
        return point;
    }

    std::optional<vector_t> normalized(vector_t vector) {
        const double norm = vector.norm();
        if (norm < 1e-6) {
            return std::nullopt;
        }
        return vector / norm;
    }

    double acuteAngleBetween(const vector_t & lhs, const vector_t & rhs) {
        const auto lhs_normalized = normalized(lhs);
        const auto rhs_normalized = normalized(rhs);
        if (!lhs_normalized || !rhs_normalized) {
            return std::numeric_limits<double>::infinity();
        }
        const double absolute_dot = std::abs(lhs_normalized->dot(*rhs_normalized));
        const double clamped_dot = std::clamp(absolute_dot, 0.0, 1.0);
        return std::acos(clamped_dot);
    }

    double WrapToPi(double angle) {
        return std::atan2(std::sin(angle), std::cos(angle));
    }

} // namespace

/*****************************************************************************/
// Implementation
/*****************************************************************************/

std::optional<PowerlineAxes> iii_drone::behavior::powerline_geometry::ComputeAxes(
    const vector_t & powerline_direction
) {
    const auto direction = normalized(powerline_direction);
    if (!direction) {
        return std::nullopt;
    }

    vector_t cross_corridor = *direction;
    cross_corridor[0] = -(*direction)[1];
    cross_corridor[1] = (*direction)[0];

    vector_t direction_no_z = *direction;
    direction_no_z[2] = 0.0;
    const auto direction_no_z_normalized = normalized(direction_no_z);
    if (!direction_no_z_normalized) {
        return std::nullopt;
    }

    vector_t cross_corridor_no_z = cross_corridor;
    cross_corridor_no_z[2] = 0.0;
    const auto cross_corridor_no_z_normalized = normalized(cross_corridor_no_z);
    if (!cross_corridor_no_z_normalized) {
        return std::nullopt;
    }

    return PowerlineAxes{
        .direction = *direction,
        .cross_corridor = cross_corridor,
        .direction_no_z = *direction_no_z_normalized,
        .cross_corridor_no_z = *cross_corridor_no_z_normalized
    };
}

std::optional<PowerlineAxes> iii_drone::behavior::powerline_geometry::ComputePylonAlignedAxes(
    const vector_t & powerline_direction,
    const point_t & pylon_a,
    const point_t & pylon_b
) {
    const auto powerline_axes = ComputeAxes(powerline_direction);
    if (!powerline_axes) {
        return std::nullopt;
    }

    vector_t pylon_direction = xyOnly(pylon_b - pylon_a);
    if (pylon_direction.norm() < 1e-6) {
        return std::nullopt;
    }
    if (pylon_direction.dot(powerline_axes->direction_no_z) < 0.0) {
        pylon_direction *= -1.0;
    }
    return ComputeAxes(pylon_direction);
}

std::optional<double> iii_drone::behavior::powerline_geometry::ComputePowerlineAlignedYaw(
    const vector_t & powerline_direction,
    double current_yaw
) {
    const auto axes = ComputeAxes(powerline_direction);
    if (!axes) {
        return std::nullopt;
    }

    const double direction_yaw = std::atan2(
        axes->direction_no_z[1],
        axes->direction_no_z[0]
    );
    const auto shortest_error = [current_yaw](double target_yaw) {
        return std::atan2(
            std::sin(target_yaw - current_yaw),
            std::cos(target_yaw - current_yaw)
        );
    };

    const double forward_error = shortest_error(direction_yaw);
    const double reverse_error = shortest_error(direction_yaw + M_PI);
    return current_yaw + (
        std::abs(forward_error) <= std::abs(reverse_error)
            ? forward_error
            : reverse_error
    );
}

std::optional<double> iii_drone::behavior::powerline_geometry::ComputeCableFacingYaw(
    const vector_t & cross_corridor_no_z,
    bool positive_side_is_entry
) {
    vector_t toward_cable = cross_corridor_no_z;
    toward_cable[2] = 0.0;
    const auto normalized_toward_cable = normalized(toward_cable);
    if (!normalized_toward_cable) {
        return std::nullopt;
    }

    // The approach point is displaced outward from the selected conductor.
    // From the positive side, the conductor is therefore in the negative
    // cross-corridor direction; from the negative side it is positive.
    if (positive_side_is_entry) {
        toward_cable *= -1.0;
    }
    return std::atan2(toward_cable[1], toward_cable[0]);
}

double iii_drone::behavior::powerline_geometry::FoldCableAxisYaw(
    double cable_facing_yaw,
    double reference_yaw
) {
    const double facing_error = WrapToPi(cable_facing_yaw - reference_yaw);
    if (std::abs(facing_error) <= M_PI_2 + kCableAxisYawTieToleranceRad) {
        return WrapToPi(cable_facing_yaw);
    }
    return WrapToPi(cable_facing_yaw + M_PI);
}

std::optional<iii_drone::behavior::powerline_geometry::SensingPositionYaw>
iii_drone::behavior::powerline_geometry::ComputeSensingPositionYaw(
    const vector_t & cross_corridor_no_z,
    bool positive_side_is_entry,
    double reference_yaw
) {
    const auto raw_yaw = ComputeCableFacingYaw(
        cross_corridor_no_z,
        positive_side_is_entry
    );
    if (!raw_yaw) {
        return std::nullopt;
    }
    return SensingPositionYaw{
        .raw_yaw = *raw_yaw,
        .folded_yaw = FoldCableAxisYaw(*raw_yaw, reference_yaw)
    };
}

double iii_drone::behavior::powerline_geometry::WrapCableAxisYawError(double angle) {
    angle = WrapToPi(angle);
    if (angle > M_PI_2) {
        angle -= M_PI;
    } else if (angle < -M_PI_2) {
        angle += M_PI;
    }
    return angle;
}

std::optional<point_t> iii_drone::behavior::powerline_geometry::SelectHighestPoint(
    const std::vector<point_t> & points
) {
    if (points.empty()) {
        return std::nullopt;
    }

    return *std::max_element(
        points.begin(),
        points.end(),
        [](const point_t & lhs, const point_t & rhs) {
            return lhs[2] < rhs[2];
        }
    );
}

std::optional<PowerlineSideSplit> iii_drone::behavior::powerline_geometry::SplitByLargestLateralGap(
    const std::vector<point_t> & points,
    const vector_t & cross_corridor_no_z
) {
    if (points.size() < 2) {
        return std::nullopt;
    }

    const auto cross = normalized(cross_corridor_no_z);
    if (!cross) {
        return std::nullopt;
    }

    std::vector<std::pair<double, point_t>> sorted_points;
    sorted_points.reserve(points.size());
    for (const auto & point : points) {
        sorted_points.emplace_back(xyOnly(point).dot(*cross), point);
    }

    std::sort(
        sorted_points.begin(),
        sorted_points.end(),
        [](const auto & lhs, const auto & rhs) {
            return lhs.first < rhs.first;
        }
    );

    size_t split_index = sorted_points.size() / 2;
    double largest_gap = -1.0;
    double second_largest_gap = -1.0;
    for (size_t i = 0; i + 1 < sorted_points.size(); ++i) {
        const double gap = sorted_points.at(i + 1).first - sorted_points.at(i).first;
        if (gap > largest_gap) {
            second_largest_gap = largest_gap;
            largest_gap = gap;
            split_index = i + 1;
        } else if (gap > second_largest_gap) {
            second_largest_gap = gap;
        }
    }

    if (split_index == 0 || split_index >= sorted_points.size()) {
        split_index = sorted_points.size() / 2;
    }

    PowerlineSideSplit split;
    split.largest_gap = largest_gap;
    split.second_largest_gap = second_largest_gap;
    split.negative_points.reserve(split_index);
    split.positive_points.reserve(sorted_points.size() - split_index);

    for (size_t i = 0; i < sorted_points.size(); ++i) {
        if (i < split_index) {
            split.negative_points.push_back(sorted_points.at(i).second);
        } else {
            split.positive_points.push_back(sorted_points.at(i).second);
        }
    }

    if (split.negative_points.empty() || split.positive_points.empty()) {
        return std::nullopt;
    }

    split.middle_point = (split.negative_points.back() + split.positive_points.front()) / 2.0;
    return split;
}

std::optional<point_t> iii_drone::behavior::powerline_geometry::LowestPointByZ(
    const std::vector<point_t> & points
) {
    if (points.empty()) {
        return std::nullopt;
    }

    return *std::min_element(
        points.begin(),
        points.end(),
        [](const point_t & lhs, const point_t & rhs) {
            return lhs[2] < rhs[2];
        }
    );
}

std::optional<point_t> iii_drone::behavior::powerline_geometry::FurthestPointXY(
    const std::vector<point_t> & points,
    const point_t & reference
) {
    if (points.empty()) {
        return std::nullopt;
    }

    const point_t reference_xy = xyOnly(reference);
    return *std::max_element(
        points.begin(),
        points.end(),
        [&](const point_t & lhs, const point_t & rhs) {
            return (xyOnly(lhs) - reference_xy).norm() < (xyOnly(rhs) - reference_xy).norm();
        }
    );
}

bool iii_drone::behavior::powerline_geometry::PositiveSideIsEntrySide(
    const PowerlineSideSplit & split
) {
    const auto positive_lowest = LowestPointByZ(split.positive_points);
    const auto negative_lowest = LowestPointByZ(split.negative_points);
    if (!positive_lowest || !negative_lowest) {
        return false;
    }
    return (*positive_lowest)[2] > (*negative_lowest)[2];
}

CorridorClassification iii_drone::behavior::powerline_geometry::ClassifyCorridor(
    const point_t & start_position,
    const point_t & middle_point,
    const vector_t & cross_corridor_no_z,
    const point_t & positive_outer_point,
    const point_t & negative_outer_point,
    double inside_corridor_threshold_m
) {
    CorridorClassification classification;
    const auto cross = normalized(cross_corridor_no_z);
    if (!cross) {
        return classification;
    }

    const point_t middle_xy = xyOnly(middle_point);
    const point_t start_xy = xyOnly(start_position);
    const point_t positive_outer_xy = xyOnly(positive_outer_point);
    const point_t negative_outer_xy = xyOnly(negative_outer_point);

    classification.start_cross_dot = (start_xy - middle_xy).dot(*cross);
    classification.positive_outer_cross_dot = (positive_outer_xy - middle_xy).dot(*cross);
    classification.negative_outer_cross_dot = (negative_outer_xy - middle_xy).dot(*cross);
    classification.lateral_distance_to_middle = std::abs(classification.start_cross_dot);
    classification.inside_corridor = classification.lateral_distance_to_middle < inside_corridor_threshold_m;
    classification.on_positive_outer_side =
        classification.start_cross_dot > classification.positive_outer_cross_dot;
    classification.on_negative_outer_side =
        classification.start_cross_dot < classification.negative_outer_cross_dot;

    return classification;
}

double iii_drone::behavior::powerline_geometry::MinimumOutsideCorridorProjection(
    double inside_corridor_threshold_m,
    double completion_tolerance_m,
    double corner_blend_radius_m
) {
    return inside_corridor_threshold_m + std::max(
        2.0 * std::max(completion_tolerance_m, 0.01),
        std::max(corner_blend_radius_m, 0.0)
    ) + 0.01;
}

std::optional<point_t> iii_drone::behavior::powerline_geometry::OutsideCorridorClearancePoint(
    const point_t & outer_point,
    const point_t & middle_point,
    const vector_t & cross_corridor_no_z,
    bool positive_side,
    double inside_corridor_threshold_m,
    double completion_tolerance_m,
    double horizontal_clearance_m,
    double corner_blend_radius_m
) {
    if (!outer_point.allFinite() || !middle_point.allFinite() ||
        !cross_corridor_no_z.allFinite() ||
        !std::isfinite(inside_corridor_threshold_m) || inside_corridor_threshold_m < 0.0 ||
        !std::isfinite(completion_tolerance_m) || completion_tolerance_m < 0.0 ||
        !std::isfinite(horizontal_clearance_m) || horizontal_clearance_m < 0.0 ||
        !std::isfinite(corner_blend_radius_m) || corner_blend_radius_m < 0.0) {
        return std::nullopt;
    }
    const auto cross = normalized(xyOnly(cross_corridor_no_z));
    if (!cross) return std::nullopt;
    const double sign = positive_side ? 1.0 : -1.0;
    const double outer_projection = (outer_point - middle_point).dot(*cross);
    const double outside_magnitude = std::max(
        sign * outer_projection + horizontal_clearance_m,
        MinimumOutsideCorridorProjection(
            inside_corridor_threshold_m, completion_tolerance_m, corner_blend_radius_m)
    );
    return point_t(outer_point + (sign * outside_magnitude - outer_projection) * (*cross));
}

InsideCorridorRoute iii_drone::behavior::powerline_geometry::BuildInsideCorridorReturnRoute(
    const point_t & start_position,
    const point_t & middle_point,
    const point_t & entry_under_point,
    const point_t & positive_outer_point,
    const point_t & negative_outer_point,
    const vector_t & cross_corridor_no_z,
    bool positive_side_is_entry,
    double inside_corridor_threshold_m,
    double completion_tolerance_m,
    double horizontal_clearance_m,
    double corner_blend_radius_m
) {
    InsideCorridorRoute route;
    const auto axes_cross = normalized(cross_corridor_no_z);
    if (!axes_cross || !std::isfinite(inside_corridor_threshold_m) ||
        !std::isfinite(completion_tolerance_m) || !std::isfinite(horizontal_clearance_m)) {
        route.kind = InsideCorridorRouteKind::top_clearance;
        return route;
    }

    const auto classification = ClassifyCorridor(
        start_position,
        middle_point,
        *axes_cross,
        positive_outer_point,
        negative_outer_point,
        inside_corridor_threshold_m
    );
    const bool start_is_same_side_exterior = positive_side_is_entry
        ? classification.on_positive_outer_side
        : classification.on_negative_outer_side;
    const bool start_is_opposite_side_exterior = positive_side_is_entry
        ? classification.on_negative_outer_side
        : classification.on_positive_outer_side;
    if (start_is_opposite_side_exterior) {
        route.kind = InsideCorridorRouteKind::top_clearance;
        return route;
    }

    point_t middle_under = middle_point;
    middle_under[2] = entry_under_point[2];
    if (!start_is_same_side_exterior) {
        route.kind = InsideCorridorRouteKind::direct;
        route.waypoints = {start_position, middle_under, entry_under_point};
        route.return_waypoints.assign(route.waypoints.rbegin(), route.waypoints.rend());
        return route;
    }

    route.kind = InsideCorridorRouteKind::same_side_exterior_clearance;
    const double entry_outer_projection = positive_side_is_entry
        ? classification.positive_outer_cross_dot
        : classification.negative_outer_cross_dot;
    const double direction = positive_side_is_entry ? 1.0 : -1.0;
    const double strict_outside_projection = MinimumOutsideCorridorProjection(
        inside_corridor_threshold_m, completion_tolerance_m, corner_blend_radius_m);
    const double required_outer_projection = std::abs(entry_outer_projection) + horizontal_clearance_m;
    const double outside_magnitude = std::max(required_outer_projection, strict_outside_projection);
    const double start_projection = classification.start_cross_dot;
    const double outside_start_projection = direction * std::max(
        direction * start_projection,
        outside_magnitude
    );
    const double lateral_offset = outside_start_projection - start_projection;

    point_t outside_at_start_altitude = start_position;
    outside_at_start_altitude += lateral_offset * (*axes_cross);
    point_t outside_at_entry_altitude = outside_at_start_altitude;
    outside_at_entry_altitude[2] = entry_under_point[2];

    route.outside_boundary_index = 2;
    route.waypoints = {
        start_position,
        outside_at_start_altitude,
        outside_at_entry_altitude,
        entry_under_point
    };
    route.return_waypoints.assign(route.waypoints.rbegin(), route.waypoints.rend());
    return route;
}

bool iii_drone::behavior::powerline_geometry::PylonSpanMatchesPowerlineDirection(
    const point_t & pylon_a,
    const point_t & pylon_b,
    const vector_t & powerline_direction_no_z,
    double max_mismatch_rad
) {
    vector_t span_direction = pylon_b - pylon_a;
    span_direction[2] = 0.0;

    return acuteAngleBetween(span_direction, powerline_direction_no_z) <= max_mismatch_rad;
}

double iii_drone::behavior::powerline_geometry::TopConductorSagRise(
    const point_t & top_point,
    const std::optional<point_t> & pylon_a,
    const std::optional<point_t> & pylon_b,
    double sag_ratio,
    double unknown_span_sag_m
) {
    const double unknown = std::max(0.0, unknown_span_sag_m);
    if (!pylon_a || !pylon_b || !std::isfinite(sag_ratio)) {
        return unknown;
    }
    vector_t span_vector = *pylon_b - *pylon_a;
    span_vector[2] = 0.0;
    const double span = span_vector.norm();
    if (!std::isfinite(span) || span < 1e-3) {
        return unknown;
    }
    const double sag = std::max(0.0, sag_ratio) * span;
    vector_t from_a = top_point - *pylon_a;
    from_a[2] = 0.0;
    const double station = from_a.dot(span_vector) / span;
    if (!std::isfinite(station) || station < 0.0 || station > span) {
        return std::max(sag, unknown);
    }
    return sag;
}

double iii_drone::behavior::powerline_geometry::TopCrossingAltitude(
    const point_t & top_point,
    const std::optional<point_t> & pylon_a,
    const std::optional<point_t> & pylon_b,
    double sag_ratio,
    double unknown_span_sag_m,
    double top_clearance_m
) {
    return top_point[2]
        + TopConductorSagRise(top_point, pylon_a, pylon_b, sag_ratio, unknown_span_sag_m)
        + top_clearance_m;
}

std::optional<BlendedCorner> iii_drone::behavior::powerline_geometry::ComputeBlendedCorner(
    const point_t & previous,
    const point_t & corner,
    const point_t & next,
    double blend_radius_m
) {
    if (!previous.allFinite() || !corner.allFinite() || !next.allFinite() ||
        !std::isfinite(blend_radius_m) || blend_radius_m < 0.0) {
        return std::nullopt;
    }
    const vector_t incoming = corner - previous;
    const vector_t outgoing = next - corner;
    constexpr double kEpsilon = 1.0e-6;  // As WaypointPathPlanner.
    if (incoming.norm() <= kEpsilon || outgoing.norm() <= kEpsilon) {
        return std::nullopt;
    }
    const double entry_distance = std::min(blend_radius_m, 0.45 * incoming.norm());
    const double exit_distance = std::min(blend_radius_m, 0.45 * outgoing.norm());
    return BlendedCorner{
        corner - entry_distance * incoming.normalized(),
        corner,
        corner + exit_distance * outgoing.normalized(),
    };
}

bool iii_drone::behavior::powerline_geometry::BlendedCornerIsCorridorSafe(
    const BlendedCorner & corner,
    const point_t & middle_point,
    const vector_t & cross_corridor_no_z,
    double inside_corridor_threshold_m,
    double minimum_over_corridor_z
) {
    const auto cross = normalized(xyOnly(cross_corridor_no_z));
    if (!cross || !middle_point.allFinite() || !std::isfinite(inside_corridor_threshold_m)) {
        return false;
    }
    const std::array<point_t, 3> vertices{corner.entry, corner.corner, corner.exit};
    bool all_positive = true;
    bool all_negative = true;
    bool all_above = std::isfinite(minimum_over_corridor_z);
    for (const auto & vertex : vertices) {
        if (!vertex.allFinite()) return false;
        const double lateral = (xyOnly(vertex) - xyOnly(middle_point)).dot(*cross);
        all_positive = all_positive && lateral >= inside_corridor_threshold_m;
        all_negative = all_negative && lateral <= -inside_corridor_threshold_m;
        all_above = all_above && vertex[2] >= minimum_over_corridor_z - 1.0e-9;
    }
    // Both regions are convex, so the triangle (and the curve) stays inside.
    return all_positive || all_negative || all_above;
}

std::vector<int> iii_drone::behavior::powerline_geometry::CorridorStopIndices(
    const std::optional<point_t> & start,
    const std::vector<point_t> & waypoints,
    double blend_radius_m,
    const point_t & middle_point,
    const vector_t & cross_corridor_no_z,
    double inside_corridor_threshold_m,
    double minimum_over_corridor_z
) {
    std::vector<int> stops;
    for (std::size_t index = 0; index + 1 < waypoints.size(); ++index) {
        std::optional<point_t> previous;
        if (index > 0) previous = waypoints[index - 1];
        else previous = start;
        std::optional<BlendedCorner> corner;
        if (previous) {
            corner = ComputeBlendedCorner(
                *previous, waypoints[index], waypoints[index + 1], blend_radius_m);
        }
        if (!corner || !BlendedCornerIsCorridorSafe(
                *corner, middle_point, cross_corridor_no_z,
                inside_corridor_threshold_m, minimum_over_corridor_z)) {
            stops.push_back(static_cast<int>(index));
        }
    }
    return stops;
}

std::string iii_drone::behavior::powerline_geometry::DescribeCornerStop(
    const std::optional<point_t> & start,
    const std::vector<point_t> & waypoints,
    std::size_t index,
    double blend_radius_m,
    const point_t & middle_point,
    const vector_t & cross_corridor_no_z,
    double inside_corridor_threshold_m,
    double minimum_over_corridor_z
) {
    if (index + 1 >= waypoints.size()) return "the last waypoint";
    const std::optional<point_t> previous = index > 0
        ? std::optional<point_t>(waypoints[index - 1]) : start;
    if (!previous) return "no incoming leg (the route starts where the vehicle is)";
    const auto corner = ComputeBlendedCorner(
        *previous, waypoints[index], waypoints[index + 1], blend_radius_m);
    if (!corner) return "a zero-length leg";
    const auto cross = normalized(xyOnly(cross_corridor_no_z));
    if (!cross) return "no corridor cross axis";
    const auto lateral = [&](const point_t & vertex) {
        return (xyOnly(vertex) - xyOnly(middle_point)).dot(*cross);
    };
    char text[320];
    std::snprintf(text, sizeof(text),
        "blend triangle entry/corner/exit lateral %.3f/%.3f/%.3f m from the middle point "
        "(band +-%.3f m), z %.3f/%.3f/%.3f m (over-corridor floor %.3f m), blend radius %.3f m",
        lateral(corner->entry), lateral(corner->corner), lateral(corner->exit),
        inside_corridor_threshold_m,
        static_cast<double>(corner->entry[2]), static_cast<double>(corner->corner[2]),
        static_cast<double>(corner->exit[2]), minimum_over_corridor_z, blend_radius_m);
    return text;
}

namespace iii_drone {
namespace behavior {
namespace powerline_geometry {

std::optional<double> CableAxisWorldYaw(
    const iii_drone::types::quaternion_t & world_orientation
) {
    if (!world_orientation.allFinite() || world_orientation.norm() < 1e-6F) {
        return std::nullopt;
    }
    const iii_drone::types::vector_t axis =
        iii_drone::math::quatToMat(world_orientation) * iii_drone::types::vector_t(1, 0, 0);
    if (!axis.allFinite() || std::hypot(axis(0), axis(1)) < 1e-3) {
        return std::nullopt;
    }
    return std::atan2(axis(1), axis(0));
}

bool CableAxisWithinCorridor(
    double cable_axis_yaw,
    double corridor_axis_yaw,
    double tolerance_rad
) {
    if (!std::isfinite(cable_axis_yaw) || !std::isfinite(corridor_axis_yaw) || !std::isfinite(tolerance_rad)) {
        return false;
    }
    return std::abs(WrapCableAxisYawError(cable_axis_yaw - corridor_axis_yaw)) <= tolerance_rad;
}

}  // namespace powerline_geometry
}  // namespace behavior
}  // namespace iii_drone
