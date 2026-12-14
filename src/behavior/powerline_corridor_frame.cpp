/*****************************************************************************/
// The corridor frame and the approach route of PowerlineWaypointProvider
// (powerline_geometry.hpp, "The corridor frame").
/*****************************************************************************/

#include <iii_drone_mission/behavior/powerline_geometry.hpp>
#include <iii_drone_mission/behavior/action_nodes/partition_point_queue_action_node.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <numeric>
#include <sstream>
#include <utility>

using namespace iii_drone::types;

namespace iii_drone {
namespace behavior {
namespace powerline_geometry {

namespace {

    point_t xyOnly(point_t point) {
        point[2] = 0.0F;
        return point;
    }

    std::optional<vector_t> unitHorizontal(const vector_t & vector) {
        const vector_t horizontal = xyOnly(vector);
        const double norm = horizontal.norm();
        if (!std::isfinite(norm) || norm < 1e-6) {
            return std::nullopt;
        }
        return vector_t(horizontal / static_cast<float>(norm));
    }

    // point moved sideways by lateral_shift_m along the unit cross axis.
    point_t shiftedSideways(const point_t & point, const vector_t & cross, double lateral_shift_m) {
        return point_t(point + static_cast<float>(lateral_shift_m) * cross);
    }

    std::string formatList(const std::vector<double> & values) {
        std::ostringstream text;
        text.setf(std::ios::fixed);
        text.precision(3);
        text << "[";
        for (std::size_t i = 0; i < values.size(); ++i) {
            text << (i ? ", " : "") << values[i];
        }
        text << "]";
        return text.str();
    }

}  // namespace

double LateralOf(const point_t & point, const vector_t & cross_corridor_no_z) {
    const auto cross = unitHorizontal(cross_corridor_no_z);
    if (!cross) return std::numeric_limits<double>::quiet_NaN();
    return static_cast<double>(xyOnly(point).dot(*cross));
}

std::optional<CorridorFrame> ComputeCorridorFrame(
    const std::vector<point_t> & points,
    const vector_t & cross_corridor_no_z,
    const point_t & start_position
) {
    if (points.size() < 2 || !start_position.allFinite()) {
        return std::nullopt;
    }
    const auto cross = unitHorizontal(cross_corridor_no_z);
    if (!cross) {
        return std::nullopt;
    }
    for (const auto & point : points) {
        if (!point.allFinite()) return std::nullopt;
    }

    const auto lateral = [&](const point_t & point) {
        return static_cast<double>(xyOnly(point).dot(*cross));
    };
    std::vector<std::size_t> order(points.size());
    std::iota(order.begin(), order.end(), 0U);
    std::stable_sort(order.begin(), order.end(), [&](std::size_t lhs, std::size_t rhs) {
        return lateral(points[lhs]) < lateral(points[rhs]);
    });

    CorridorFrame frame;
    frame.cross = *cross;
    const double lowest_lateral = lateral(points[order.front()]);
    const double highest_lateral = lateral(points[order.back()]);
    frame.centre_lateral = 0.5 * (lowest_lateral + highest_lateral);
    frame.half_spread = 0.5 * (highest_lateral - lowest_lateral);
    // Its lateral is exactly the spread centre (the cross axis is horizontal).
    frame.band_centre = point_t(0.5F * (points[order.front()] + points[order.back()]));
    for (std::size_t i = 0; i < order.size(); ++i) {
        frame.laterals.push_back(lateral(points[order[i]]) - frame.centre_lateral);
        if (i > 0) frame.gaps.push_back(frame.laterals[i] - frame.laterals[i - 1]);
    }

    // The outer columns: conductors within kOuterColumnToleranceM of the
    // outermost one. The target is the column's lowest conductor (a
    // conductor stacked above it is never reachable from below); on equal
    // heights the outermost of them.
    const auto column = [&](bool positive) {
        const double extreme = positive ? highest_lateral : lowest_lateral;
        CorridorSide side;
        std::optional<std::size_t> best;
        for (std::size_t i = 0; i < points.size(); ++i) {
            const double point_lateral = lateral(points[i]);
            if (std::abs(point_lateral - extreme) > kOuterColumnToleranceM) continue;
            ++side.column_size;
            if (!best) {
                best = i;
                continue;
            }
            const double z = points[i][2];
            const double best_z = points[*best][2];
            const bool outward = positive
                ? point_lateral > lateral(points[*best])
                : point_lateral < lateral(points[*best]);
            if (z < best_z - 1e-6 || (std::abs(z - best_z) <= 1e-6 && outward)) {
                best = i;
            }
        }
        side.target = points[*best];
        side.outer = shiftedSideways(side.target, *cross, extreme - lateral(side.target));
        side.outer_lateral = extreme - frame.centre_lateral;
        return side;
    };
    frame.positive = column(true);
    frame.negative = column(false);

    // The entry side: the side whose target is higher (more room under it).
    // Targets within kEntryHeightTieM of each other tie; the side the start
    // is on then enters, so a few centimetres of overview height never send
    // the drone over the top to the other side.
    frame.start_lateral = lateral(start_position) - frame.centre_lateral;
    const double target_height_difference =
        static_cast<double>(frame.positive.target[2] - frame.negative.target[2]);
    if (std::abs(target_height_difference) > kEntryHeightTieM) {
        frame.positive_is_entry = target_height_difference > 0.0;
    } else {
        frame.entry_by_start_side = true;
        frame.positive_is_entry = frame.start_lateral >= 0.0;
    }

    // The passage: halfway across the widest gap. Gaps within
    // kPassageGapTieM of it tie; the one nearest the entry side's outer
    // conductor wins (then the wider, then the first).
    const double entry_outer_lateral = frame.positive_is_entry
        ? frame.positive.outer_lateral : frame.negative.outer_lateral;
    frame.widest_gap = *std::max_element(frame.gaps.begin(), frame.gaps.end());
    std::optional<std::size_t> chosen;
    std::size_t candidates = 0;
    const auto midpoint = [&](std::size_t gap) {
        return 0.5 * (frame.laterals[gap] + frame.laterals[gap + 1]);
    };
    for (std::size_t gap = 0; gap < frame.gaps.size(); ++gap) {
        if (frame.gaps[gap] < frame.widest_gap - kPassageGapTieM) continue;
        ++candidates;
        if (!chosen) {
            chosen = gap;
            continue;
        }
        const double distance = std::abs(midpoint(gap) - entry_outer_lateral);
        const double chosen_distance = std::abs(midpoint(*chosen) - entry_outer_lateral);
        if (distance < chosen_distance - 1e-9 ||
            (std::abs(distance - chosen_distance) <= 1e-9 && frame.gaps[gap] > frame.gaps[*chosen])) {
            chosen = gap;
        }
    }
    frame.passage_by_entry_side = candidates > 1;
    frame.passage_gap = frame.gaps[*chosen];
    frame.passage_lateral = midpoint(*chosen);
    frame.passage_point = point_t(0.5F * (points[order[*chosen]] + points[order[*chosen + 1]]));
    for (std::size_t gap = 0; gap < frame.gaps.size(); ++gap) {
        if (gap != *chosen) frame.runner_up_gap = std::max(frame.runner_up_gap, frame.gaps[gap]);
    }
    return frame;
}

std::string DescribeCorridorFrame(const CorridorFrame & frame) {
    char text[768];
    const double margin = frame.runner_up_gap >= 0.0
        ? frame.passage_gap - frame.runner_up_gap : frame.passage_gap;
    const CorridorSide & entry = frame.positive_is_entry ? frame.positive : frame.negative;
    const CorridorSide & other = frame.positive_is_entry ? frame.negative : frame.positive;
    char entry_reason[160];
    if (frame.entry_by_start_side) {
        std::snprintf(entry_reason, sizeof(entry_reason),
            "targets within %.1f m in height: the start's side, start lateral %.3f m",
            kEntryHeightTieM, frame.start_lateral);
    } else {
        std::snprintf(entry_reason, sizeof(entry_reason),
            "target %.3f m higher than the other side's",
            static_cast<double>(entry.target[2] - other.target[2]));
    }
    std::snprintf(text, sizeof(text),
        "band centre lateral %.3f m, the middle of the conductors' spread (half spread %.3f m); "
        "conductor laterals from the centre %s, gaps %s; inside-corridor waypoint halfway across "
        "the %.3f m gap at %.3f m (widest %.3f m, runner-up %.3f m, margin %.3f m%s); "
        "outer columns: positive %.3f m (%zu conductor(s), target z %.3f m), "
        "negative %.3f m (%zu conductor(s), target z %.3f m); entry side %s (%s)",
        frame.centre_lateral, frame.half_spread,
        formatList(frame.laterals).c_str(), formatList(frame.gaps).c_str(),
        frame.passage_gap, frame.passage_lateral, frame.widest_gap, frame.runner_up_gap, margin,
        frame.passage_by_entry_side ? "; tied gaps: the one nearest the entry side" : "",
        frame.positive.outer_lateral, frame.positive.column_size,
        static_cast<double>(frame.positive.target[2]),
        frame.negative.outer_lateral, frame.negative.column_size,
        static_cast<double>(frame.negative.target[2]),
        frame.positive_is_entry ? "positive" : "negative", entry_reason);
    return text;
}

std::optional<PowerlineSideSplit> SplitCorridorSides(
    const std::vector<point_t> & points,
    const vector_t & cross_corridor_no_z
) {
    if (points.size() < 2) {
        return std::nullopt;
    }
    const auto cross = unitHorizontal(cross_corridor_no_z);
    if (!cross) {
        return std::nullopt;
    }
    for (const auto & point : points) {
        if (!point.allFinite()) return std::nullopt;
    }
    const auto lateral = [&](const point_t & point) {
        return static_cast<double>(xyOnly(point).dot(*cross));
    };
    std::vector<std::size_t> order(points.size());
    std::iota(order.begin(), order.end(), 0U);
    std::stable_sort(order.begin(), order.end(), [&](std::size_t lhs, std::size_t rhs) {
        return lateral(points[lhs]) < lateral(points[rhs]);
    });
    const double lowest_lateral = lateral(points[order.front()]);
    const double highest_lateral = lateral(points[order.back()]);
    const double centre = 0.5 * (lowest_lateral + highest_lateral);

    // The top conductor: clearly the highest (kTopConductorMarginM) and
    // between the outer columns.
    std::optional<std::size_t> top;
    if (points.size() >= 3) {
        std::size_t highest = 0;
        for (std::size_t i = 1; i < points.size(); ++i) {
            if (points[i][2] > points[highest][2]) highest = i;
        }
        bool clearly_highest = true;
        for (std::size_t i = 0; i < points.size(); ++i) {
            if (i != highest && points[i][2] > points[highest][2] - kTopConductorMarginM) {
                clearly_highest = false;
            }
        }
        const double top_lateral = lateral(points[highest]);
        if (clearly_highest &&
            top_lateral > lowest_lateral + kOuterColumnToleranceM &&
            top_lateral < highest_lateral - kOuterColumnToleranceM) {
            top = highest;
        }
    }

    PowerlineSideSplit split;
    if (highest_lateral - lowest_lateral < 1e-6) {
        // One vertical column: half and half by the sorted order.
        for (std::size_t i = 0; i < order.size(); ++i) {
            (i < order.size() / 2 ? split.negative_points : split.positive_points)
                .push_back(points[order[i]]);
        }
    } else {
        for (const auto index : order) {
            if (top && index == *top) continue;
            (lateral(points[index]) >= centre ? split.positive_points : split.negative_points)
                .push_back(points[index]);
        }
    }
    if (split.negative_points.empty() || split.positive_points.empty()) {
        return std::nullopt;
    }
    split.middle_point = point_t(0.5F * (points[order.front()] + points[order.back()]));
    for (std::size_t i = 0; i + 1 < order.size(); ++i) {
        const double gap = lateral(points[order[i + 1]]) - lateral(points[order[i]]);
        if (gap > split.largest_gap) {
            split.second_largest_gap = split.largest_gap;
            split.largest_gap = gap;
        } else if (gap > split.second_largest_gap) {
            split.second_largest_gap = gap;
        }
    }
    return split;
}

std::optional<point_t> OutermostLateralPoint(
    const std::vector<point_t> & points,
    const vector_t & cross_corridor_no_z,
    bool positive
) {
    const auto cross = unitHorizontal(cross_corridor_no_z);
    if (points.empty() || !cross) {
        return std::nullopt;
    }
    const double sign = positive ? 1.0 : -1.0;
    return *std::max_element(points.begin(), points.end(), [&](const point_t & lhs, const point_t & rhs) {
        return sign * static_cast<double>(xyOnly(lhs).dot(*cross)) <
            sign * static_cast<double>(xyOnly(rhs).dot(*cross));
    });
}

double TopCrossingAltitudeOverConductors(
    const std::vector<point_t> & points,
    const std::optional<point_t> & pylon_a,
    const std::optional<point_t> & pylon_b,
    double sag_ratio,
    double unknown_span_sag_m,
    double top_clearance_m,
    std::size_t * deciding_index
) {
    double altitude = -std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < points.size(); ++i) {
        const double candidate = TopCrossingAltitude(
            points[i], pylon_a, pylon_b, sag_ratio, unknown_span_sag_m, top_clearance_m);
        if (candidate > altitude) {
            altitude = candidate;
            if (deciding_index) *deciding_index = i;
        }
    }
    return altitude;
}

const char * ApproachRouteKindName(ApproachRouteKind kind) {
    switch (kind) {
        case ApproachRouteKind::inside_direct: return "inside_direct";
        case ApproachRouteKind::inside_same_side_exterior: return "inside_same_side_exterior";
        case ApproachRouteKind::entry_side_exterior: return "entry_side_exterior";
        case ApproachRouteKind::over_top_from_between: return "over_top_from_between";
        case ApproachRouteKind::over_top_from_opposite_side: return "over_top_from_opposite_side";
    }
    return "unknown";
}

std::optional<ApproachPlan> PlanPowerlineApproach(const ApproachPlanInputs & in) {
    const auto frame = ComputeCorridorFrame(in.conductors, in.cross_corridor_no_z, in.start);
    const auto direction = unitHorizontal(in.direction_no_z);
    if (!frame || !direction) {
        return std::nullopt;
    }
    ApproachPlan plan;
    plan.frame = *frame;
    const vector_t & cross = frame->cross;
    const point_t & centre = frame->band_centre;
    const CorridorSide & entry = frame->positive_is_entry ? frame->positive : frame->negative;
    const double threshold = in.inside_corridor_threshold_m;

    plan.target = entry.target;
    plan.under_target = entry.target;
    plan.under_target[2] -= static_cast<float>(in.under_cable_clearance_m);
    plan.minimum_over_corridor_z = in.top_crossing_z - 0.5 * in.top_clearance_m;

    const auto classification = ClassifyCorridor(
        in.start, centre, cross, frame->positive.outer, frame->negative.outer, threshold);
    plan.start_classification = classification;
    plan.start_below_top_conductor = in.start[2] < in.highest_z;
    plan.vertical_escape = classification.inside_corridor && in.start_beyond_pylon_span;

    // A waypoint moved along the span to the start's station.
    const auto align_to_start_span = [&](point_t waypoint) {
        const double span_delta = static_cast<double>(
            (xyOnly(in.start) - xyOnly(waypoint)).dot(*direction));
        waypoint[0] += static_cast<float>(span_delta) * (*direction)[0];
        waypoint[1] += static_cast<float>(span_delta) * (*direction)[1];
        return waypoint;
    };
    const auto clearance_point = [&](const CorridorSide & side, bool positive) {
        return OutsideCorridorClearancePoint(
            side.outer, centre, cross, positive, threshold, in.completion_tolerance_m,
            in.horizontal_clearance_m, in.blend_radius_m);
    };
    const auto positive_clearance = clearance_point(frame->positive, true);
    const auto negative_clearance = clearance_point(frame->negative, false);
    if (!positive_clearance || !negative_clearance) {
        return std::nullopt;
    }

    std::vector<point_t> queue{in.start};
    int shared_boundary_index = -1;
    std::vector<point_t> return_route;
    bool planned = false;

    if (plan.vertical_escape) {
        point_t escape = in.start;
        escape[2] = static_cast<float>(in.top_crossing_z);
        queue.push_back(escape);
    }

    if (classification.inside_corridor && plan.start_below_top_conductor && !plan.vertical_escape) {
        point_t entry_under = align_to_start_span(plan.under_target);
        if (entry_under[2] < in.minimum_waypoint_z) {
            plan.raised.push_back({"inside-corridor entry-under", 0U,
                static_cast<double>(entry_under[2]), in.minimum_waypoint_z});
            entry_under[2] = static_cast<float>(in.minimum_waypoint_z);
        }
        const auto inside_route = BuildInsideCorridorReturnRoute(
            in.start, align_to_start_span(centre), entry_under,
            frame->positive.outer, frame->negative.outer, cross, frame->positive_is_entry,
            threshold, in.completion_tolerance_m, in.horizontal_clearance_m, in.blend_radius_m,
            align_to_start_span(frame->passage_point));
        if (inside_route.kind != InsideCorridorRouteKind::top_clearance) {
            plan.kind = inside_route.kind == InsideCorridorRouteKind::direct
                ? ApproachRouteKind::inside_direct
                : ApproachRouteKind::inside_same_side_exterior;
            queue.insert(queue.end(), std::next(inside_route.waypoints.begin()), inside_route.waypoints.end());
            shared_boundary_index = inside_route.outside_boundary_index;
            return_route = inside_route.return_waypoints;
            planned = true;
        }
    }

    if (!planned) {
        point_t negative_top = *negative_clearance;
        negative_top[2] = static_cast<float>(in.top_crossing_z);
        point_t positive_top = *positive_clearance;
        positive_top[2] = static_cast<float>(in.top_crossing_z);
        const bool on_entry_outer_side = frame->positive_is_entry
            ? classification.on_positive_outer_side : classification.on_negative_outer_side;
        const bool on_other_outer_side = frame->positive_is_entry
            ? classification.on_negative_outer_side : classification.on_positive_outer_side;
        const point_t & entry_top = frame->positive_is_entry ? positive_top : negative_top;
        const point_t & other_top = frame->positive_is_entry ? negative_top : positive_top;
        if (on_other_outer_side) {
            plan.kind = ApproachRouteKind::over_top_from_opposite_side;
            queue.push_back(other_top);
            queue.push_back(entry_top);
        } else if (!on_entry_outer_side) {
            // Between the outer conductors: up at the start, over to the
            // entry side (the vertical escape already climbed here).
            plan.kind = ApproachRouteKind::over_top_from_between;
            if (!plan.vertical_escape) {
                point_t climb = in.start;
                climb[2] = static_cast<float>(in.top_crossing_z);
                queue.push_back(climb);
            }
            queue.push_back(entry_top);
        } else {
            plan.kind = ApproachRouteKind::entry_side_exterior;
        }
        shared_boundary_index = static_cast<int>(queue.size());
        point_t boundary = frame->positive_is_entry ? *positive_clearance : *negative_clearance;
        boundary[2] = plan.under_target[2];
        queue.push_back(boundary);
        queue.push_back(plan.under_target);
        return_route.assign(queue.rbegin(), queue.rend());
    }

    if (shared_boundary_index >= 0) {
        const auto & boundary = queue.at(static_cast<std::size_t>(shared_boundary_index));
        plan.boundary = boundary;
        plan.boundary_lateral = static_cast<double>((xyOnly(boundary) - xyOnly(centre)).dot(cross));
        const auto boundary_indices = ComputeOutsideBoundaryIndices(
            queue.size(), static_cast<std::size_t>(shared_boundary_index),
            IsOutsideCorridorBeyondCompletionTolerance(
                std::abs(plan.boundary_lateral), threshold, in.completion_tolerance_m));
        plan.depart_outside_boundary_index = boundary_indices.departure;
        plan.return_outside_boundary_index = boundary_indices.return_route;
    }

    plan.depart.assign(std::next(queue.begin()), queue.end());
    plan.return_route = return_route;
    const auto raise = [&](const char * route, std::vector<point_t> & points) {
        for (std::size_t i = 0; i < points.size(); ++i) {
            if (points[i][2] < in.minimum_waypoint_z) {
                plan.raised.push_back({route, i, static_cast<double>(points[i][2]), in.minimum_waypoint_z});
                points[i][2] = static_cast<float>(in.minimum_waypoint_z);
            }
        }
    };
    raise("depart", plan.depart);
    raise("return", plan.return_route);

    plan.depart_stop_indices = CorridorStopIndices(
        in.start, plan.depart, in.blend_radius_m, centre, cross, threshold,
        plan.minimum_over_corridor_z);
    // The return route starts wherever the vehicle leaves the cable, so its
    // first corner always stops (it is the under-cable point).
    plan.return_stop_indices = CorridorStopIndices(
        std::nullopt, plan.return_route, in.blend_radius_m, centre, cross, threshold,
        plan.minimum_over_corridor_z);
    return plan;
}

}  // namespace powerline_geometry
}  // namespace behavior
}  // namespace iii_drone
