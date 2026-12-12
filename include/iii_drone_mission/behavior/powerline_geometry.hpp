#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

/*****************************************************************************/
// Std:

#include <optional>
#include <string>
#include <vector>

/*****************************************************************************/
// III-Drone-Core:

#include <iii_drone_core/utils/types.hpp>

/*****************************************************************************/
// Class:
/*****************************************************************************/

namespace iii_drone {
namespace behavior {
namespace powerline_geometry {

    struct PowerlineAxes {
        iii_drone::types::vector_t direction;
        iii_drone::types::vector_t cross_corridor;
        iii_drone::types::vector_t direction_no_z;
        iii_drone::types::vector_t cross_corridor_no_z;
    };

    struct PowerlineSideSplit {
        std::vector<iii_drone::types::point_t> positive_points;
        std::vector<iii_drone::types::point_t> negative_points;
        iii_drone::types::point_t middle_point;
        double largest_gap = 0.0;
        // The next largest gap between laterally adjacent conductors (-1 with
        // fewer than three conductors). Within a few centimetres of
        // largest_gap, mapper noise can split the conductors at the other
        // gap: the middle point then moves by the width of a side.
        double second_largest_gap = -1.0;
    };

    struct CorridorClassification {
        bool inside_corridor = false;
        bool on_positive_outer_side = false;
        bool on_negative_outer_side = false;
        double lateral_distance_to_middle = 0.0;
        double start_cross_dot = 0.0;
        double positive_outer_cross_dot = 0.0;
        double negative_outer_cross_dot = 0.0;
    };

    enum class InsideCorridorRouteKind {
        direct,
        same_side_exterior_clearance,
        top_clearance
    };

    struct InsideCorridorRoute {
        InsideCorridorRouteKind kind = InsideCorridorRouteKind::direct;
        std::vector<iii_drone::types::point_t> waypoints;
        std::vector<iii_drone::types::point_t> return_waypoints;
        // Index in waypoints for the low outside-corridor point, or -1 when
        // this route does not have a separately completed outside boundary.
        int outside_boundary_index = -1;
    };

    std::optional<PowerlineAxes> ComputeAxes(
        const iii_drone::types::vector_t & powerline_direction
    );

    std::optional<PowerlineAxes> ComputePylonAlignedAxes(
        const iii_drone::types::vector_t & powerline_direction,
        const iii_drone::types::point_t & pylon_a,
        const iii_drone::types::point_t & pylon_b
    );

    std::optional<double> ComputePowerlineAlignedYaw(
        const iii_drone::types::vector_t & powerline_direction,
        double current_yaw
    );

    // The heading that faces the selected outer conductor from the entry side
    // outside the corridor. A mission heading uses it only folded to the cable
    // axis (ComputeSensingPositionYaw): nothing on the aircraft must face the
    // conductor.
    std::optional<double> ComputeCableFacingYaw(
        const iii_drone::types::vector_t & cross_corridor_no_z,
        bool positive_side_is_entry
    );

    // Nothing on the aircraft has to face the conductor: only the cable axis
    // matters. Folds a cable-facing yaw to whichever of the two equivalent
    // headings (facing, or facing + pi) is nearer reference_yaw, the heading
    // the aircraft has when it starts the turn. The turn is then at most
    // pi/2. On a tie (within kCableAxisYawTieToleranceRad of pi/2) the facing
    // heading is kept, so the choice is deterministic. Returns a yaw in
    // [-pi, pi].
    inline constexpr double kCableAxisYawTieToleranceRad = 1e-6;

    double FoldCableAxisYaw(
        double cable_facing_yaw,
        double reference_yaw
    );

    struct SensingPositionYaw {
        // The cable-facing yaw of ComputeCableFacingYaw.
        double raw_yaw = 0.0;
        // raw_yaw folded by FoldCableAxisYaw toward the reference heading.
        double folded_yaw = 0.0;
    };

    // The yaw of the alignment at the sensing position: ComputeCableFacingYaw
    // folded toward reference_yaw (the heading transit preserves).
    std::optional<SensingPositionYaw> ComputeSensingPositionYaw(
        const iii_drone::types::vector_t & cross_corridor_no_z,
        bool positive_side_is_entry,
        double reference_yaw
    );

    // The yaw error that aligns an axis with the cable axis, folded to
    // [-pi/2, pi/2] (the cable has no direction). Used by
    // GetGripperAlignmentYaw.
    double WrapCableAxisYawError(double angle);

    // The world yaw of a line's axis (its x axis projected on the
    // horizontal), from its orientation in the world frame. No value for a
    // non-finite or vertical axis.
    std::optional<double> CableAxisWorldYaw(
        const iii_drone::types::quaternion_t & world_orientation
    );

    // Whether a cable axis agrees with the corridor axis within tolerance_rad
    // (either direction of the axis).
    bool CableAxisWithinCorridor(
        double cable_axis_yaw,
        double corridor_axis_yaw,
        double tolerance_rad
    );

    std::optional<iii_drone::types::point_t> SelectHighestPoint(
        const std::vector<iii_drone::types::point_t> & points
    );

    std::optional<PowerlineSideSplit> SplitByLargestLateralGap(
        const std::vector<iii_drone::types::point_t> & points,
        const iii_drone::types::vector_t & cross_corridor_no_z
    );

    std::optional<iii_drone::types::point_t> LowestPointByZ(
        const std::vector<iii_drone::types::point_t> & points
    );

    std::optional<iii_drone::types::point_t> FurthestPointXY(
        const std::vector<iii_drone::types::point_t> & points,
        const iii_drone::types::point_t & reference
    );

    bool PositiveSideIsEntrySide(const PowerlineSideSplit & split);

    CorridorClassification ClassifyCorridor(
        const iii_drone::types::point_t & start_position,
        const iii_drone::types::point_t & middle_point,
        const iii_drone::types::vector_t & cross_corridor_no_z,
        const iii_drone::types::point_t & positive_outer_point,
        const iii_drone::types::point_t & negative_outer_point,
        double inside_corridor_threshold_m
    );

    // Preserve the conductor's span station and altitude while clearing both
    // its horizontal margin and the corridor including arrival tolerance.
    // With corner_blend_radius_m (the blend radius a FollowWaypointPath
    // flies at this corner), the point also lies that far outside the
    // corridor band, so the blend of the boundary corner into the corridor
    // (it leaves the corner at most one blend radius inward) stays outside
    // the band and the route does not stop at the boundary
    // (CorridorStopIndices). Without it the band margin was as small as the
    // arrival tolerance whenever the outer conductor lay near the middle
    // point, which happens when the largest-lateral-gap split falls on the
    // other gap (SIM 2026-12-11/12: a 0.3 s stop in the approach).
    std::optional<iii_drone::types::point_t> OutsideCorridorClearancePoint(
        const iii_drone::types::point_t & outer_point,
        const iii_drone::types::point_t & middle_point,
        const iii_drone::types::vector_t & cross_corridor_no_z,
        bool positive_side,
        double inside_corridor_threshold_m,
        double completion_tolerance_m,
        double horizontal_clearance_m,
        double corner_blend_radius_m = 0.0
    );

    // The least lateral distance from the middle point at which a corridor
    // boundary waypoint lies: outside the band by twice the arrival tolerance
    // (an arrival there is never classified inside) and by the corner's blend
    // radius (its blend stays outside the band), plus 1 cm.
    double MinimumOutsideCorridorProjection(
        double inside_corridor_threshold_m,
        double completion_tolerance_m,
        double corner_blend_radius_m
    );

    InsideCorridorRoute BuildInsideCorridorReturnRoute(
        const iii_drone::types::point_t & start_position,
        const iii_drone::types::point_t & middle_point,
        const iii_drone::types::point_t & entry_under_point,
        const iii_drone::types::point_t & positive_outer_point,
        const iii_drone::types::point_t & negative_outer_point,
        const iii_drone::types::vector_t & cross_corridor_no_z,
        bool positive_side_is_entry,
        double inside_corridor_threshold_m,
        double completion_tolerance_m,
        double horizontal_clearance_m,
        double corner_blend_radius_m = 0.0
    );

    // How far the top conductor may rise above its stored overview height.
    // The overview stores each conductor as a straight line at the height
    // measured at one station of the span, but the conductor sags between
    // the pylons, and the attachments need not be level: anywhere in the
    // span it may be up to its sag above the stored height. With both pylons
    // known (pylon_a, pylon_b, horizontal positions) that is
    // sag_ratio * span; without them, or for a stored line outside the span
    // (another span), unknown_span_sag_m (at least).
    double TopConductorSagRise(
        const iii_drone::types::point_t & top_point,
        const std::optional<iii_drone::types::point_t> & pylon_a,
        const std::optional<iii_drone::types::point_t> & pylon_b,
        double sag_ratio,
        double unknown_span_sag_m
    );

    // The altitude of an over-the-top crossing: top_clearance_m above the
    // highest point of the top conductor's span (TopConductorSagRise above
    // the stored top line).
    double TopCrossingAltitude(
        const iii_drone::types::point_t & top_point,
        const std::optional<iii_drone::types::point_t> & pylon_a,
        const std::optional<iii_drone::types::point_t> & pylon_b,
        double sag_ratio,
        double unknown_span_sag_m,
        double top_clearance_m
    );

    // The corner geometry FollowWaypointPath (Core WaypointPathPlanner)
    // flies at a blended waypoint: the curve leaves the straight route at
    // entry, a blend radius (at most 0.45 of the incoming leg) before the
    // corner, and rejoins it at exit, the same distance along the outgoing
    // leg. The curve lies inside the triangle (entry, corner, exit).
    struct BlendedCorner {
        iii_drone::types::point_t entry;
        iii_drone::types::point_t corner;
        iii_drone::types::point_t exit;
    };

    std::optional<BlendedCorner> ComputeBlendedCorner(
        const iii_drone::types::point_t & previous,
        const iii_drone::types::point_t & corner,
        const iii_drone::types::point_t & next,
        double blend_radius_m
    );

    // A blended corner is corridor-safe when its whole triangle lies outside
    // the corridor on one side (lateral distance to the middle conductor at
    // least inside_corridor_threshold_m), or above the corridor (no point
    // lower than minimum_over_corridor_z). Then the curve cannot cut into the
    // corridor where the straight route does not.
    bool BlendedCornerIsCorridorSafe(
        const BlendedCorner & corner,
        const iii_drone::types::point_t & middle_point,
        const iii_drone::types::vector_t & cross_corridor_no_z,
        double inside_corridor_threshold_m,
        double minimum_over_corridor_z
    );

    // Why the corner at waypoints[index] of a route stops (for the flight
    // record): its blend triangle's lateral distances from the middle point
    // (entry, corner, exit) against the band, and its altitudes against the
    // over-corridor floor; or that it has no incoming leg or a zero-length leg.
    std::string DescribeCornerStop(
        const std::optional<iii_drone::types::point_t> & start,
        const std::vector<iii_drone::types::point_t> & waypoints,
        std::size_t index,
        double blend_radius_m,
        const iii_drone::types::point_t & middle_point,
        const iii_drone::types::vector_t & cross_corridor_no_z,
        double inside_corridor_threshold_m,
        double minimum_over_corridor_z
    );

    // The waypoints of a route flown as one blended FollowWaypointPath that
    // must stop instead of blending: every corner whose blend is not
    // corridor-safe (the blend is rejected), plus corners with a zero-length
    // leg. The last waypoint always stops and is not listed. start is where
    // the path begins (the first incoming leg); without it (nullopt) the
    // first corner always stops.
    std::vector<int> CorridorStopIndices(
        const std::optional<iii_drone::types::point_t> & start,
        const std::vector<iii_drone::types::point_t> & waypoints,
        double blend_radius_m,
        const iii_drone::types::point_t & middle_point,
        const iii_drone::types::vector_t & cross_corridor_no_z,
        double inside_corridor_threshold_m,
        double minimum_over_corridor_z
    );

    bool PylonSpanMatchesPowerlineDirection(
        const iii_drone::types::point_t & pylon_a,
        const iii_drone::types::point_t & pylon_b,
        const iii_drone::types::vector_t & powerline_direction_no_z,
        double max_mismatch_rad
    );

} // namespace powerline_geometry
} // namespace behavior
} // namespace iii_drone
