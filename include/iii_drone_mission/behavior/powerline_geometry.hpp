#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

/*****************************************************************************/
// Std:

#include <cstddef>
#include <limits>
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
        // The two widest gaps between laterally adjacent conductors (-1 where
        // there is none).
        double largest_gap = -1.0;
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
    // arrival tolerance whenever the outer conductor lay near the band's
    // centre (SIM 2026-12-11/12, when the centre was still the midpoint of
    // the widest gap and the split fell on the other gap: a 0.3 s stop).
    // middle_point is the band centre (CorridorFrame::band_centre).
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

    // The least lateral distance from the band centre at which a corridor
    // boundary waypoint lies: outside the band by twice the arrival tolerance
    // (an arrival there is never classified inside) and by the corner's blend
    // radius (its blend stays outside the band), plus 1 cm.
    double MinimumOutsideCorridorProjection(
        double inside_corridor_threshold_m,
        double completion_tolerance_m,
        double corner_blend_radius_m
    );

    // middle_point is the band centre (the classification); passage_point,
    // where given, is the direct route's waypoint between the conductors
    // (the corridor frame's passage), else the band centre.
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
        double corner_blend_radius_m = 0.0,
        const std::optional<iii_drone::types::point_t> & passage_point = std::nullopt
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
    // the corridor on one side (lateral distance from the band centre at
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
    // record): its blend triangle's lateral distances from the band centre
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

    /*************************************************************************/
    // The corridor frame (N85, 2026-12-12)
    //
    // Every decision of the approach geometry is made on values that a few
    // centimetres of overview noise cannot reorder: the stored overview
    // differs per session, and an argmax over near-equal values (the widest
    // of two near-equal gaps, the lower of two equal sides) used to change
    // the route class. The band is centred on the middle of the conductors'
    // full sideways spread (it moves at most as far as an outer conductor
    // does); the widest gap only places the waypoint where the drone passes
    // between conductors; each near tie has a stable tie-break.
    /*************************************************************************/

    // Conductors laterally within this of a side's outermost conductor form
    // that side's outer column (a vertical stack): the side's target is the
    // column's lowest conductor, the only one reachable from below.
    inline constexpr double kOuterColumnToleranceM = 0.5;
    // Sides whose targets differ in height by at most this are tied: the
    // entry side is then the side the start is on (no crossing), instead of
    // whichever is a few centimetres higher in this overview.
    inline constexpr double kEntryHeightTieM = 0.5;
    // Gaps within this of the widest gap are tied for the inside-corridor
    // waypoint: the one nearest the entry side's outer conductor is used.
    inline constexpr double kPassageGapTieM = 0.5;
    // A highest conductor at least this far above every other one, lying
    // laterally between the two outer columns, is the top (reference)
    // conductor of the cross-section (the corridor inspection's sides leave
    // it out). Real tops stand about 3 m above the next conductor (HCA
    // 2026-12-08: 3.1 m, SIM: 3.0 m); conductors of similar height have no
    // top conductor.
    inline constexpr double kTopConductorMarginM = 1.5;

    struct CorridorSide {
        // The lowest conductor of the side's outer column (a stored point).
        iii_drone::types::point_t target;
        // target moved sideways to the column's outermost lateral: the
        // side's outer limit (clearance points, start classification).
        iii_drone::types::point_t outer;
        // Lateral of the outermost conductor, measured from the band centre.
        double outer_lateral = 0.0;
        std::size_t column_size = 0;
    };

    struct CorridorFrame {
        iii_drone::types::vector_t cross;  // unit, horizontal
        // Conductor laterals measured from the band centre, ascending, and
        // the gaps between neighbours.
        std::vector<double> laterals;
        std::vector<double> gaps;
        // The middle of the full sideways spread; the band is centred here.
        double centre_lateral = 0.0;  // absolute (xy . cross)
        double half_spread = 0.0;
        iii_drone::types::point_t band_centre;
        CorridorSide positive;
        CorridorSide negative;
        bool positive_is_entry = false;
        // True when the targets' heights tie (kEntryHeightTieM) and the
        // start's side decided the entry side.
        bool entry_by_start_side = false;
        double start_lateral = 0.0;  // from the band centre
        // The waypoint where the drone passes between conductors: halfway
        // across the passage gap.
        iii_drone::types::point_t passage_point;
        double passage_lateral = 0.0;  // from the band centre
        double passage_gap = 0.0;
        double widest_gap = 0.0;
        // The widest of the other gaps (-1 with a single gap).
        double runner_up_gap = -1.0;
        // True when the passage gap was chosen among tied gaps
        // (kPassageGapTieM) by its nearness to the entry side.
        bool passage_by_entry_side = false;
    };

    // Lateral (horizontal, across the corridor) coordinate of a point.
    double LateralOf(
        const iii_drone::types::point_t & point,
        const iii_drone::types::vector_t & cross_corridor_no_z
    );

    // The corridor frame of the stored conductors (at least two) for a start
    // position (the entry-side tie-break). No value without a cross axis.
    std::optional<CorridorFrame> ComputeCorridorFrame(
        const std::vector<iii_drone::types::point_t> & points,
        const iii_drone::types::vector_t & cross_corridor_no_z,
        const iii_drone::types::point_t & start_position
    );

    // One line for the flight record: the band centre, the laterals and
    // gaps, the passage gap with its margin to the runner-up, the outer
    // columns and the entry decision with its values.
    std::string DescribeCorridorFrame(const CorridorFrame & frame);

    // The corridor sides for the corridor inspection: the top conductor
    // (kTopConductorMarginM, between the outer columns) is the cross-section
    // reference and belongs to neither side; every other conductor belongs
    // to the side of the band centre it lies on. middle_point is the band
    // centre. largest_gap and second_largest_gap are the two widest gaps.
    std::optional<PowerlineSideSplit> SplitCorridorSides(
        const std::vector<iii_drone::types::point_t> & points,
        const iii_drone::types::vector_t & cross_corridor_no_z
    );

    // The laterally outermost point of a side (positive: largest lateral).
    std::optional<iii_drone::types::point_t> OutermostLateralPoint(
        const std::vector<iii_drone::types::point_t> & points,
        const iii_drone::types::vector_t & cross_corridor_no_z,
        bool positive
    );

    // The over-the-top crossing altitude over every stored conductor
    // (TopCrossingAltitude of each, the highest wins): with conductors of
    // equal height it does not depend on which one counts as the top.
    // deciding_index (optional) receives the deciding conductor.
    double TopCrossingAltitudeOverConductors(
        const std::vector<iii_drone::types::point_t> & points,
        const std::optional<iii_drone::types::point_t> & pylon_a,
        const std::optional<iii_drone::types::point_t> & pylon_b,
        double sag_ratio,
        double unknown_span_sag_m,
        double top_clearance_m,
        std::size_t * deciding_index = nullptr
    );

    // The route classes of the approach (PowerlineWaypointProvider).
    enum class ApproachRouteKind {
        // Inside the band, below the top conductor: through the passage
        // under the conductors to the target.
        inside_direct,
        // Inside the band but beyond the entry side's outer conductor: out
        // to the boundary, down, in.
        inside_same_side_exterior,
        // Beyond the entry side's outer conductor: the boundary, then in.
        entry_side_exterior,
        // Between the outer conductors outside the band (or above the top
        // conductor): over the top to the entry side.
        over_top_from_between,
        // Beyond the other side's outer conductor: over the top.
        over_top_from_opposite_side,
    };

    const char * ApproachRouteKindName(ApproachRouteKind kind);

    struct ApproachPlanInputs {
        std::vector<iii_drone::types::point_t> conductors;
        iii_drone::types::vector_t cross_corridor_no_z;
        iii_drone::types::vector_t direction_no_z;
        iii_drone::types::point_t start;
        // The over-the-top crossing altitude and the top conductor's height.
        double top_crossing_z = 0.0;
        double highest_z = 0.0;
        double top_clearance_m = 0.0;
        double inside_corridor_threshold_m = 0.0;
        double completion_tolerance_m = 0.0;
        double horizontal_clearance_m = 0.0;
        double blend_radius_m = 0.0;
        double under_cable_clearance_m = 0.0;
        // Every waypoint is raised to at least this altitude.
        double minimum_waypoint_z = -std::numeric_limits<double>::infinity();
        // A start inside the band beyond the pylon span climbs straight up
        // to the crossing altitude first.
        bool start_beyond_pylon_span = false;
    };

    struct RaisedWaypoint {
        const char * route;
        std::size_t index;
        double from_z;
        double to_z;
    };

    struct ApproachPlan {
        CorridorFrame frame;
        CorridorClassification start_classification;
        ApproachRouteKind kind = ApproachRouteKind::entry_side_exterior;
        bool vertical_escape = false;
        bool start_below_top_conductor = false;
        // The target conductor (a stored point) and the sensing position
        // under it.
        iii_drone::types::point_t target;
        iii_drone::types::point_t under_target;
        std::vector<iii_drone::types::point_t> depart;        // without the start
        std::vector<iii_drone::types::point_t> return_route;  // ends at the start
        int depart_outside_boundary_index = -1;
        int return_outside_boundary_index = -1;
        // The corridor boundary waypoint (the depart route's), if any, and
        // its lateral from the band centre.
        std::optional<iii_drone::types::point_t> boundary;
        double boundary_lateral = 0.0;
        std::vector<int> depart_stop_indices;
        std::vector<int> return_stop_indices;
        double minimum_over_corridor_z = 0.0;
        std::vector<RaisedWaypoint> raised;
    };

    // The approach to the sensing position under the entry side's target
    // conductor and its return, as PowerlineWaypointProvider flies them.
    // No value without a corridor frame or finite clearance points.
    std::optional<ApproachPlan> PlanPowerlineApproach(const ApproachPlanInputs & inputs);

} // namespace powerline_geometry
} // namespace behavior
} // namespace iii_drone
