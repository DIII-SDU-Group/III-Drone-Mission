#include <gtest/gtest.h>

#include <iii_drone_mission/behavior/action_nodes/inspection_waypoint_progress_nodes.hpp>
#include <iii_drone_mission/behavior/action_nodes/phase_waypoint_provider_action_node.hpp>
#include <iii_drone_mission/behavior/powerline_geometry.hpp>

#include <algorithm>
#include <cmath>
#include <deque>
#include <vector>

using iii_drone::behavior::BuildCorridorInspectionRoute;
using iii_drone::behavior::CorridorInspectionResume;
using iii_drone::behavior::EvaluateCorridorInspectionStart;
using iii_drone::behavior::FindCorridorRouteClearanceViolation;
using iii_drone::behavior::InspectionWaypointShouldBlendToNext;
using iii_drone::behavior::NextInspectionWaypointIndex;
using iii_drone::behavior::powerline_geometry::ComputePowerlineAlignedYaw;
using iii_drone::behavior::powerline_geometry::ComputePylonAlignedAxes;
using iii_drone::behavior::powerline_geometry::ComputeCableFacingYaw;
using iii_drone::behavior::powerline_geometry::ComputeSensingPositionYaw;
using iii_drone::behavior::powerline_geometry::FoldCableAxisYaw;
using iii_drone::behavior::powerline_geometry::WrapCableAxisYawError;
using iii_drone::types::point_t;
using iii_drone::types::vector_t;

namespace {

    point_t point(double x, double y, double z) {
        point_t value;
        value << x, y, z;
        return value;
    }

    const std::vector<point_t> kConductors{
        point(0.0, -2.0, 5.0),
        point(0.0, -1.0, 6.0),
        point(0.0, 1.0, 6.0),
        point(0.0, 2.0, 5.0),
    };

    const vector_t kPowerlineDirection = point(1.0, 0.0, 0.0);
    const point_t kPylonStart = point(0.0, 0.0, 0.0);
    const point_t kPylonEnd = point(10.0, 0.0, 0.0);

    auto buildRoute(const point_t & start) {
        return BuildCorridorInspectionRoute(
            kConductors,
            kPowerlineDirection,
            kPylonStart,
            kPylonEnd,
            start,
            1.5,
            2.0,
            2.0,
            2.0,
            3.0,
            0.5,
            0.35
        );
    }

    void expectPointNear(
        const point_t & actual,
        double expected_x,
        double expected_y,
        double expected_z
    ) {
        EXPECT_NEAR(actual[0], expected_x, 1e-6);
        EXPECT_NEAR(actual[1], expected_y, 1e-6);
        EXPECT_NEAR(actual[2], expected_z, 1e-6);
    }

    double wrapToPi(double angle) {
        return std::atan2(std::sin(angle), std::cos(angle));
    }

    // Angular distance between two headings, in [0, pi].
    double headingDistance(double lhs, double rhs) {
        return std::abs(wrapToPi(lhs - rhs));
    }

    // The cross-corridor axis of the 2026-12-08 P2 flight's overview.
    const vector_t kFieldCrossAxis = point(0.969, -0.246, 0.0);

    void expectFoldedYaw(double raw_yaw, double start_yaw) {
        const double folded = FoldCableAxisYaw(raw_yaw, start_yaw);
        EXPECT_GE(folded, -M_PI);
        EXPECT_LE(folded, M_PI);
        // Same cable axis as the raw heading: facing or facing + pi.
        EXPECT_NEAR(std::sin(folded - raw_yaw), 0.0, 1e-9);
        // At most a 90 degree turn from the start heading.
        EXPECT_LE(headingDistance(folded, start_yaw), M_PI_2 + 1e-6)
            << "raw=" << raw_yaw << " start=" << start_yaw;
        // Never the farther of the two headings.
        EXPECT_LE(
            headingDistance(folded, start_yaw),
            headingDistance(folded + M_PI, start_yaw) + 1e-6
        );
    }

} // namespace

TEST(CorridorInspectionYaw, AlignsWithHorizontalPowerlineDirection) {
    const auto yaw = ComputePowerlineAlignedYaw(point(1.0, 1.0, 4.0), 0.0);

    ASSERT_TRUE(yaw);
    EXPECT_NEAR(*yaw, M_PI_4, 1e-6);
}

TEST(PowerlineGeometry, FacesCableFromPositiveEntrySide) {
    const auto yaw = ComputeCableFacingYaw(point(0.969, -0.246, 0.0), true);

    ASSERT_TRUE(yaw);
    EXPECT_NEAR(*yaw, std::atan2(0.246, -0.969), 1e-6);
}

TEST(PowerlineGeometry, FacesCableFromNegativeEntrySide) {
    const auto yaw = ComputeCableFacingYaw(point(0.969, -0.246, 0.0), false);

    ASSERT_TRUE(yaw);
    EXPECT_NEAR(*yaw, std::atan2(-0.246, 0.969), 1e-6);
}

TEST(PowerlineGeometry, RejectsDegenerateCableFacingAxis) {
    EXPECT_FALSE(ComputeCableFacingYaw(point(0.0, 0.0, 5.0), false));
}

TEST(CorridorInspectionYaw, SelectsNearestEquivalentAxisHeading) {
    const auto yaw = ComputePowerlineAlignedYaw(kPowerlineDirection, 3.0);

    ASSERT_TRUE(yaw);
    EXPECT_NEAR(*yaw, M_PI, 1e-6);
}

TEST(CorridorInspectionYaw, RejectsVerticalDirection) {
    EXPECT_FALSE(ComputePowerlineAlignedYaw(point(0.0, 0.0, 1.0), 0.0));
}

TEST(CorridorInspectionGeometry, UsesPylonSpanAsLongBaselineCorridorAxis) {
    const auto axes = ComputePylonAlignedAxes(
        point(0.147, 0.989, 0.0),
        point(-5.18, -6.98, 0.0),
        point(1.37, 19.09, 0.0)
    );

    ASSERT_TRUE(axes);
    const vector_t expected = point(6.55, 26.07, 0.0).normalized();
    EXPECT_NEAR(axes->direction_no_z[0], expected[0], 1e-6);
    EXPECT_NEAR(axes->direction_no_z[1], expected[1], 1e-6);
    EXPECT_GT(axes->direction_no_z.dot(point(0.147, 0.989, 0.0)), 0.0);
}

TEST(CorridorInspectionGeometry, UsesPylonAxisDespiteLargeMapperDisagreement) {
    const auto axes = ComputePylonAlignedAxes(
        point(1.0, 0.0, 0.0),
        point(0.0, 0.0, 0.0),
        point(0.0, 10.0, 0.0)
    );

    ASSERT_TRUE(axes);
    EXPECT_NEAR(axes->direction_no_z[0], 0.0, 1e-6);
    EXPECT_NEAR(std::abs(axes->direction_no_z[1]), 1.0, 1e-6);
}

TEST(CorridorInspectionRoute, StopsInsidePylonsAndClimbsOnlyForCrossings) {
    const auto route = buildRoute(point(2.0, 3.5, 6.0));

    ASSERT_TRUE(route);
    EXPECT_EQ(route->selected_route, "positive_start");
    EXPECT_EQ(route->loop_start_index, 0U);
    ASSERT_EQ(route->waypoints.size(), 8U);
    expectPointNear(route->waypoints[0], 4.0, 3.5, 6.0);
    expectPointNear(route->waypoints[1], 4.0, 3.5, 7.5);
    expectPointNear(route->waypoints[2], 4.0, -3.5, 7.5);
    expectPointNear(route->waypoints[3], 4.0, -3.5, 6.0);
    expectPointNear(route->waypoints[4], 6.0, -3.5, 6.0);
    expectPointNear(route->waypoints[5], 6.0, -3.5, 7.5);
    expectPointNear(route->waypoints[6], 6.0, 3.5, 7.5);
    expectPointNear(route->waypoints[7], 6.0, 3.5, 6.0);
}

TEST(CorridorInspectionRoute, UsesHighestConductorOnEachSideIndependently) {
    const std::vector<point_t> asymmetric_conductors{
        point(0.0, -2.0, 4.0),
        point(0.0, -1.0, 5.0),
        point(0.0, 1.0, 7.0),
        point(0.0, 2.0, 6.0),
    };

    const auto route = BuildCorridorInspectionRoute(
        asymmetric_conductors,
        kPowerlineDirection,
        kPylonStart,
        kPylonEnd,
        point(2.0, 3.5, 7.0),
        1.5,
        2.0,
        2.0,
        2.0,
        3.0,
        0.5,
        0.35
    );

    ASSERT_TRUE(route);
    ASSERT_EQ(route->waypoints.size() - route->loop_start_index, 8U);
    expectPointNear(route->waypoints[0], 4.0, 3.5, 7.0);
    expectPointNear(route->waypoints[1], 4.0, 3.5, 8.5);
    expectPointNear(route->waypoints[2], 4.0, -3.5, 8.5);
    expectPointNear(route->waypoints[3], 4.0, -3.5, 5.0);
    expectPointNear(route->waypoints[4], 6.0, -3.5, 5.0);
    expectPointNear(route->waypoints[5], 6.0, -3.5, 8.5);
}

TEST(CorridorInspectionRoute, ExcludesCentralTopConductorFromSideFlightAltitudes) {
    const std::vector<point_t> conductors_with_central_top{
        point(0.0, -2.0, 4.5),
        point(0.0, 0.0, 9.4),
        point(0.0, 2.0, 6.4),
        point(0.0, 2.1, 2.6),
    };

    const auto route = BuildCorridorInspectionRoute(
        conductors_with_central_top,
        kPowerlineDirection,
        kPylonStart,
        kPylonEnd,
        point(2.0, -3.5, 4.5),
        1.5,
        2.0,
        2.0,
        2.0,
        3.0,
        0.5,
        0.35
    );

    ASSERT_TRUE(route);
    ASSERT_EQ(route->waypoints.size() - route->loop_start_index, 8U);
    const auto loop = route->loop_start_index;
    EXPECT_NEAR(route->waypoints[loop + 0][2], 4.5, 1e-6);
    EXPECT_NEAR(route->waypoints[loop + 3][2], 6.4, 1e-6);
    EXPECT_NEAR(route->waypoints[loop + 4][2], 6.4, 1e-6);
    EXPECT_NEAR(route->waypoints[loop + 7][2], 4.5, 1e-6);
    EXPECT_NEAR(route->waypoints[loop + 1][2], 10.9, 1e-6);
    EXPECT_NEAR(route->waypoints[loop + 2][2], 10.9, 1e-6);
}

TEST(CorridorInspectionRoute, SelectsNearestSideAndReverseDirection) {
    const auto route = buildRoute(point(8.0, -3.5, 6.0));

    ASSERT_TRUE(route);
    EXPECT_EQ(route->selected_route, "negative_end");
    EXPECT_EQ(route->loop_start_index, 0U);
    ASSERT_EQ(route->waypoints.size(), 8U);
    expectPointNear(route->waypoints[0], 6.0, -3.5, 6.0);
    expectPointNear(route->waypoints[1], 6.0, -3.5, 7.5);
    expectPointNear(route->waypoints[2], 6.0, 3.5, 7.5);
    expectPointNear(route->waypoints[3], 6.0, 3.5, 6.0);
    expectPointNear(route->waypoints[4], 4.0, 3.5, 6.0);
}

TEST(CorridorInspectionRoute, RejectsFreshStartInsideCorridorBeforeMotion) {
    const auto route = buildRoute(point(5.0, 0.0, 2.0));

    EXPECT_FALSE(route);
}

TEST(CorridorInspectionRoute, RejectsFreshStartInsideClearanceEvenAboveCorridor) {
    const auto route = buildRoute(point(5.0, 2.5, 8.0));

    EXPECT_FALSE(route);
}

TEST(CorridorInspectionRoute, UsesDirectIngressToNearestSameSideLegPoint) {
    const auto route = buildRoute(point(5.0, 4.5, 9.0));

    ASSERT_TRUE(route);
    EXPECT_EQ(route->selected_route, "positive_start");
    EXPECT_EQ(route->loop_start_index, 1U);
    ASSERT_EQ(route->waypoints.size(), 9U);
    expectPointNear(route->waypoints[0], 5.0, 3.5, 6.0);
    expectPointNear(route->waypoints[1], 4.0, 3.5, 6.0);
}

TEST(CorridorInspectionRoute, UsesDirectIngressOnNegativeSideWithoutCrossingCorridor) {
    const auto route = buildRoute(point(5.5, -5.0, 4.0));

    ASSERT_TRUE(route);
    EXPECT_EQ(route->selected_route, "negative_end");
    EXPECT_EQ(route->loop_start_index, 1U);
    expectPointNear(route->waypoints[0], 5.5, -3.5, 6.0);
}

TEST(CorridorInspectionEligibility, ReportsClearanceSpanAndIngress) {
    const auto eligibility = EvaluateCorridorInspectionStart(
        kConductors,
        kPowerlineDirection,
        kPylonStart,
        kPylonEnd,
        point(5.0, 4.0, 30.0),
        1.5,
        2.0,
        2.0,
        0.5,
        0.35
    );

    EXPECT_TRUE(eligibility.evaluable);
    EXPECT_TRUE(eligibility.eligible);
    EXPECT_EQ(eligibility.side, "positive");
    EXPECT_NEAR(eligibility.measured_lateral_clearance_m, 2.0, 1e-6);
    EXPECT_NEAR(eligibility.required_lateral_clearance_m, 1.5, 1e-6);
    EXPECT_TRUE(eligibility.between_pylons);
    EXPECT_NEAR(eligibility.distance_from_start_boundary_m, 5.5, 1e-6);
    EXPECT_NEAR(eligibility.distance_to_end_boundary_m, 5.5, 1e-6);
    EXPECT_TRUE(eligibility.ingress_point_valid);
    expectPointNear(eligibility.ingress_point, 5.0, 3.5, 6.0);
    EXPECT_TRUE(eligibility.failure_reasons.empty());
}

TEST(CorridorInspectionEligibility, RejectsLongitudinalStartBeyondMargin) {
    const auto before = buildRoute(point(-0.6, 4.0, 6.0));
    const auto at_margin = buildRoute(point(-0.5, 4.0, 6.0));
    const auto after = buildRoute(point(10.6, -4.0, 6.0));

    EXPECT_FALSE(before);
    EXPECT_TRUE(at_margin);
    EXPECT_FALSE(after);
}

TEST(CorridorInspectionEligibility, HasNoCorridorRelativeMaximumAltitude) {
    const auto route = buildRoute(point(5.0, -4.0, 100.0));

    ASSERT_TRUE(route);
    expectPointNear(route->waypoints.front(), 5.0, -3.5, 6.0);
}

TEST(CorridorInspectionRoute, ResumesInterruptedSegmentAtItsActiveTarget) {
    const point_t interrupted_position = point(4.0, -3.5, 6.75);
    const CorridorInspectionResume resume{
        "positive_start",
        3,
        0,
        0,
        interrupted_position,
    };

    const auto route = BuildCorridorInspectionRoute(
        kConductors,
        kPowerlineDirection,
        kPylonStart,
        kPylonEnd,
        interrupted_position,
        1.5,
        2.0,
        2.0,
        2.0,
        3.0,
        0.5,
        0.35,
        resume,
        0.75
    );

    ASSERT_TRUE(route);
    EXPECT_EQ(route->selected_route, "positive_start");
    EXPECT_TRUE(route->resumed);
    EXPECT_EQ(route->loop_route_offset, 3U);
    EXPECT_EQ(route->loop_start_index, 0U);
    ASSERT_EQ(route->waypoints.size(), 8U);
    expectPointNear(route->waypoints[0], 4.0, -3.5, 6.0);
    expectPointNear(route->waypoints[1], 6.0, -3.5, 6.0);
    expectPointNear(route->waypoints[7], 4.0, -3.5, 7.5);
}

// HIL: interrupted at the ingress point while still heading for it (active
// waypoint 0, loop start 1). Back there after charging, a fresh start is
// rejected as inside the corridor; the resume continues at the loop start.
TEST(CorridorInspectionRoute, ResumesIngressInterruptionAtLoopStart) {
    // The ingress point of a fresh start from (5.0, 4.5, 9.0).
    const point_t interrupted_position = point(5.0, 3.5, 6.0);
    const CorridorInspectionResume resume{
        "positive_start",
        0,
        1,
        0,
        interrupted_position,
    };

    const auto route = BuildCorridorInspectionRoute(
        kConductors,
        kPowerlineDirection,
        kPylonStart,
        kPylonEnd,
        interrupted_position,
        1.5,
        2.0,
        2.0,
        2.0,
        3.0,
        0.5,
        0.35,
        resume,
        0.75
    );

    ASSERT_TRUE(route);
    EXPECT_EQ(route->selected_route, "positive_start");
    EXPECT_TRUE(route->resumed);
    EXPECT_EQ(route->loop_route_offset, 0U);
    EXPECT_EQ(route->loop_start_index, 0U);
    ASSERT_EQ(route->waypoints.size(), 8U);
    expectPointNear(route->waypoints[0], 4.0, 3.5, 6.0);
    expectPointNear(route->waypoints[1], 4.0, 3.5, 7.5);
}

TEST(CorridorInspectionRoute, AccumulatesResumeOffsetAcrossChargingCycles) {
    const point_t interrupted_position = point(5.0, -3.5, 6.0);
    const CorridorInspectionResume resume{
        "positive_start",
        2,
        0,
        3,
        interrupted_position,
    };

    const auto route = BuildCorridorInspectionRoute(
        kConductors,
        kPowerlineDirection,
        kPylonStart,
        kPylonEnd,
        interrupted_position,
        1.5,
        2.0,
        2.0,
        2.0,
        3.0,
        0.5,
        0.35,
        resume,
        0.75
    );

    ASSERT_TRUE(route);
    EXPECT_TRUE(route->resumed);
    EXPECT_EQ(route->loop_route_offset, 5U);
    expectPointNear(route->waypoints[0], 6.0, -3.5, 7.5);
}

TEST(CorridorInspectionRoute, RejectsPylonsThatDoNotFollowCorridor) {
    const auto route = BuildCorridorInspectionRoute(
        kConductors,
        kPowerlineDirection,
        kPylonStart,
        point(0.0, 10.0, 0.0),
        point(0.0, 0.0, 2.0),
        1.5,
        2.0,
        2.0,
        2.0,
        3.0,
        0.5,
        0.35
    );

    EXPECT_FALSE(route);
}

TEST(CorridorInspectionRoute, UsesLongBaselinePylonDirectionForInspectionLegs) {
    const double heading_error = 0.1;
    const point_t pylon_end = point(
        10.0 * std::cos(heading_error),
        10.0 * std::sin(heading_error),
        0.0
    );
    const point_t valid_positive_start = point(
        5.0 * std::cos(heading_error) - 4.0 * std::sin(heading_error),
        5.0 * std::sin(heading_error) + 4.0 * std::cos(heading_error),
        6.0
    );
    const auto route = BuildCorridorInspectionRoute(
        kConductors,
        kPowerlineDirection,
        kPylonStart,
        pylon_end,
        valid_positive_start,
        1.5,
        2.0,
        2.0,
        2.0,
        3.0,
        0.5,
        0.35
    );

    ASSERT_TRUE(route);
    ASSERT_EQ(route->waypoints.size() - route->loop_start_index, 8U);
    vector_t expected_direction = pylon_end - kPylonStart;
    expected_direction[2] = 0.0;
    expected_direction.normalize();
    vector_t inspection_leg =
        route->waypoints[route->loop_start_index + 4] -
        route->waypoints[route->loop_start_index + 3];
    inspection_leg[2] = 0.0;
    inspection_leg.normalize();
    EXPECT_NEAR(std::abs(inspection_leg.dot(expected_direction)), 1.0, 1e-6);
}

TEST(InspectionWaypointProgress, WrapsToLoopStartAfterOneTimeApproach) {
    EXPECT_EQ(NextInspectionWaypointIndex(0, 7, 3), 1);
    EXPECT_EQ(NextInspectionWaypointIndex(6, 7, 3), 3);
    EXPECT_FALSE(NextInspectionWaypointIndex(6, 7, 7));
    EXPECT_FALSE(NextInspectionWaypointIndex(0, 0, 0));
}

TEST(InspectionWaypointProgress, BlendsEveryRepeatingLoopWaypoint) {
    for (int index = 0; index < 8; ++index) {
        EXPECT_EQ(InspectionWaypointShouldBlendToNext(index, 8, 0), true);
    }

    EXPECT_EQ(InspectionWaypointShouldBlendToNext(0, 11, 3), true);
    EXPECT_EQ(InspectionWaypointShouldBlendToNext(1, 11, 3), true);
    EXPECT_EQ(InspectionWaypointShouldBlendToNext(2, 11, 3), false);
    for (int index = 3; index < 11; ++index) {
        EXPECT_EQ(InspectionWaypointShouldBlendToNext(index, 11, 3), true);
    }
    EXPECT_FALSE(InspectionWaypointShouldBlendToNext(0, 7, 0));
}

TEST(CorridorInspectionRoute, ReportsWhyAResumedStartCannotBeRouted) {
    // A resume that does not apply (vehicle far from the interruption point)
    // falls back to a fresh start; when that is rejected too, the reason must
    // name both, so an in-flight failure is diagnosable from the log alone.
    const CorridorInspectionResume resume{
        "positive_start", 3, 1, 0, point(4.0, -3.5, 6.75)};
    std::string reason;
    const auto route = BuildCorridorInspectionRoute(
        kConductors, kPowerlineDirection, kPylonStart, kPylonEnd,
        point(5.0, 0.0, 2.0), 1.5, 2.0, 2.0, 2.0, 3.0, 0.5, 0.35,
        resume, 0.75, &reason);

    EXPECT_FALSE(route);
    EXPECT_NE(reason.find("resume (route=positive_start waypoint=3 loop_start=1"), std::string::npos) << reason;
    EXPECT_NE(reason.find("fresh start rejected:"), std::string::npos) << reason;
    EXPECT_NE(reason.find("inside the corridor"), std::string::npos) << reason;
}

TEST(CorridorInspectionRoute, ReportsInvalidGeometry) {
    std::string reason;
    const auto route = BuildCorridorInspectionRoute(
        {point(5.0, 0.0, 6.0)}, kPowerlineDirection, kPylonStart, kPylonEnd,
        point(5.0, -5.0, 6.0), 1.5, 2.0, 2.0, 2.0, 3.0, 0.5, 0.35,
        std::nullopt, 0.75, &reason);

    EXPECT_FALSE(route);
    EXPECT_EQ(reason, "inspection geometry or configuration is invalid");
}

// SIM 2026-12-04: the stored pylon overview ran 7.4 deg off the conductors,
// and the 6.2 m side leg converged to 0.63 m from a conductor at the
// 2.0 m clearance. The legs stay on the pylon axis but move out until the
// whole route keeps the clearance to every conductor.
TEST(CorridorInspectionRoute, WidensLegsThatConvergeOnMisalignedConductors) {
    const double misalignment = 7.4 * M_PI / 180.0;
    const vector_t conductor_direction = point(std::cos(misalignment), std::sin(misalignment), 0.0);
    const point_t pylon_end = point(30.0, 0.0, 0.0);
    const point_t start = point(15.0, 6.0, 6.0);
    const auto route = BuildCorridorInspectionRoute(
        kConductors, conductor_direction, kPylonStart, pylon_end, start,
        1.5, 2.0, 2.0, 2.0, 3.0, 0.5, 0.35);
    ASSERT_TRUE(route);
    const auto violation = FindCorridorRouteClearanceViolation(
        route->waypoints, kConductors, {1, 2, 3, 4}, conductor_direction, 1.5);
    EXPECT_FALSE(violation) << *violation;

    const auto aligned = BuildCorridorInspectionRoute(
        kConductors, kPowerlineDirection, kPylonStart, pylon_end, start,
        1.5, 2.0, 2.0, 2.0, 3.0, 0.5, 0.35);
    ASSERT_TRUE(aligned);
    double widest = 0.0;
    double aligned_widest = 0.0;
    for (const auto & waypoint : route->waypoints) widest = std::max(widest, static_cast<double>(std::abs(waypoint[1])));
    for (const auto & waypoint : aligned->waypoints) aligned_widest = std::max(aligned_widest, static_cast<double>(std::abs(waypoint[1])));
    EXPECT_GT(widest, aligned_widest + 0.5);

    // The legs still follow the pylon axis.
    vector_t leg = route->waypoints[route->loop_start_index + 4] - route->waypoints[route->loop_start_index + 3];
    leg[2] = 0.0;
    EXPECT_NEAR(std::abs(leg.normalized()[0]), 1.0, 1e-6);
}

TEST(CorridorInspectionRoute, ClearanceGuardNamesTheSegmentAndConductor) {
    const std::deque<point_t> waypoints{
        point(0.0, 4.0, 6.0),
        point(10.0, 4.0, 6.0),
        point(10.0, 2.5, 6.0),
    };
    const auto violation = FindCorridorRouteClearanceViolation(
        waypoints, kConductors, {11, 12, 13, 14}, kPowerlineDirection, 2.0);
    ASSERT_TRUE(violation);
    EXPECT_EQ(violation->rfind("route segment 2 (waypoint 1 to 2) passes 1.1", 0), 0u) << *violation;
    EXPECT_NE(violation->find(" m from conductor id 14, clearance 2.000 m (tolerance 0.050 m)"), std::string::npos)
        << *violation;
    EXPECT_FALSE(FindCorridorRouteClearanceViolation(
        std::deque<point_t>(waypoints.begin(), waypoints.begin() + 2),
        kConductors, {11, 12, 13, 14}, kPowerlineDirection, 2.0));
}

TEST(CorridorInspectionRoute, AnAlignedRouteKeepsItsClearanceUnwidened) {
    const auto route = buildRoute(point(5.0, 4.0, 6.0));
    ASSERT_TRUE(route);
    EXPECT_FALSE(FindCorridorRouteClearanceViolation(
        route->waypoints, kConductors, {1, 2, 3, 4}, kPowerlineDirection, 1.5));
}

TEST(SensingPositionYaw, FieldFlightFacingAwayTurnsLessThan90Degrees) {
    // P2 2026-12-08: raw target yaw 2.895, current yaw -0.172, a 176 degree
    // turn. Folded, the turn is about 4 degrees.
    const auto yaw = ComputeSensingPositionYaw(kFieldCrossAxis, true, -0.172);

    ASSERT_TRUE(yaw);
    EXPECT_NEAR(yaw->raw_yaw, 2.895, 5e-3);
    EXPECT_NEAR(yaw->folded_yaw, wrapToPi(yaw->raw_yaw + M_PI), 1e-9);
    EXPECT_LT(headingDistance(yaw->folded_yaw, -0.172), 0.1);
}

TEST(SensingPositionYaw, FacingAwayFoldsToTheReverseHeadingFromBothEntrySides) {
    for (const bool positive_side_is_entry : {true, false}) {
        const auto raw = ComputeCableFacingYaw(kFieldCrossAxis, positive_side_is_entry);
        ASSERT_TRUE(raw);
        for (const double away_offset : {M_PI, M_PI - 1.0, M_PI + 1.0, M_PI_2 + 0.01, -M_PI_2 - 0.01}) {
            const double start_yaw = wrapToPi(*raw + away_offset);
            const auto yaw = ComputeSensingPositionYaw(
                kFieldCrossAxis, positive_side_is_entry, start_yaw);
            ASSERT_TRUE(yaw);
            EXPECT_NEAR(yaw->raw_yaw, *raw, 1e-12);
            EXPECT_NEAR(yaw->folded_yaw, wrapToPi(*raw + M_PI), 1e-9)
                << "entry_positive=" << positive_side_is_entry << " offset=" << away_offset;
            EXPECT_LE(headingDistance(yaw->folded_yaw, start_yaw), M_PI_2);
        }
    }
}

TEST(SensingPositionYaw, FacingTowardTheCableIsUnchangedFromBothEntrySides) {
    for (const bool positive_side_is_entry : {true, false}) {
        const auto raw = ComputeCableFacingYaw(kFieldCrossAxis, positive_side_is_entry);
        ASSERT_TRUE(raw);
        for (const double toward_offset : {0.0, 0.3, -0.3, 1.5, -1.5}) {
            const auto yaw = ComputeSensingPositionYaw(
                kFieldCrossAxis, positive_side_is_entry, wrapToPi(*raw + toward_offset));
            ASSERT_TRUE(yaw);
            EXPECT_NEAR(yaw->folded_yaw, *raw, 1e-12)
                << "entry_positive=" << positive_side_is_entry << " offset=" << toward_offset;
        }
    }
}

TEST(SensingPositionYaw, EveryStartHeadingTurnsAtMost90Degrees) {
    for (const bool positive_side_is_entry : {true, false}) {
        for (const vector_t & cross_axis : {
                kFieldCrossAxis, point(1.0, 0.0, 0.0), point(-1.0, 0.0, 0.0),
                point(0.0, 1.0, 0.0), point(-0.6, -0.8, 0.0)}) {
            const auto raw = ComputeCableFacingYaw(cross_axis, positive_side_is_entry);
            ASSERT_TRUE(raw);
            for (int i = -360; i <= 360; ++i) {
                expectFoldedYaw(*raw, i * M_PI / 360.0);
            }
        }
    }
}

TEST(SensingPositionYaw, TieAt90DegreesKeepsTheFacingHeadingDeterministically) {
    const auto raw = ComputeCableFacingYaw(kFieldCrossAxis, true);
    ASSERT_TRUE(raw);

    for (const double tie_offset : {M_PI_2, -M_PI_2}) {
        const double start_yaw = wrapToPi(*raw + tie_offset);
        const double first = FoldCableAxisYaw(*raw, start_yaw);
        EXPECT_NEAR(first, *raw, 1e-12);
        for (int tick = 0; tick < 100; ++tick) {
            EXPECT_EQ(FoldCableAxisYaw(*raw, start_yaw), first);
        }
        // Float noise at the tie still keeps the facing heading.
        EXPECT_NEAR(FoldCableAxisYaw(*raw, start_yaw + 1e-9), *raw, 1e-12);
        EXPECT_NEAR(FoldCableAxisYaw(*raw, start_yaw - 1e-9), *raw, 1e-12);
    }

    // Clearly past 90 degrees the reverse heading is nearer.
    EXPECT_NEAR(FoldCableAxisYaw(*raw, wrapToPi(*raw + M_PI_2 + 1e-3)), wrapToPi(*raw + M_PI), 1e-9);
    EXPECT_NEAR(FoldCableAxisYaw(*raw, wrapToPi(*raw - M_PI_2 - 1e-3)), wrapToPi(*raw + M_PI), 1e-9);
    EXPECT_NEAR(FoldCableAxisYaw(*raw, wrapToPi(*raw + M_PI_2 - 1e-3)), *raw, 1e-12);
    EXPECT_NEAR(FoldCableAxisYaw(*raw, wrapToPi(*raw - M_PI_2 + 1e-3)), *raw, 1e-12);
}

TEST(SensingPositionYaw, HandlesTheAngleWrapAtPi) {
    // Facing heading just below +pi, start just above -pi: 0.02 rad apart
    // across the wrap, so the facing heading is kept.
    EXPECT_NEAR(FoldCableAxisYaw(M_PI - 0.01, -M_PI + 0.01), M_PI - 0.01, 1e-12);
    EXPECT_NEAR(FoldCableAxisYaw(-M_PI + 0.01, M_PI - 0.01), -M_PI + 0.01, 1e-12);
    // Facing +pi from a start near 0: the reverse heading 0 is nearer.
    EXPECT_NEAR(FoldCableAxisYaw(M_PI, 0.05), 0.0, 1e-12);
    // Folding across the wrap lands in [-pi, pi].
    const double folded = FoldCableAxisYaw(0.1, M_PI - 0.05);
    EXPECT_NEAR(folded, 0.1 - M_PI, 1e-12);
    // Inputs outside [-pi, pi] are wrapped.
    EXPECT_NEAR(FoldCableAxisYaw(0.2 + 2.0 * M_PI, 0.0), 0.2, 1e-12);
    EXPECT_NEAR(FoldCableAxisYaw(0.2, 4.0 * M_PI + 0.1), 0.2, 1e-12);
}

TEST(SensingPositionYaw, GripperAlignmentFollowsFromEitherFoldedHeading) {
    // GetGripperAlignmentYaw turns the cable_gripper frame onto the cable axis
    // with WrapCableAxisYawError. From the sensing-position yaw it must reach
    // the cable axis with at most a 90 degree turn whichever of the two
    // headings the fold chose, for any gripper mounting yaw.
    for (const bool positive_side_is_entry : {true, false}) {
        const auto raw = ComputeCableFacingYaw(kFieldCrossAxis, positive_side_is_entry);
        ASSERT_TRUE(raw);
        // The conductor axis is perpendicular to the cross-corridor axis.
        const double cable_axis_yaw = std::atan2(kFieldCrossAxis[0], -kFieldCrossAxis[1]);
        for (const double start_offset : {0.0, M_PI}) {
            const double start_yaw = wrapToPi(*raw + start_offset);
            const double sensing_yaw = FoldCableAxisYaw(*raw, start_yaw);
            for (const double gripper_mount_yaw : {0.0, M_PI_2, -M_PI_2, 0.4}) {
                const double raw_error = cable_axis_yaw - (sensing_yaw + gripper_mount_yaw);
                const double error = WrapCableAxisYawError(raw_error);
                const double target_yaw = sensing_yaw + error;
                EXPECT_LE(std::abs(error), M_PI_2 + 1e-12);
                // The gripper lies along the cable axis (either direction).
                EXPECT_NEAR(std::sin(target_yaw + gripper_mount_yaw - cable_axis_yaw), 0.0, 1e-9)
                    << "entry_positive=" << positive_side_is_entry
                    << " start_offset=" << start_offset
                    << " mount=" << gripper_mount_yaw;
            }
        }
    }
}

TEST(SensingPositionYaw, CableAxisYawErrorIsFoldedToHalfPi) {
    EXPECT_NEAR(WrapCableAxisYawError(0.3), 0.3, 1e-12);
    EXPECT_NEAR(WrapCableAxisYawError(M_PI - 0.3), -0.3, 1e-12);
    EXPECT_NEAR(WrapCableAxisYawError(-M_PI + 0.3), 0.3, 1e-12);
    EXPECT_NEAR(WrapCableAxisYawError(3.0 * M_PI + 0.2), 0.2, 1e-9);
}

TEST(SensingPositionYaw, RejectsDegenerateCrossAxis) {
    EXPECT_FALSE(ComputeSensingPositionYaw(point(0.0, 0.0, 5.0), true, 0.0));
}
