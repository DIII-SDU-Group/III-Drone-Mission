#include <cmath>
#include <deque>
#include <initializer_list>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include <iii_drone_mission/behavior/action_nodes/follow_waypoint_path_maneuver_action_node.hpp>
#include <iii_drone_mission/behavior/action_nodes/partition_point_queue_action_node.hpp>
#include <iii_drone_mission/behavior/powerline_geometry.hpp>

namespace {
using iii_drone::behavior::PartitionWaypointQueue;
using iii_drone::behavior::ComputeOutsideBoundaryIndices;
using iii_drone::behavior::IsOutsideCorridorBeyondCompletionTolerance;
using iii_drone::behavior::FollowWaypointPathTransitionMode;
using iii_drone::types::point_t;
using BT::SharedQueue;

point_t Point(double x, double y, double z) {
    point_t point;
    point << x, y, z;
    return point;
}

point_t Point(float x) {
    point_t point;
    point << x, 0.0F, 0.0F;
    return point;
}

SharedQueue<point_t> Queue(std::initializer_list<float> xs) {
    auto queue = std::make_shared<std::deque<point_t>>();
    for (const auto x : xs) queue->push_back(Point(x));
    return queue;
}

std::vector<float> Values(const SharedQueue<point_t> & queue) {
    std::vector<float> values;
    for (const auto & point : *queue) values.push_back(point.x());
    return values;
}
}  // namespace

TEST(WaypointCorridorPartitionTest, NormalDepartureKeepsExplicitOutsideBoundaryAndEveryPointOnce) {
    const auto route = Queue({10.0F, 20.0F, 30.0F});  // top, outside clearance, under-cable target
    const auto parts = PartitionWaypointQueue(route, 1);
    ASSERT_TRUE(parts);
    ASSERT_TRUE(parts->boundary);
    EXPECT_FLOAT_EQ(parts->boundary->x(), 20.0F);
    EXPECT_EQ(Values(parts->before), (std::vector<float>{10.0F}));
    EXPECT_EQ(Values(parts->through), (std::vector<float>{10.0F, 20.0F}));
    EXPECT_EQ(Values(parts->after), (std::vector<float>{30.0F}));

    auto reconstructed = Values(parts->before);
    reconstructed.push_back(parts->boundary->x());
    const auto after = Values(parts->after);
    reconstructed.insert(reconstructed.end(), after.begin(), after.end());
    EXPECT_EQ(reconstructed, Values(route));
}

TEST(WaypointCorridorPartitionTest, DirectInsideRouteHasNoBoundaryAndRetainsEveryFlyToWaypoint) {
    const auto route = Queue({1.0F, 2.0F});
    const auto parts = PartitionWaypointQueue(route, -1);
    ASSERT_TRUE(parts);
    EXPECT_FALSE(parts->boundary);
    EXPECT_TRUE(parts->before->empty());
    EXPECT_TRUE(parts->through->empty());
    EXPECT_EQ(Values(parts->after), (std::vector<float>{1.0F, 2.0F}));
}

TEST(WaypointCorridorPartitionTest, ReturnBoundarySeparatesInsideStopFromContinuousOutsideSuffix) {
    const auto route = Queue({40.0F, 30.0F, 20.0F, 10.0F});  // target, outside, top, saved start
    const auto parts = PartitionWaypointQueue(route, 1);
    ASSERT_TRUE(parts);
    ASSERT_TRUE(parts->boundary);
    EXPECT_EQ(Values(parts->before), (std::vector<float>{40.0F}));
    EXPECT_FLOAT_EQ(parts->boundary->x(), 30.0F);
    EXPECT_EQ(Values(parts->after), (std::vector<float>{20.0F, 10.0F}));
}

TEST(WaypointCorridorPartitionTest, RejectsBoundaryOutsideQueue) {
    EXPECT_FALSE(PartitionWaypointQueue(Queue({1.0F}), 1));
}

TEST(WaypointCorridorPartitionTest, InsideClearanceCandidateFallsBackToIndividualRoutes) {
    point_t middle = Point(0.0F);
    point_t positive_outer = Point(5.0F);
    point_t negative_outer = Point(-5.0F);
    iii_drone::types::vector_t lateral_axis;
    lateral_axis << 1.0F, 0.0F, 0.0F;
    const auto classification = iii_drone::behavior::powerline_geometry::ClassifyCorridor(
        Point(2.0F), middle, lateral_axis, positive_outer, negative_outer, 3.0
    );
    ASSERT_TRUE(classification.inside_corridor);
    const bool outside_beyond_tolerance = IsOutsideCorridorBeyondCompletionTolerance(
        classification.lateral_distance_to_middle, 3.0, 0.1
    );
    EXPECT_FALSE(outside_beyond_tolerance);
    const auto indices = ComputeOutsideBoundaryIndices(3, 1, outside_beyond_tolerance);
    EXPECT_EQ(indices.departure, -1);
    EXPECT_EQ(indices.return_route, -1);
}

TEST(WaypointCorridorPartitionTest, OutsideCandidateHasNonemptyRouteSuffixes) {
    point_t middle = Point(0.0F);
    point_t positive_outer = Point(5.0F);
    point_t negative_outer = Point(-5.0F);
    iii_drone::types::vector_t lateral_axis;
    lateral_axis << 1.0F, 0.0F, 0.0F;
    const auto classification = iii_drone::behavior::powerline_geometry::ClassifyCorridor(
        Point(4.0F), middle, lateral_axis, positive_outer, negative_outer, 3.0
    );
    ASSERT_FALSE(classification.inside_corridor);
    const bool outside_beyond_tolerance = IsOutsideCorridorBeyondCompletionTolerance(
        classification.lateral_distance_to_middle, 3.0, 0.1
    );
    EXPECT_TRUE(outside_beyond_tolerance);
    const auto indices = ComputeOutsideBoundaryIndices(3, 1, outside_beyond_tolerance);
    EXPECT_EQ(indices.departure, 0);
    EXPECT_EQ(indices.return_route, 1);
    const auto return_suffix_size = 3U - 1U - static_cast<std::size_t>(indices.return_route);
    EXPECT_GT(return_suffix_size, 0U);
}

TEST(WaypointCorridorPartitionTest, CorridorEdgeWithinArrivalToleranceIsNotAcceptedAsBoundary) {
    point_t middle = Point(0.0F);
    point_t positive_outer = Point(5.0F);
    point_t negative_outer = Point(-5.0F);
    iii_drone::types::vector_t lateral_axis;
    lateral_axis << 1.0F, 0.0F, 0.0F;
    const auto classification = iii_drone::behavior::powerline_geometry::ClassifyCorridor(
        Point(3.05F), middle, lateral_axis, positive_outer, negative_outer, 3.0
    );
    ASSERT_FALSE(classification.inside_corridor);
    const bool outside_beyond_tolerance = IsOutsideCorridorBeyondCompletionTolerance(
        classification.lateral_distance_to_middle, 3.0, 0.1
    );
    EXPECT_FALSE(outside_beyond_tolerance);
    const auto indices = ComputeOutsideBoundaryIndices(3, 1, outside_beyond_tolerance);
    EXPECT_EQ(indices.departure, -1);
    EXPECT_EQ(indices.return_route, -1);
}

TEST(PowerlineReturnRoute, SameSideExteriorUsesClearanceRouteAndExactReverseForBothSides) {
    using namespace iii_drone::behavior::powerline_geometry;
    point_t middle = Point(4.0, -3.0, 0.0);
    iii_drone::types::vector_t cross;
    cross << 0.0, 1.0, 0.0;

    for (const bool positive_entry : {false, true}) {
        const double side = positive_entry ? 1.0 : -1.0;
        const point_t positive_outer = Point(4.0, -1.0, 8.0);
        const point_t negative_outer = Point(4.0, -5.0, 8.0);
        const point_t start = Point(4.0, -3.0 + side * 2.75, 7.4);
        const point_t entry_under = Point(4.0, -3.0 + side * 2.0, 2.0);
        const auto route = BuildInsideCorridorReturnRoute(
            start, middle, entry_under, positive_outer, negative_outer, cross,
            positive_entry, 3.0, 0.1, 1.2
        );

        ASSERT_EQ(route.kind, InsideCorridorRouteKind::same_side_exterior_clearance);
        ASSERT_EQ(route.waypoints.size(), 4U);
        ASSERT_EQ(route.outside_boundary_index, 2);
        EXPECT_NEAR(route.waypoints[1].x(), start.x(), 1e-9);
        EXPECT_NEAR(route.waypoints[2].x(), start.x(), 1e-9);
        EXPECT_NEAR(route.waypoints[1].z(), start.z(), 1e-9);
        EXPECT_NEAR(route.waypoints[2].z(), entry_under.z(), 1e-9);
        EXPECT_NEAR(route.waypoints[3].y(), entry_under.y(), 1e-9);

        const double outside_signed_distance = side * (route.waypoints[1].y() - middle.y());
        EXPECT_GE(outside_signed_distance, 3.21);
        EXPECT_GT(outside_signed_distance, 3.2);
        EXPECT_GE(outside_signed_distance, 2.0 + 1.2);
        EXPECT_GE(outside_signed_distance, side * (start.y() - middle.y()));
        EXPECT_GT(std::abs(route.waypoints[1].y() - middle.y()), 2.0);
        EXPECT_GT(std::abs(route.waypoints[2].y() - middle.y()), 2.0);

        const auto classification = ClassifyCorridor(
            route.waypoints[route.outside_boundary_index], middle, cross,
            positive_outer, negative_outer, 3.0
        );
        const auto indices = ComputeOutsideBoundaryIndices(
            route.waypoints.size(), route.outside_boundary_index,
            IsOutsideCorridorBeyondCompletionTolerance(
                classification.lateral_distance_to_middle, 3.0, 0.1
            )
        );
        EXPECT_EQ(indices.departure, 1);
        EXPECT_EQ(indices.return_route, 1);
        EXPECT_LT(indices.departure, static_cast<int>(route.waypoints.size()) - 1);
        EXPECT_LT(indices.return_route, static_cast<int>(route.waypoints.size()) - 1);

        ASSERT_EQ(route.return_waypoints.size(), route.waypoints.size());
        for (std::size_t i = 0; i < route.return_waypoints.size(); ++i) {
            EXPECT_TRUE(route.return_waypoints[i].isApprox(
                route.waypoints[route.waypoints.size() - i - 1]
            ));
        }
    }
}

TEST(PowerlineReturnRoute, RotatedCorridorPreservesStartStationAndKeepsVerticalChangeOutside) {
    using namespace iii_drone::behavior::powerline_geometry;
    iii_drone::types::vector_t cross;
    cross << 0.6, 0.8, 0.0;
    iii_drone::types::vector_t span;
    span << -0.8, 0.6, 0.0;
    const point_t middle = Point(2.0, -1.0, 0.0);
    const double station = 6.5;
    // An explicit return type: an Eigen expression returned by value would
    // keep a reference to the temporary vector_t below (undefined at -O2).
    const auto at = [&](double lateral, double z) -> point_t {
        return middle + station * span + lateral * cross + iii_drone::types::vector_t(0.0, 0.0, z);
    };
    const point_t start = at(-2.7, 7.0);
    const point_t entry_under = at(-2.0, 2.0);
    const point_t positive_outer = at(2.0, 8.0);
    const point_t negative_outer = at(-2.0, 8.0);
    const auto route = BuildInsideCorridorReturnRoute(
        start, middle, entry_under, positive_outer, negative_outer, cross,
        false, 3.0, 0.1, 1.2
    );

    ASSERT_EQ(route.kind, InsideCorridorRouteKind::same_side_exterior_clearance);
    ASSERT_EQ(route.waypoints.size(), 4U);
    for (std::size_t i = 1; i + 1 < route.waypoints.size(); ++i) {
        EXPECT_NEAR(route.waypoints[i].dot(span), start.dot(span), 1e-8);
    }
    EXPECT_NEAR(route.waypoints[2].dot(span), start.dot(span), 1e-8);
    EXPECT_NEAR(route.waypoints[1].z(), route.waypoints[0].z(), 1e-9);
    EXPECT_NEAR(route.waypoints[2].z(), route.waypoints[3].z(), 1e-9);
    EXPECT_LT(route.waypoints[2].dot(cross) - middle.dot(cross), -2.0);
}

TEST(PowerlineReturnRoute, RecordedLeaveClimbsOutsideTheLowerConductor) {
    using namespace iii_drone::behavior::powerline_geometry;
    const point_t start = Point(1.753, -8.643, 7.433);
    const point_t middle = Point(-0.917, -7.971, 2.185);
    const point_t entry_under = Point(-0.130, -8.169, 2.185);
    iii_drone::types::vector_t cross = middle - entry_under;
    cross.normalize();
    const point_t negative_outer = Point(entry_under.x(), entry_under.y(), 4.185);
    const point_t positive_outer = middle + 2.339 * cross;
    const auto route = BuildInsideCorridorReturnRoute(
        start, middle, entry_under, positive_outer, negative_outer, cross,
        false, 3.0, 0.1, 2.0
    );
    ASSERT_EQ(route.kind, InsideCorridorRouteKind::same_side_exterior_clearance);
    ASSERT_EQ(route.return_waypoints.size(), 4U);
    EXPECT_TRUE(route.return_waypoints.front().isApprox(entry_under));
    EXPECT_TRUE(route.return_waypoints.back().isApprox(start));
    // Every segment that changes height must stay laterally outside, including
    // arrival tolerance. The old middle-under to initial-position diagonal
    // crossed the lower conductor at roughly gripper height.
    for (std::size_t i = 1; i < route.return_waypoints.size(); ++i) {
        const auto & from = route.return_waypoints[i - 1];
        const auto & to = route.return_waypoints[i];
        if (std::abs(from.z() - to.z()) > 0.01) {
            EXPECT_LT((from - middle).dot(cross), -3.1);
            EXPECT_LT((to - middle).dot(cross), -3.1);
        }
    }
}

TEST(PowerlineReturnRoute, OppositeExteriorSelectsTopRouteAndInteriorKeepsDirectRoute) {
    using namespace iii_drone::behavior::powerline_geometry;
    const point_t middle = Point(0.0, 0.0, 0.0);
    const point_t positive_outer = Point(0.0, 2.0, 8.0);
    const point_t negative_outer = Point(0.0, -2.0, 8.0);
    iii_drone::types::vector_t cross;
    cross << 0.0, 1.0, 0.0;
    const point_t entry_under = Point(0.0, 2.0, 2.0);

    const auto opposite = BuildInsideCorridorReturnRoute(
        Point(0.0, -2.7, 7.0), middle, entry_under,
        positive_outer, negative_outer, cross, true, 3.0, 0.1, 1.2
    );
    EXPECT_EQ(opposite.kind, InsideCorridorRouteKind::top_clearance);
    EXPECT_TRUE(opposite.waypoints.empty());

    const auto interior = BuildInsideCorridorReturnRoute(
        Point(0.0, 0.5, 7.0), middle, entry_under,
        positive_outer, negative_outer, cross, true, 3.0, 0.1, 1.2
    );
    ASSERT_EQ(interior.kind, InsideCorridorRouteKind::direct);
    ASSERT_EQ(interior.waypoints.size(), 3U);
    ASSERT_EQ(interior.return_waypoints.size(), 3U);
    EXPECT_EQ(interior.outside_boundary_index, -1);
    EXPECT_TRUE(interior.waypoints[0].isApprox(Point(0.0, 0.5, 7.0)));
    EXPECT_TRUE(interior.waypoints[1].isApprox(Point(0.0, 0.0, 2.0)));
    EXPECT_TRUE(interior.waypoints[2].isApprox(entry_under));
}

TEST(WaypointCorridorPartitionTest, NonRepeatingPathStopsAtBoundaryAndSavedReturnEnd) {
    using iii_drone_interfaces::msg::Waypoint;
    EXPECT_EQ(FollowWaypointPathTransitionMode(0, 2, false, 0), Waypoint::TRANSITION_BLEND);
    EXPECT_EQ(FollowWaypointPathTransitionMode(1, 2, false, 0), Waypoint::TRANSITION_STOP);
}

TEST(WaypointCorridorPartitionTest, RequestedStopsOverrideTheBlendOnly) {
    using iii_drone_interfaces::msg::Waypoint;
    const std::vector<int> stops{1};
    EXPECT_EQ(FollowWaypointPathTransitionMode(0, 3, false, 0, stops), Waypoint::TRANSITION_BLEND);
    EXPECT_EQ(FollowWaypointPathTransitionMode(1, 3, false, 0, stops), Waypoint::TRANSITION_STOP);
    EXPECT_EQ(FollowWaypointPathTransitionMode(2, 3, false, 0, stops), Waypoint::TRANSITION_STOP);
    EXPECT_EQ(FollowWaypointPathTransitionMode(1, 3, false, 0, {}), Waypoint::TRANSITION_BLEND);
}

TEST(WaypointCorridorPartitionTest, RepeatingPathStillBlendsExceptAtConfiguredLoopEntry) {
    using iii_drone_interfaces::msg::Waypoint;
    EXPECT_EQ(FollowWaypointPathTransitionMode(0, 3, true, 0), Waypoint::TRANSITION_BLEND);
    EXPECT_EQ(FollowWaypointPathTransitionMode(1, 3, true, 2), Waypoint::TRANSITION_STOP);
}

TEST(WaypointCorridorPartitionTest, RuntimeFactoryLoadsAndTicksRegisteredQueueNodes) {
    BT::BehaviorTreeFactory factory;
    iii_drone::behavior::RegisterWaypointQueueNodes(factory);

    auto blackboard = BT::Blackboard::create();
    blackboard->set("queue", Queue({1.0F, 2.0F, 3.0F}));
    const auto xml = R"(
        <root BTCPP_format="4" main_tree_to_execute="Main">
            <BehaviorTree ID="Main">
                <Sequence>
                    <Action ID="PartitionPointQueue" queue="{queue}" boundary_index="1"
                        before="{before}" through="{through}" after="{after}"
                        boundary="{boundary}" has_boundary="{has_boundary}"/>
                    <Condition ID="QueueHasPoints" queue="{through}"/>
                </Sequence>
            </BehaviorTree>
        </root>
    )";

    auto tree = factory.createTreeFromText(xml, blackboard);
    EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::SUCCESS);
    EXPECT_EQ(Values(blackboard->get<SharedQueue<point_t>>("through")),
        (std::vector<float>{1.0F, 2.0F}));
    EXPECT_EQ(Values(blackboard->get<SharedQueue<point_t>>("after")),
        (std::vector<float>{3.0F}));
}

TEST(WaypointCorridorPartitionTest, ClearancePointExceedsCorridorAndArrivalToleranceOnEitherSide) {
    namespace geom = iii_drone::behavior::powerline_geometry;
    // A16 had outer conductor + 2 m clearance at 2.812 m, still inside
    // the 3.1 m corridor. Rotate and translate the fixture to cover world axes.
    const point_t middle = Point(20.0, -5.0, 8.0);
    const point_t cross = Point(0.6, 0.8, 0.0);
    const point_t along = Point(-0.8, 0.6, 0.0);
    for (const bool positive : {false, true}) {
        const float sign = positive ? 1.0F : -1.0F;
        const point_t outer = middle + sign * 0.812F * cross + 15.0F * along;
        auto boundary = geom::OutsideCorridorClearancePoint(
            outer, middle, cross, positive, 3.1, 0.1, 2.0);
        ASSERT_TRUE(boundary);
        const double lateral = (*boundary - middle).dot(cross);
        EXPECT_NEAR(sign * lateral, 3.31, 1e-5);
        EXPECT_NEAR((*boundary - outer).dot(along), 0.0, 1e-5);
        EXPECT_FLOAT_EQ(boundary->z(), outer.z());
        EXPECT_TRUE(IsOutsideCorridorBeyondCompletionTolerance(std::abs(lateral), 3.1, 0.1));
        const auto indices = ComputeOutsideBoundaryIndices(4, 2, true);
        EXPECT_EQ(indices.departure, 1);
        EXPECT_EQ(indices.return_route, 1);
    }
}

TEST(WaypointCorridorPartitionTest, ClearancePointRetainsLargerConductorClearance) {
    namespace geom = iii_drone::behavior::powerline_geometry;
    const auto boundary = geom::OutsideCorridorClearancePoint(
        Point(5.0, 17.0, 9.0), Point(0.0, 0.0, 0.0), Point(1.0, 0.0, 0.0),
        true, 3.1, 0.1, 2.0);
    ASSERT_TRUE(boundary);
    EXPECT_TRUE(boundary->isApprox(Point(7.0, 17.0, 9.0)));
}

namespace {
namespace pl_geom = iii_drone::behavior::powerline_geometry;

// Corridor along x; the middle conductor at y = 0, z = 10; corridor band
// |y| < 3.0 m; the target (higher) outer conductor at y = 1.5 m, z = 10.
const point_t kMiddle = Point(0.0, 0.0, 10.0);
const iii_drone::types::vector_t kCross = Point(0.0, 1.0, 0.0);
constexpr double kThreshold = 3.0;
constexpr double kOverCorridorZ = 10.0 + 0.5 * 3.0;
}  // namespace

TEST(CorridorBlendValidation, BoundaryBlendInsideHorizontalClearanceStaysOutsideCorridor) {
    // Real geometry: boundary 3.0 m outside the outer conductor (y = 4.5),
    // 2 m below it; blend radius 1.0 m. The curve leaves the boundary corner
    // at most 1 m inward (y >= 3.5): outside the 3.0 m band.
    const point_t start = Point(-6.0, 8.0, 12.0);
    const point_t boundary = Point(0.0, 4.5, 8.0);
    const point_t sensing = Point(0.0, 1.5, 8.0);
    const auto corner = pl_geom::ComputeBlendedCorner(start, boundary, sensing, 1.0);
    ASSERT_TRUE(corner);
    EXPECT_NEAR((corner->exit - boundary).norm(), 1.0, 1e-9);
    EXPECT_TRUE(pl_geom::BlendedCornerIsCorridorSafe(
        *corner, kMiddle, kCross, kThreshold, kOverCorridorZ));
    const auto stops = pl_geom::CorridorStopIndices(
        start, {boundary, sensing}, 1.0, kMiddle, kCross, kThreshold, kOverCorridorZ);
    EXPECT_TRUE(stops.empty());  // One blended path: no boundary stop.
}

TEST(CorridorBlendValidation, BlendThatWouldCutIntoCorridorIsRejectedIntoAStop) {
    // Boundary only 0.41 m outside the band (the minimum the provider allows)
    // and a 1.0 m blend radius: the curve would enter the band near the
    // conductors' altitude, so that corner stops instead.
    const point_t start = Point(-6.0, 8.0, 12.0);
    const point_t boundary = Point(0.0, 3.41, 8.0);
    const point_t sensing = Point(0.0, 1.5, 8.0);
    const auto corner = pl_geom::ComputeBlendedCorner(start, boundary, sensing, 1.0);
    ASSERT_TRUE(corner);
    EXPECT_LT(corner->exit.y(), kThreshold);
    EXPECT_FALSE(pl_geom::BlendedCornerIsCorridorSafe(
        *corner, kMiddle, kCross, kThreshold, kOverCorridorZ));
    EXPECT_EQ(pl_geom::CorridorStopIndices(
        start, {boundary, sensing}, 1.0, kMiddle, kCross, kThreshold, kOverCorridorZ),
        std::vector<int>({0}));
    // A smaller radius keeps the same corner outside: it blends again.
    EXPECT_TRUE(pl_geom::CorridorStopIndices(
        start, {boundary, sensing}, 0.4, kMiddle, kCross, kThreshold, kOverCorridorZ).empty());
}

TEST(CorridorBlendValidation, TopRouteCornersBlendAboveAndCornersInsideTheCorridorStop) {
    // Opposite-side start: over the top (z = 13) and down outside, then in.
    const point_t start = Point(0.0, -8.0, 11.0);
    const point_t negative_top = Point(0.0, -4.5, 13.0);
    const point_t positive_top = Point(0.0, 4.5, 13.0);
    const point_t boundary = Point(0.0, 4.5, 8.0);
    const point_t sensing = Point(0.0, 1.5, 8.0);
    EXPECT_TRUE(pl_geom::CorridorStopIndices(
        start, {negative_top, positive_top, boundary, sensing}, 1.0,
        kMiddle, kCross, kThreshold, kOverCorridorZ).empty());

    // A corner inside the band below the conductors (the inside-corridor
    // direct route) stops, as its individual FlyToPosition did.
    const point_t inside_start = Point(0.0, -1.0, 9.0);
    const point_t middle_under = Point(0.0, 0.0, 8.0);
    EXPECT_EQ(pl_geom::CorridorStopIndices(
        inside_start, {middle_under, sensing}, 1.0,
        kMiddle, kCross, kThreshold, kOverCorridorZ), std::vector<int>({0}));

    // Return route: unknown start, so its first corner (below the conductor)
    // always stops; the boundary corner blends outward.
    EXPECT_EQ(pl_geom::CorridorStopIndices(
        std::nullopt, {sensing, boundary, Point(-6.0, 8.0, 12.0)}, 1.0,
        kMiddle, kCross, kThreshold, kOverCorridorZ), std::vector<int>({0}));
}

namespace {
// N82: the SIM line's four stored conductors in two recorded flights. The
// lateral gaps (1.60 m and 1.54-1.59 m) nearly tie: the widest-gap split
// that used to centre the band fell on either gap (2/2 or 1/3), and the band
// moved by about 1.6 m. N85: the band is centred on the middle of the
// conductors' spread; both sets give the same frame.
struct RecordedApproach {
    std::vector<point_t> conductors;
    iii_drone::types::vector_t cross;
    iii_drone::types::vector_t direction;
    point_t start;
    double top_crossing_z;
    const char * split;
};

std::vector<RecordedApproach> RecordedApproaches() {
    iii_drone::types::vector_t pylon_cross;  // pylon span axis [0.243, 0.970]
    pylon_cross << 0.970, -0.243, 0.0;
    iii_drone::types::vector_t pylon_direction;
    pylon_direction << 0.243, 0.970, 0.0;
    iii_drone::types::vector_t mapper_cross;  // local mapper direction [0.227, 0.974]
    mapper_cross << 0.974, -0.227, 0.0;
    iii_drone::types::vector_t mapper_direction;
    mapper_direction << 0.227, 0.974, 0.0;
    return {
        // 2026-12-12_13-20-14Z: split 2/2, no stop.
        {{Point(-0.049241, -1.586654, 9.122048), Point(-1.615360, -1.221769, 6.122409),
          Point(1.454381, -1.937024, 4.217971), Point(-1.610816, -1.222848, 2.356386)},
         pylon_cross, pylon_direction, Point(5.149679, -4.623526, 1.728430), 12.517, "2/2"},
        // 2026-12-11_11-06-59Z: split 1/3, the boundary corner stopped.
        {{Point(-0.062677, -1.600421, 9.199030), Point(-1.608278, -1.229495, 6.185688),
          Point(1.479156, -1.970147, 4.318759), Point(-1.567901, -1.239048, 2.411779)},
         mapper_cross, mapper_direction, Point(4.983212, -4.455063, 1.818986), 12.699, "1/3"},
    };
}

// The approach PowerlineWaypointProvider plans from the recorded start with
// the SIM parameter set (band 3.0 m, arrival tolerance 0.1 m, horizontal
// clearance 2.0 m, under-cable clearance 2.0 m, top clearance 2.0 m).
std::optional<pl_geom::ApproachPlan> RecordedPlan(
    const RecordedApproach & approach, double blend_radius_m
) {
    pl_geom::ApproachPlanInputs inputs;
    inputs.conductors = approach.conductors;
    inputs.cross_corridor_no_z = approach.cross;
    inputs.direction_no_z = approach.direction;
    inputs.start = approach.start;
    inputs.top_crossing_z = approach.top_crossing_z;
    inputs.highest_z = approach.conductors[0].z();
    inputs.top_clearance_m = 2.0;
    inputs.inside_corridor_threshold_m = 3.0;
    inputs.completion_tolerance_m = 0.1;
    inputs.horizontal_clearance_m = 2.0;
    inputs.blend_radius_m = blend_radius_m;
    inputs.under_cable_clearance_m = 2.0;
    return pl_geom::PlanPowerlineApproach(inputs);
}
}  // namespace

TEST(CorridorBlendValidation, RecordedNearTieSetsPlanOneFrameAndBlendTheBoundaryCorner) {
    std::vector<pl_geom::ApproachPlan> plans;
    for (const auto & approach : RecordedApproaches()) {
        SCOPED_TRACE(approach.split);
        const auto plan = RecordedPlan(approach, 1.0);
        ASSERT_TRUE(plan);
        // The widest two gaps nearly tie (within 0.07 m).
        ASSERT_GE(plan->frame.runner_up_gap, 0.0);
        EXPECT_LT(plan->frame.widest_gap - plan->frame.runner_up_gap, 0.07);
        EXPECT_TRUE(plan->frame.passage_by_entry_side);
        // The entry side is clear (4.2 m against 2.4 m): the conductor
        // alone on the positive side, approached from outside it.
        EXPECT_TRUE(plan->frame.positive_is_entry);
        EXPECT_FALSE(plan->frame.entry_by_start_side);
        EXPECT_TRUE(plan->target.isApprox(approach.conductors[2]));
        EXPECT_EQ(plan->kind, pl_geom::ApproachRouteKind::entry_side_exterior);
        ASSERT_TRUE(plan->boundary);
        // One blended departure path: the boundary corner blends.
        EXPECT_TRUE(plan->depart_stop_indices.empty());
        plans.push_back(*plan);
    }
    ASSERT_EQ(plans.size(), 2U);
    // The same frame from both overviews: the band centre lies 1.58 m inward
    // of the entry conductor in both (it was 2.34 m or 0.77 m), and the
    // boundary waypoint 2.4 m outside it in both (2.0 m or 3.2 m before).
    for (const auto & plan : plans) {
        EXPECT_NEAR(plan.frame.positive.outer_lateral, 1.58, 0.05);
        EXPECT_NEAR(plan.boundary_lateral - plan.frame.positive.outer_lateral, 2.43, 0.05);
        // The passage: halfway between the top and the entry conductor.
        EXPECT_NEAR(plan.frame.passage_lateral, 0.80, 0.05);
    }
    EXPECT_NEAR(plans[0].boundary_lateral, plans[1].boundary_lateral, 0.05);
}

TEST(CorridorBlendValidation, RecordedSetsWithoutTheBlendMarginStillAgree) {
    // Without N82's blend-radius margin the recorded 1/3 split stopped at the
    // boundary corner; with the stable frame neither set does, and the two
    // agree, so the margin is no longer what separates them.
    const auto approaches = RecordedApproaches();
    const auto first = RecordedPlan(approaches[0], 0.0);
    const auto second = RecordedPlan(approaches[1], 0.0);
    ASSERT_TRUE(first);
    ASSERT_TRUE(second);
    EXPECT_EQ(first->depart_stop_indices, second->depart_stop_indices);
    EXPECT_NEAR(first->boundary_lateral, second->boundary_lateral, 0.05);
}

TEST(CorridorBlendValidation, ClearancePointKeepsTheBlendRadiusOutsideTheBand) {
    namespace geom = iii_drone::behavior::powerline_geometry;
    EXPECT_NEAR(geom::MinimumOutsideCorridorProjection(3.0, 0.1, 0.0), 3.21, 1e-12);
    EXPECT_NEAR(geom::MinimumOutsideCorridorProjection(3.0, 0.1, 1.0), 4.01, 1e-12);
    EXPECT_NEAR(geom::MinimumOutsideCorridorProjection(3.0, 0.1, 0.15), 3.21, 1e-12);
    // An outer conductor near the middle point: the band margin decides.
    const auto near = geom::OutsideCorridorClearancePoint(
        Point(0.0, 0.8, 8.0), kMiddle, kCross, true, kThreshold, 0.1, 2.0, 1.0);
    ASSERT_TRUE(near);
    EXPECT_NEAR(near->y(), 4.01, 1e-5);
    // A farther conductor: its horizontal clearance decides, as before.
    const auto far = geom::OutsideCorridorClearancePoint(
        Point(0.0, 2.5, 8.0), kMiddle, kCross, true, kThreshold, 0.1, 2.0, 1.0);
    ASSERT_TRUE(far);
    EXPECT_NEAR(far->y(), 4.5, 1e-5);
    EXPECT_FALSE(geom::OutsideCorridorClearancePoint(
        Point(0.0, 0.8, 8.0), kMiddle, kCross, true, kThreshold, 0.1, 2.0, -1.0));
    // The boundary corner then blends into the corridor without a stop.
    EXPECT_TRUE(geom::CorridorStopIndices(
        Point(-6.0, 8.0, 12.0), {*near, Point(0.0, 0.8, 6.0)}, 1.0,
        kMiddle, kCross, kThreshold, kOverCorridorZ).empty());
}

TEST(CorridorBlendValidation, SameSideExteriorRouteBlendsItsBoundaryCorner) {
    namespace geom = iii_drone::behavior::powerline_geometry;
    // Outer conductors 0.8 m either side of the middle point: the clearance
    // margin (not the 2 m horizontal clearance) places the boundary.
    const point_t positive_outer = Point(0.0, 0.8, 10.0);
    const point_t negative_outer = Point(0.0, -0.8, 10.0);
    const point_t start = Point(0.0, 3.5, 9.0);
    const point_t entry_under = Point(0.0, 0.8, 8.0);
    const auto route = geom::BuildInsideCorridorReturnRoute(
        start, kMiddle, entry_under, positive_outer, negative_outer, kCross, true,
        kThreshold, 0.1, 2.0, 1.0);
    ASSERT_EQ(route.kind, geom::InsideCorridorRouteKind::same_side_exterior_clearance);
    ASSERT_EQ(route.waypoints.size(), 4U);
    EXPECT_NEAR(route.waypoints[2].y(), 4.01, 1e-5);
    const std::vector<point_t> path(route.waypoints.begin() + 1, route.waypoints.end());
    EXPECT_TRUE(geom::CorridorStopIndices(
        start, path, 1.0, kMiddle, kCross, kThreshold, kOverCorridorZ).empty());
}

TEST(CorridorBlendValidation, StopDescriptionNamesTheBlendTriangle) {
    namespace geom = iii_drone::behavior::powerline_geometry;
    const point_t start = Point(-6.0, 8.0, 12.0);
    const point_t boundary = Point(0.0, 3.41, 8.0);
    const point_t sensing = Point(0.0, 1.5, 8.0);
    const std::string text = geom::DescribeCornerStop(
        start, {boundary, sensing}, 0, 1.0, kMiddle, kCross, kThreshold, kOverCorridorZ);
    EXPECT_NE(text.find("entry/corner/exit lateral"), std::string::npos) << text;
    // exit: 0.45 of the 1.91 m outgoing leg (0.86 m) inward of the corner
    EXPECT_NE(text.find("/3.410/2.55"), std::string::npos) << text;
    EXPECT_NE(text.find("band +-3.000 m"), std::string::npos) << text;
    EXPECT_EQ(geom::DescribeCornerStop(
        std::nullopt, {sensing, boundary, start}, 0, 1.0, kMiddle, kCross, kThreshold, kOverCorridorZ),
        "no incoming leg (the route starts where the vehicle is)");
    EXPECT_EQ(geom::DescribeCornerStop(
        start, {boundary, boundary, sensing}, 0, 1.0, kMiddle, kCross, kThreshold, kOverCorridorZ),
        "a zero-length leg");
}
