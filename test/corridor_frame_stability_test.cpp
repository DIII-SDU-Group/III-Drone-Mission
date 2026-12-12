// N85: the corridor frame is stable against overview noise.
//
// Every decision of PowerlineWaypointProvider's approach (the band centre,
// the entry side, the target conductor, the route class, the boundary
// waypoint) and the corridor inspection's sides must not change when each
// stored conductor moves by up to 10 cm: the stored overview differs per
// session. Geometries: the HCA field line of 2026-12-08 (real parameter
// set), the SIM line's two recorded overviews (SIM parameter set), and
// representative 3- and 4-conductor horizontal and vertical arrangements with
// near-equal and clearly unequal gaps (real parameter set).

#include <gtest/gtest.h>

#include <iii_drone_mission/behavior/action_nodes/phase_waypoint_provider_action_node.hpp>
#include <iii_drone_mission/behavior/powerline_geometry.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <optional>
#include <random>
#include <string>
#include <vector>

namespace geom = iii_drone::behavior::powerline_geometry;
using iii_drone::types::point_t;
using iii_drone::types::vector_t;

namespace {

point_t P(double x, double y, double z) {
    point_t point;
    point << static_cast<float>(x), static_cast<float>(y), static_cast<float>(z);
    return point;
}

struct Parameters {
    const char * name;
    double threshold;
    double tolerance;
    double horizontal_clearance;
    double blend_radius;
    double under_cable_clearance;
    double top_clearance;
};

// The tracked defaults (Configuration config/parameter_sets/*/tracked/default.yaml).
constexpr Parameters kReal{"real", 3.0, 0.2, 3.0, 1.0, 2.0, 3.5};
constexpr Parameters kSim{"sim", 3.0, 0.1, 2.0, 1.0, 2.0, 2.0};

struct Geometry {
    std::string name;
    std::vector<point_t> conductors;
    vector_t cross;
    vector_t direction;
    Parameters parameters;
    std::optional<point_t> pylon_a;
    std::optional<point_t> pylon_b;
};

// Synthetic lines: the corridor runs along x, laterals along y; pylons 17 m
// either side of the stored station.
Geometry Synthetic(const std::string & name, const std::vector<std::pair<double, double>> & lateral_z) {
    Geometry geometry{name, {}, P(0, 1, 0), P(1, 0, 0), kReal, P(-17, 0, 0), P(17, 0, 0)};
    for (const auto & [lateral, z] : lateral_z) geometry.conductors.push_back(P(0, lateral, z));
    return geometry;
}

// The HCA line of the 2026-12-08 field flights (flight-data/real/overviews,
// powerline 2026-12-08_14-12-14Z, pylons 2026-12-08_14-15-32Z), east/north/up
// from the projection-plane point; the corridor axis is the pylon span.
Geometry FieldLine() {
    Geometry geometry{"field 2026-12-08 HCA", {
            P(-0.321, -1.297, 21.508),   // 194
            P(0.528, 2.136, 19.825),     // 227
            P(-0.267, -1.079, 17.651),   // 232
            P(-0.029, -0.119, 24.628),   // 236
        },
        P(-0.24449, -0.96965, 0.0), P(-0.96965, 0.24449, 0.0), kReal,
        P(10.833, -1.972, 27.821), P(-22.979, 6.553, 25.904)};
    return geometry;
}

std::vector<Geometry> Geometries() {
    std::vector<Geometry> geometries{FieldLine()};
    // The SIM line's two recorded overviews (N82: widest-gap split 2/2, 1/3).
    geometries.push_back({"SIM recorded 2/2", {
            P(-0.049241, -1.586654, 9.122048), P(-1.615360, -1.221769, 6.122409),
            P(1.454381, -1.937024, 4.217971), P(-1.610816, -1.222848, 2.356386)},
        P(0.970, -0.243, 0.0), P(0.243, 0.970, 0.0), kSim,
        P(-4.0, -18.0, 0.0), P(4.4, 16.0, 0.0)});
    geometries.push_back({"SIM recorded 1/3", {
            P(-0.062677, -1.600421, 9.199030), P(-1.608278, -1.229495, 6.185688),
            P(1.479156, -1.970147, 4.318759), P(-1.567901, -1.239048, 2.411779)},
        P(0.974, -0.227, 0.0), P(0.227, 0.974, 0.0), kSim,
        P(-4.0, -18.0, 0.0), P(4.4, 16.0, 0.0)});
    geometries.push_back(Synthetic("3 horizontal, equal gaps 4/4", {{-4, 15}, {0, 15}, {4, 15}}));
    geometries.push_back(Synthetic("3 horizontal, unequal gaps 4.5/3", {{-4.5, 15}, {0, 15}, {3, 15}}));
    geometries.push_back(Synthetic("3 delta, top centre", {{-3.5, 15}, {0, 18}, {3.5, 15}}));
    geometries.push_back(Synthetic("3 vertical column", {{2.0, 20}, {2.3, 17}, {2.0, 14}}));
    geometries.push_back(Synthetic("3 Danube, upper arm on one side", {{-4.5, 15}, {-2.5, 19}, {4.5, 15}}));
    geometries.push_back(Synthetic("4 horizontal, equal gaps 3/3/3", {{-4.5, 15}, {-1.5, 15}, {1.5, 15}, {4.5, 15}}));
    geometries.push_back(Synthetic("4 vertical 2x2", {{-2.5, 20}, {-2.5, 16}, {2.5, 20}, {2.5, 16}}));
    geometries.push_back(Synthetic("4 unequal, clear", {{-5, 12}, {-1, 18}, {1.5, 15}, {5.5, 10}}));
    return geometries;
}

struct Start {
    const char * name;
    point_t position;
};

// Starts 6 m outside either outer conductor at 1 m below the lowest
// conductor, and inside the band 0.8 m off its centre 2.5 m below the lowest.
std::vector<Start> Starts(const Geometry & geometry) {
    double low = 1e9, high = -1e9, lowest_z = 1e9;
    for (const auto & point : geometry.conductors) {
        const double lateral = geom::LateralOf(point, geometry.cross);
        low = std::min(low, lateral);
        high = std::max(high, lateral);
        lowest_z = std::min(lowest_z, static_cast<double>(point.z()));
    }
    const vector_t cross = geometry.cross.normalized();
    const auto at = [&](double lateral, double z) {
        point_t point = (static_cast<float>(lateral) * cross).eval();
        point.z() = static_cast<float>(z);
        return point;
    };
    return {
        {"outside +", at(high + 6.0, lowest_z - 1.0)},
        {"outside -", at(low - 6.0, lowest_z - 1.0)},
        {"inside", at(0.5 * (low + high) + 0.8, lowest_z - 2.5)},
    };
}

geom::ApproachPlanInputs Inputs(const Geometry & geometry, const std::vector<point_t> & conductors, const point_t & start) {
    geom::ApproachPlanInputs inputs;
    inputs.conductors = conductors;
    inputs.cross_corridor_no_z = geometry.cross;
    inputs.direction_no_z = geometry.direction;
    inputs.start = start;
    double highest = -1e9;
    for (const auto & point : conductors) highest = std::max(highest, static_cast<double>(point.z()));
    inputs.highest_z = highest;
    inputs.top_crossing_z = geom::TopCrossingAltitudeOverConductors(
        conductors, geometry.pylon_a, geometry.pylon_b, 0.04, 1.5, geometry.parameters.top_clearance);
    inputs.top_clearance_m = geometry.parameters.top_clearance;
    inputs.inside_corridor_threshold_m = geometry.parameters.threshold;
    inputs.completion_tolerance_m = geometry.parameters.tolerance;
    inputs.horizontal_clearance_m = geometry.parameters.horizontal_clearance;
    inputs.blend_radius_m = geometry.parameters.blend_radius;
    inputs.under_cable_clearance_m = geometry.parameters.under_cable_clearance;
    return inputs;
}

std::size_t IndexOf(const std::vector<point_t> & conductors, const point_t & point) {
    for (std::size_t i = 0; i < conductors.size(); ++i) {
        if (conductors[i].isApprox(point, 1e-6F)) return i;
    }
    return conductors.size();
}

std::vector<point_t> Perturbed(const std::vector<point_t> & conductors, std::mt19937 & random) {
    std::uniform_real_distribution<float> offset(-0.1F, 0.1F);
    std::vector<point_t> perturbed;
    for (const auto & point : conductors) {
        perturbed.push_back(point + P(offset(random), offset(random), offset(random)));
    }
    return perturbed;
}

constexpr int kTrials = 200;
// The boundary waypoint follows its conductor (at most 10 cm in each axis);
// the band centre adds at most 10 cm laterally.
constexpr double kBoundaryBoundM = 0.25;

}  // namespace

TEST(CorridorFrameStability, ApproachRouteClassAndBoundaryAreStableUnderTenCentimetreNoise) {
    std::mt19937 random(85);
    for (const auto & geometry : Geometries()) {
        for (const auto & start : Starts(geometry)) {
            SCOPED_TRACE(geometry.name + " / " + start.name);
            const auto base = geom::PlanPowerlineApproach(Inputs(geometry, geometry.conductors, start.position));
            ASSERT_TRUE(base);
            const std::size_t base_target = IndexOf(geometry.conductors, base->target);
            ASSERT_LT(base_target, geometry.conductors.size());
            int changed = 0;
            double worst_boundary = 0.0;
            double worst_passage = 0.0;
            for (int trial = 0; trial < kTrials; ++trial) {
                const auto conductors = Perturbed(geometry.conductors, random);
                const auto plan = geom::PlanPowerlineApproach(Inputs(geometry, conductors, start.position));
                ASSERT_TRUE(plan);
                const bool same =
                    plan->kind == base->kind &&
                    plan->frame.positive_is_entry == base->frame.positive_is_entry &&
                    IndexOf(conductors, plan->target) == base_target &&
                    plan->depart.size() == base->depart.size() &&
                    plan->depart_stop_indices == base->depart_stop_indices &&
                    plan->return_stop_indices == base->return_stop_indices &&
                    plan->depart_outside_boundary_index == base->depart_outside_boundary_index &&
                    plan->boundary.has_value() == base->boundary.has_value();
                if (!same) {
                    ++changed;
                    continue;
                }
                if (plan->boundary) {
                    worst_boundary = std::max(worst_boundary,
                        static_cast<double>((*plan->boundary - *base->boundary).norm()));
                }
                worst_passage = std::max(worst_passage,
                    std::abs(plan->frame.passage_lateral - base->frame.passage_lateral));
            }
            std::printf("[ N85 ] %-34s %-10s %-28s entry %s%s target #%zu: %d/%d changed, "
                        "boundary moved <= %.3f m, passage <= %.3f m\n",
                geometry.name.c_str(), start.name, geom::ApproachRouteKindName(base->kind),
                base->frame.positive_is_entry ? "+" : "-",
                base->frame.entry_by_start_side ? " (start side)" : "",
                base_target, changed, kTrials, worst_boundary, worst_passage);
            EXPECT_EQ(changed, 0);
            EXPECT_LE(worst_boundary, kBoundaryBoundM);
            EXPECT_LE(worst_passage, kBoundaryBoundM);
        }
    }
}

TEST(CorridorFrameStability, FieldLineRouteIsUnchangedOnTheRealParameterSet) {
    // The 2026-12-08 flights: the band centre was the middle of the widest
    // gap (227 | 236, 2.32 m); the entry side the one with 227 (19.8 m
    // against 17.7 m), the boundary waypoint 3.0 m outside 227. All of it
    // stays; only the band moves 0.61 m towards 194/232 (the middle of the
    // spread), and the inside waypoint stays halfway across 227 | 236.
    const auto field = FieldLine();
    const auto starts = Starts(field);
    const point_t entry_conductor = field.conductors[1];  // 227
    for (const auto & start : starts) {
        SCOPED_TRACE(start.name);
        const auto plan = geom::PlanPowerlineApproach(Inputs(field, field.conductors, start.position));
        ASSERT_TRUE(plan);
        EXPECT_TRUE(plan->target.isApprox(entry_conductor));
        EXPECT_FALSE(plan->frame.entry_by_start_side);
        EXPECT_NEAR(plan->frame.passage_gap, 2.32, 0.01);
        EXPECT_FALSE(plan->frame.passage_by_entry_side);
        const double entry_lateral = geom::LateralOf(entry_conductor, field.cross) - plan->frame.centre_lateral;
        EXPECT_NEAR(plan->frame.passage_lateral - entry_lateral, 1.16, 0.01);
        if (plan->boundary) {
            EXPECT_NEAR(std::abs(plan->boundary_lateral) - std::abs(entry_lateral), 3.0, 1e-3);
            EXPECT_TRUE(plan->depart_stop_indices.empty());
        }
    }
    // The approach the field flights flew (start on the 227 side) and the
    // crossing from the other side.
    // (starts[1] is outside 227, starts[0] outside 194.)
    const auto entry_side = geom::PlanPowerlineApproach(Inputs(field, field.conductors, starts[1].position));
    const auto other_side = geom::PlanPowerlineApproach(Inputs(field, field.conductors, starts[0].position));
    ASSERT_TRUE(entry_side);
    ASSERT_TRUE(other_side);
    EXPECT_EQ(entry_side->kind, geom::ApproachRouteKind::entry_side_exterior);
    EXPECT_EQ(other_side->kind, geom::ApproachRouteKind::over_top_from_opposite_side);
    EXPECT_NEAR(entry_side->frame.centre_lateral -
        0.5 * (geom::LateralOf(field.conductors[1], field.cross) +
               geom::LateralOf(field.conductors[3], field.cross)), 0.61, 0.01);
}

TEST(CorridorFrameStability, TiedSidesEnterFromTheStartSide) {
    // Equal heights on both sides (horizontal and vertical double-circuit
    // lines): the start's side enters, so no start is sent over the top.
    for (const auto & geometry : {Synthetic("3 horizontal", {{-4, 15}, {0, 15}, {4, 15}}),
                                  Synthetic("4 vertical 2x2", {{-2.5, 20}, {-2.5, 16}, {2.5, 20}, {2.5, 16}})}) {
        SCOPED_TRACE(geometry.name);
        const auto starts = Starts(geometry);
        const auto positive = geom::PlanPowerlineApproach(Inputs(geometry, geometry.conductors, starts[0].position));
        const auto negative = geom::PlanPowerlineApproach(Inputs(geometry, geometry.conductors, starts[1].position));
        ASSERT_TRUE(positive);
        ASSERT_TRUE(negative);
        EXPECT_TRUE(positive->frame.entry_by_start_side);
        EXPECT_TRUE(positive->frame.positive_is_entry);
        EXPECT_FALSE(negative->frame.positive_is_entry);
        EXPECT_EQ(positive->kind, geom::ApproachRouteKind::entry_side_exterior);
        EXPECT_EQ(negative->kind, geom::ApproachRouteKind::entry_side_exterior);
    }
}

TEST(CorridorFrameStability, AStackedColumnIsApproachedUnderItsLowestConductor) {
    // The widest-gap frame chose the outer column's conductor furthest from
    // the middle point, the upper one of a stack (at equal laterals by a few
    // millimetres): the sensing position 2 m under it lay between it and the
    // conductor below.
    const auto stack = Synthetic("4 vertical 2x2", {{-2.5, 20}, {-2.5, 16}, {2.5, 20}, {2.5, 16}});
    const auto column = Synthetic("3 vertical column", {{2.0, 20}, {2.3, 17}, {2.0, 14}});
    for (const auto & geometry : {stack, column}) {
        SCOPED_TRACE(geometry.name);
        for (const auto & start : Starts(geometry)) {
            const auto plan = geom::PlanPowerlineApproach(Inputs(geometry, geometry.conductors, start.position));
            ASSERT_TRUE(plan);
            double lowest_in_column = 1e9;
            const double target_lateral = geom::LateralOf(plan->target, geometry.cross);
            for (const auto & conductor : geometry.conductors) {
                if (std::abs(geom::LateralOf(conductor, geometry.cross) - target_lateral) <= geom::kOuterColumnToleranceM) {
                    lowest_in_column = std::min(lowest_in_column, static_cast<double>(conductor.z()));
                }
            }
            EXPECT_NEAR(plan->target.z(), lowest_in_column, 1e-6);
        }
    }
    // The column's outer limit is its outermost conductor, not the target's
    // lateral: clearance is kept from the 2.3 m conductor.
    const auto plan = geom::PlanPowerlineApproach(Inputs(column, column.conductors, Starts(column)[0].position));
    ASSERT_TRUE(plan);
    EXPECT_NEAR(plan->frame.positive.outer_lateral + plan->frame.centre_lateral, 2.3, 1e-5);
}

TEST(CorridorFrameStability, FrameDescriptionNamesTheDecisionValues) {
    const auto field = FieldLine();
    const auto frame = geom::ComputeCorridorFrame(field.conductors, field.cross, Starts(field)[0].position);
    ASSERT_TRUE(frame);
    const auto text = geom::DescribeCorridorFrame(*frame);
    for (const char * expected : {"band centre lateral", "half spread", "gaps [", "inside-corridor waypoint halfway across the 2.32",
                                  "runner-up", "margin", "outer columns: positive", "entry side"}) {
        EXPECT_NE(text.find(expected), std::string::npos) << expected << " in: " << text;
    }
    const auto tied = Synthetic("3 horizontal", {{-4, 15}, {0, 15}, {4, 15}});
    const auto tied_frame = geom::ComputeCorridorFrame(tied.conductors, tied.cross, Starts(tied)[1].position);
    ASSERT_TRUE(tied_frame);
    const auto tied_text = geom::DescribeCorridorFrame(*tied_frame);
    EXPECT_NE(tied_text.find("the start's side"), std::string::npos) << tied_text;
    EXPECT_NE(tied_text.find("tied gaps: the one nearest the entry side"), std::string::npos) << tied_text;
}

TEST(CorridorFrameStability, CrossingAltitudeDoesNotDependOnWhichEqualConductorIsTheTop) {
    // Two conductors of equal height, one stored outside the pylon span: the
    // crossing clears the larger allowance whichever of them is highest by a
    // millimetre.
    const point_t pylon_a = P(-17, 0, 0);
    const point_t pylon_b = P(17, 0, 0);
    const std::vector<point_t> first{P(0, -2, 15.001), P(20, 2, 15.0)};
    const std::vector<point_t> second{P(0, -2, 15.0), P(20, 2, 15.001)};
    const double a = geom::TopCrossingAltitudeOverConductors(first, pylon_a, pylon_b, 0.04, 1.5, 3.5);
    const double b = geom::TopCrossingAltitudeOverConductors(second, pylon_a, pylon_b, 0.04, 1.5, 3.5);
    EXPECT_NEAR(a, b, 0.002);
    EXPECT_NEAR(a, 15.0 + 1.5 + 3.5, 0.002);
}

TEST(CorridorFrameStability, InspectionSidesAreStableUnderTenCentimetreNoise) {
    std::mt19937 random(8585);
    for (const auto & geometry : Geometries()) {
        if (geometry.name.rfind("3 vertical column", 0) == 0) continue;  // no corridor sides to inspect
        for (const bool positive : {true, false}) {
            SCOPED_TRACE(geometry.name + (positive ? " / positive start" : " / negative start"));
            // A start between the pylons, 4.5 m outside the outer conductor.
            double low = 1e9, high = -1e9, lowest_z = 1e9;
            for (const auto & point : geometry.conductors) {
                const double lateral = geom::LateralOf(point, geometry.cross);
                low = std::min(low, lateral);
                high = std::max(high, lateral);
                lowest_z = std::min(lowest_z, static_cast<double>(point.z()));
            }
            const point_t midspan = point_t(0.5F * (*geometry.pylon_a + *geometry.pylon_b));
            const vector_t cross = geometry.cross.normalized();
            const double along_offset = static_cast<double>(midspan.dot(geometry.direction.normalized()));
            point_t start = point_t(static_cast<float>(along_offset) * geometry.direction.normalized() +
                static_cast<float>(positive ? high + 4.5 : low - 4.5) * cross);
            start.z() = static_cast<float>(lowest_z);
            const auto build = [&](const std::vector<point_t> & conductors) {
                return iii_drone::behavior::BuildCorridorInspectionRoute(
                    conductors, geometry.direction, *geometry.pylon_a, *geometry.pylon_b, start,
                    3.0, 2.0, 2.0, 2.0, 3.0, 0.5, 0.35);
            };
            const auto base = build(geometry.conductors);
            ASSERT_TRUE(base);
            int changed = 0;
            double worst = 0.0;
            for (int trial = 0; trial < kTrials; ++trial) {
                const auto route = build(Perturbed(geometry.conductors, random));
                if (!route || route->selected_route != base->selected_route ||
                    route->waypoints.size() != base->waypoints.size()) {
                    ++changed;
                    continue;
                }
                for (std::size_t i = 0; i < route->waypoints.size(); ++i) {
                    worst = std::max(worst, static_cast<double>((route->waypoints[i] - base->waypoints[i]).norm()));
                }
            }
            std::printf("[ N85 ] inspection %-34s %s start: %s, %d/%d changed, waypoints moved <= %.3f m\n",
                geometry.name.c_str(), positive ? "+" : "-", base->selected_route.c_str(),
                changed, kTrials, worst);
            EXPECT_EQ(changed, 0);
            // A leg follows its side's outer conductor and highest conductor
            // (10 cm each); the band centre is not on any waypoint.
            EXPECT_LE(worst, 0.3);
        }
    }
}

TEST(CorridorFrameStability, InspectionLeavesTheTopConductorOutOfBothSides) {
    // The HCA top conductor (236, 3.1 m above the next) is the cross-section
    // reference: the leg beside 194/232 flies at 194's height (21.5 m), not at
    // the top's (24.6 m). The earlier rule left the top out only when it lay
    // within a quarter of the half spread of the spread's middle: 236 lies
    // at 0.31, so it usually counted to the 194/232 side and 7 % of 10 cm
    // perturbations left it out (a 3.1 m change of that leg's height).
    const auto field = FieldLine();
    const auto split = geom::SplitCorridorSides(field.conductors, field.cross);
    ASSERT_TRUE(split);
    EXPECT_EQ(split->positive_points.size() + split->negative_points.size(), 3U);
    const auto & two_side = split->positive_points.size() == 2 ? split->positive_points : split->negative_points;
    ASSERT_EQ(two_side.size(), 2U);
    const auto highest = geom::SelectHighestPoint(two_side);
    ASSERT_TRUE(highest);
    EXPECT_NEAR(highest->z(), 21.508, 1e-3);
    // Conductors of similar height have no top conductor.
    const auto flat = Synthetic("2+2", {{-2, 4}, {-1, 5}, {1, 7}, {2, 6}});
    const auto flat_split = geom::SplitCorridorSides(flat.conductors, flat.cross);
    ASSERT_TRUE(flat_split);
    EXPECT_EQ(flat_split->positive_points.size() + flat_split->negative_points.size(), 4U);
}
