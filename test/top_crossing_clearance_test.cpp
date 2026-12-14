// The over-the-top crossing clears the top conductor's highest point, sag
// included, and detection refuses lines the PL mapper only holds.

#include <algorithm>
#include <cmath>
#include <optional>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include <iii_drone_mission/behavior/powerline_estimate_gate.hpp>
#include <iii_drone_mission/behavior/powerline_geometry.hpp>

namespace {

namespace pl_geom = iii_drone::behavior::powerline_geometry;
using iii_drone::types::point_t;
using Msg = iii_drone_interfaces::msg::Powerline;

// The top conductor of the HCA test site (powerline_truth.yaml,
// conductor_1): station along the 34.4 m span (m) and height (m). It sags
// 0.76 m below its higher attachment, the attachments differ by 0.23 m.
const std::vector<std::pair<double, double>> kTopConductor = {
    {0.000, 25.7737}, {1.433, 25.6618}, {2.866, 25.5587}, {4.298, 25.4645}, {5.731, 25.3792},
    {7.164, 25.3028}, {8.597, 25.2352}, {10.030, 25.1766}, {11.462, 25.1268}, {12.895, 25.0860},
    {14.328, 25.0540}, {15.761, 25.0309}, {17.194, 25.0167}, {18.626, 25.0113}, {20.059, 25.0149},
    {21.492, 25.0274}, {22.925, 25.0487}, {24.358, 25.0789}, {25.790, 25.1180}, {27.223, 25.1660},
    {28.656, 25.2229}, {30.089, 25.2887}, {31.521, 25.3633}, {32.954, 25.4469}, {34.387, 25.5393},
};

// The span in the world frame along the field's pylon axis [0.244, 0.970].
const point_t kOrigin(-12.0, 4.0, 0.0);
const point_t kAxis = point_t(0.244f, 0.970f, 0.0f).normalized();

point_t OnSpan(double station, double z) {
    point_t p = kOrigin + static_cast<float>(station) * kAxis;
    p[2] = static_cast<float>(z);
    return p;
}

double HighestPointOfSpan() {
    double highest = -1e9;
    for (const auto & [station, z] : kTopConductor) highest = std::max(highest, z);
    return highest;
}

}  // namespace

// Wherever along the span the overview stored the top line, the crossing
// clears the conductor's highest point by top_clearance_m. The old plan (the
// stored height plus top_clearance_m) did not: from a mid-span capture it was
// 0.76 m short at the higher pylon.
TEST(TopCrossingClearance, ClearsTheHighestPointOfASaggingSpanFromAnyCaptureStation) {
    const std::optional<point_t> pylon_a = OnSpan(0.0, 0.0);
    const std::optional<point_t> pylon_b = OnSpan(kTopConductor.back().first, 0.0);
    const double top_clearance = 3.5;
    const double highest = HighestPointOfSpan();

    double worst_old_clearance = 1e9;
    for (const auto & [station, z] : kTopConductor) {
        const point_t stored_top_line = OnSpan(station, z);
        const double crossing = pl_geom::TopCrossingAltitude(
            stored_top_line, pylon_a, pylon_b, 0.04, 1.5, top_clearance);
        EXPECT_GE(crossing - highest, top_clearance - 1e-4) << "capture station " << station;
        // Not absurdly high either: at most the full allowance above the line.
        EXPECT_LE(crossing - z, top_clearance + 0.04 * kTopConductor.back().first + 1e-4);
        worst_old_clearance = std::min(worst_old_clearance, z + top_clearance - highest);
    }
    EXPECT_LT(worst_old_clearance, top_clearance - 0.7);

    // A stored line 0.5 m low at the 2026-12-08 capture station (10.7 m;
    // overview 24.63 m against 25.11 m in the site truth) still clears it by
    // more than top_clearance - 0.5.
    const double crossing = pl_geom::TopCrossingAltitude(
        OnSpan(10.7, 25.11 - 0.5), pylon_a, pylon_b, 0.04, 1.5, top_clearance);
    EXPECT_GE(crossing - highest, top_clearance - 0.5);
}

TEST(TopCrossingClearance, SagAllowanceScalesWithThePylonSpan) {
    const std::optional<point_t> pylon_a = OnSpan(0.0, 0.0);
    const std::optional<point_t> pylon_b = OnSpan(40.0, 0.0);
    const double sag = 0.05 * 40.0;

    // Anywhere in the span: the conductor may be up to the sag higher
    // elsewhere (attachments of different heights included).
    for (double station : {0.0, 10.0, 20.0, 37.5, 40.0}) {
        EXPECT_NEAR(pl_geom::TopConductorSagRise(OnSpan(station, 25.0), pylon_a, pylon_b, 0.05, 1.5), sag, 1e-4)
            << station;
        EXPECT_NEAR(pl_geom::TopConductorSagRise(OnSpan(station, 25.0), pylon_b, pylon_a, 0.05, 1.5), sag, 1e-4)
            << station;
    }
    // A shorter span sags less.
    EXPECT_NEAR(pl_geom::TopConductorSagRise(OnSpan(5.0, 25.0), pylon_a, OnSpan(20.0, 0.0), 0.05, 1.5),
                0.05 * 20.0, 1e-4);
    // Outside the span (another span of unknown length): at least the fixed allowance.
    EXPECT_NEAR(pl_geom::TopConductorSagRise(OnSpan(-3.0, 25.0), pylon_a, pylon_b, 0.05, 1.5), sag, 1e-5);
    EXPECT_NEAR(pl_geom::TopConductorSagRise(OnSpan(45.0, 25.0), pylon_a, pylon_b, 0.02, 1.5), 1.5, 1e-5);
    // Without a two-pylon overview, or with both pylons on one spot: the fixed allowance.
    EXPECT_DOUBLE_EQ(pl_geom::TopConductorSagRise(OnSpan(10.0, 25.0), std::nullopt, pylon_b, 0.05, 1.5), 1.5);
    EXPECT_DOUBLE_EQ(pl_geom::TopConductorSagRise(OnSpan(10.0, 25.0), pylon_a, pylon_a, 0.05, 1.5), 1.5);
    EXPECT_NEAR(
        pl_geom::TopCrossingAltitude(OnSpan(10.0, 25.0), std::nullopt, std::nullopt, 0.05, 1.5, 3.5),
        25.0 + 1.5 + 3.5, 1e-5);
}

TEST(PowerlineEstimateGate, OnlyMeasuredOrUnstatedLinesAreADetection) {
    EXPECT_FALSE(iii_drone::behavior::IsHeldPowerlineEstimate(Msg::ESTIMATE_MEASURED));
    EXPECT_FALSE(iii_drone::behavior::IsHeldPowerlineEstimate(Msg::ESTIMATE_UNSPECIFIED));
    EXPECT_TRUE(iii_drone::behavior::IsHeldPowerlineEstimate(Msg::ESTIMATE_PREDICTED));
    EXPECT_TRUE(iii_drone::behavior::IsHeldPowerlineEstimate(Msg::ESTIMATE_FROZEN));
    EXPECT_TRUE(iii_drone::behavior::IsHeldPowerlineEstimate(Msg::ESTIMATE_NONE));
    EXPECT_EQ(iii_drone::behavior::PowerlineEstimateLabel(Msg::ESTIMATE_FROZEN),
              "frozen (held relative to the drone)");
}
