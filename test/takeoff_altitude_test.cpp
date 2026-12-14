// The mission take-off climbs from where the vehicle rests (GenericModeExecutor
// schedule_takeoff): Core does not learn a rest on a conductor, a pylon or a
// structure as ground (GroundAltitudeEstimator, SIM soak-4 S011).

#include <gtest/gtest.h>

#include <cmath>

#include <iii_drone_mission/px4/takeoff_altitude.hpp>

using iii_drone::px4::TakeoffAltitudeAmsl;

TEST(TakeoffAltitude, OnTheGroundClimbsFromTheGroundEstimate) {
    // Ground estimate 0 m local = 40 m AMSL, the vehicle rests on it.
    EXPECT_DOUBLE_EQ(TakeoffAltitudeAmsl(40.0, 0.0, 0.0, 2.5), 42.5);
    // A rest a few centimetres below the estimate climbs from the estimate.
    EXPECT_DOUBLE_EQ(TakeoffAltitudeAmsl(40.0, 0.0, -0.04, 2.5), 42.5);
}

TEST(TakeoffAltitude, ARestHeldAboveTheGroundClimbsFromTheRest) {
    // S011: the vehicle rests on conductor 4, 2.3 m above the ground estimate
    // Core kept; the take-off still climbs 2.5 m from where it rests.
    EXPECT_NEAR(TakeoffAltitudeAmsl(40.0, 0.0, 2.3, 2.5), 44.8, 1e-9);
}

TEST(TakeoffAltitude, AnUnknownVehicleAltitudeClimbsFromTheGroundEstimate) {
    EXPECT_DOUBLE_EQ(TakeoffAltitudeAmsl(40.0, 0.0, std::nan(""), 2.5), 42.5);
    EXPECT_DOUBLE_EQ(TakeoffAltitudeAmsl(40.0, std::nan(""), 2.3, 2.5), 42.5);
}
