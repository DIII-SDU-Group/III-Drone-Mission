#include <gtest/gtest.h>

#include <chrono>
#include <string>

#include <iii_drone_mission/mission/rosbag_recorder_node/flight_recorder_policy.hpp>

using namespace iii_drone::mission::rosbag_recorder_node;
using Kind = RecorderAction::Kind;

namespace {

RecorderInputs Inputs(
    std::optional<bool> airborne,
    std::optional<bool> mission_active,
    std::optional<bool> custom_operation_active,
    std::string mission_id = "opti-track-hover"
) {
    return RecorderInputs{airborne, mission_active, std::move(mission_id), custom_operation_active};
}

// Feeds one evaluation into the segment the recorder holds afterwards.
std::string Step(std::string & current, const RecorderInputs & inputs) {
    current = wantedSegment(inputs, current);
    return current;
}

}  // namespace

TEST(FlightRecorderSegmentRule, ArmedOnTheGroundRecordsNothing) {
    EXPECT_EQ(wantedSegment(Inputs(false, false, false), ""), "");
}

TEST(FlightRecorderSegmentRule, ManualFlightFromTakeoffToLanding) {
    std::string current;
    EXPECT_EQ(Step(current, Inputs(true, false, false)), "manual");
    EXPECT_EQ(Step(current, Inputs(false, false, false)), "");
}

TEST(FlightRecorderSegmentRule, MissionRecordsEvenOnTheGround) {
    EXPECT_EQ(wantedSegment(Inputs(false, true, false), ""), "opti-track-hover");
    EXPECT_EQ(wantedSegment(Inputs(std::nullopt, true, std::nullopt), ""), "opti-track-hover");
}

TEST(FlightRecorderSegmentRule, MissionWinsOverCustomOperationAndManual) {
    EXPECT_EQ(wantedSegment(Inputs(true, true, true), "manual"), "opti-track-hover");
    EXPECT_EQ(wantedSegment(Inputs(true, false, true), "manual"), "custom-operation");
}

TEST(FlightRecorderSegmentRule, LandingDuringAMissionKeepsTheMissionSegment) {
    std::string current = "opti-track-cycle";
    EXPECT_EQ(Step(current, Inputs(false, true, false, "opti-track-cycle")), "opti-track-cycle");
}

TEST(FlightRecorderSegmentRule, MissionEndingAirborneContinuesAsManual) {
    std::string current = "opti-track-hover";
    EXPECT_EQ(Step(current, Inputs(true, false, false)), "manual");
}

TEST(FlightRecorderSegmentRule, MissionEndingLandedStops) {
    std::string current = "opti-track-hover";
    EXPECT_EQ(Step(current, Inputs(false, false, false)), "");
}

TEST(FlightRecorderSegmentRule, AnotherMissionStartsANewSegment) {
    EXPECT_EQ(wantedSegment(Inputs(true, true, false, "opti-track-cycle"), "opti-track-hover"), "opti-track-cycle");
}

TEST(FlightRecorderSegmentRule, ActiveMissionWithoutIdIsStillRecorded) {
    EXPECT_EQ(wantedSegment(Inputs(true, true, false, ""), ""), "mission");
}

TEST(FlightRecorderSegmentRule, CustomOperationThenManualThenLanded) {
    std::string current = "manual";
    EXPECT_EQ(Step(current, Inputs(true, false, true)), "custom-operation");
    EXPECT_EQ(Step(current, Inputs(true, false, false)), "manual");
    EXPECT_EQ(Step(current, Inputs(true, false, true)), "custom-operation");
    EXPECT_EQ(Step(current, Inputs(false, false, false)), "");
}

TEST(FlightRecorderSegmentRule, CustomOperationOnTheGroundRecords) {
    EXPECT_EQ(wantedSegment(Inputs(false, false, true), ""), "custom-operation");
}

// Missing data never stops a segment.
TEST(FlightRecorderSegmentRule, StaleInputsKeepTheCurrentSegment) {
    const auto unknown = Inputs(std::nullopt, std::nullopt, std::nullopt);
    for (const std::string current : {"", "manual", "custom-operation", "opti-track-hover"}) {
        EXPECT_EQ(wantedSegment(unknown, current), current) << current;
    }
    // Stale mission status with a landed vehicle: the mission segment stays.
    EXPECT_EQ(wantedSegment(Inputs(false, std::nullopt, false), "opti-track-hover"), "opti-track-hover");
    // Stale custom operation status: its segment stays.
    EXPECT_EQ(wantedSegment(Inputs(false, false, std::nullopt), "custom-operation"), "custom-operation");
    // Stale land detection: a manual flight stays recorded.
    EXPECT_EQ(wantedSegment(Inputs(std::nullopt, false, false), "manual"), "manual");
}

// A flight is recorded even when the mission executor or the custom
// operation node never reported (not running in this profile, or stalled).
TEST(FlightRecorderSegmentRule, UnknownStatusesDoNotHoldBackAManualFlight) {
    EXPECT_EQ(wantedSegment(Inputs(true, std::nullopt, std::nullopt), ""), "manual");
    EXPECT_EQ(wantedSegment(Inputs(false, std::nullopt, std::nullopt), ""), "");
}

TEST(FlightRecorderReasons, StartReasons) {
    EXPECT_EQ(startReason("", "manual", true), "recorder_started");
    EXPECT_EQ(startReason("", "opti-track-hover", true), "recorder_started");
    EXPECT_EQ(startReason("", "manual", false), "takeoff");
    EXPECT_EQ(startReason("manual", "opti-track-hover", false), "mission_started");
    EXPECT_EQ(startReason("", "opti-track-hover", false), "mission_started");
    EXPECT_EQ(startReason("manual", "custom-operation", false), "custom_operation_started");
    EXPECT_EQ(startReason("opti-track-hover", "manual", false), "mission_ended");
    EXPECT_EQ(startReason("custom-operation", "manual", false), "custom_operation_ended");
}

TEST(FlightRecorderReasons, EndReasons) {
    EXPECT_EQ(endReason("manual", ""), "landed");
    EXPECT_EQ(endReason("manual", "opti-track-hover"), "mission_started");
    EXPECT_EQ(endReason("opti-track-hover", "manual"), "mission_ended");
    EXPECT_EQ(endReason("opti-track-hover", ""), "mission_ended");
    EXPECT_EQ(endReason("opti-track-hover", "opti-track-cycle"), "mission_started");
    EXPECT_EQ(endReason("manual", "custom-operation"), "custom_operation_started");
    EXPECT_EQ(endReason("custom-operation", "manual"), "custom_operation_ended");
    EXPECT_EQ(endReason("custom-operation", ""), "custom_operation_ended");
    EXPECT_EQ(endReason("custom-operation", "opti-track-hover"), "mission_started");
}

TEST(FlightRecorderHandOver, StartsTheNewBagBeforeStoppingTheOld) {
    const auto actions = planTransition("manual", "opti-track-hover", false);
    ASSERT_EQ(actions.size(), 2U);
    EXPECT_EQ(actions[0].kind, Kind::Start);
    EXPECT_EQ(actions[0].segment, "opti-track-hover");
    EXPECT_EQ(actions[0].reason, "mission_started");
    EXPECT_EQ(actions[1].kind, Kind::Stop);
    EXPECT_EQ(actions[1].segment, "manual");
    EXPECT_EQ(actions[1].reason, "mission_started");
}

TEST(FlightRecorderHandOver, MissionEndingAirborneHandsOverToManual) {
    const auto actions = planTransition("opti-track-hover", "manual", false);
    ASSERT_EQ(actions.size(), 2U);
    EXPECT_EQ(actions[0].kind, Kind::Start);
    EXPECT_EQ(actions[0].reason, "mission_ended");
    EXPECT_EQ(actions[1].kind, Kind::Stop);
    EXPECT_EQ(actions[1].reason, "mission_ended");
}

TEST(FlightRecorderHandOver, FromNoneOnlyStartsAndToNoneOnlyStops) {
    const auto start = planTransition("", "manual", false);
    ASSERT_EQ(start.size(), 1U);
    EXPECT_EQ(start[0].kind, Kind::Start);
    EXPECT_EQ(start[0].reason, "takeoff");

    const auto stop = planTransition("manual", "", false);
    ASSERT_EQ(stop.size(), 1U);
    EXPECT_EQ(stop[0].kind, Kind::Stop);
    EXPECT_EQ(stop[0].reason, "landed");

    EXPECT_TRUE(planTransition("manual", "manual", false).empty());
    EXPECT_TRUE(planTransition("", "", true).empty());
}

TEST(FlightRecorderHandOver, RecorderStartedInFlight) {
    const auto actions = planTransition("", "manual", true);
    ASSERT_EQ(actions.size(), 1U);
    EXPECT_EQ(actions[0].reason, "recorder_started");
}

TEST(LandedDebouncer, UnknownUntilTheFirstReport) {
    LandedDebouncer debouncer;
    const auto t0 = LandedDebouncer::Clock::time_point{} + std::chrono::hours(1);
    EXPECT_FALSE(debouncer.airborne(t0).has_value());
    debouncer.update(true, t0);
    EXPECT_EQ(debouncer.airborne(t0), false);
}

TEST(LandedDebouncer, AirborneCountsAtOnceLandedAfterTwoSeconds) {
    using namespace std::chrono_literals;
    LandedDebouncer debouncer;
    const auto t0 = LandedDebouncer::Clock::time_point{} + std::chrono::hours(1);
    debouncer.update(true, t0);
    debouncer.update(false, t0 + 1s);
    EXPECT_EQ(debouncer.airborne(t0 + 1s), true);

    debouncer.update(true, t0 + 10s);
    EXPECT_EQ(debouncer.airborne(t0 + 10s), true);
    debouncer.update(true, t0 + 11s);
    EXPECT_EQ(debouncer.airborne(t0 + 11500ms), true);
    EXPECT_EQ(debouncer.airborne(t0 + 12s), false);
}

TEST(LandedDebouncer, ABounceStaysAirborne) {
    using namespace std::chrono_literals;
    LandedDebouncer debouncer;
    const auto t0 = LandedDebouncer::Clock::time_point{} + std::chrono::hours(1);
    debouncer.update(false, t0);
    debouncer.update(true, t0 + 1s);
    debouncer.update(false, t0 + 2500ms);
    debouncer.update(true, t0 + 2800ms);
    EXPECT_EQ(debouncer.airborne(t0 + 4s), true);
    EXPECT_EQ(debouncer.airborne(t0 + 4800ms), false);
}

TEST(LandedDebouncer, StaleReportsAreUnknown) {
    using namespace std::chrono_literals;
    LandedDebouncer debouncer;
    const auto t0 = LandedDebouncer::Clock::time_point{} + std::chrono::hours(1);
    debouncer.update(false, t0);
    EXPECT_EQ(debouncer.airborne(t0 + 3s), true);
    EXPECT_FALSE(debouncer.airborne(t0 + 3100ms).has_value());
    debouncer.update(false, t0 + 5s);
    EXPECT_EQ(debouncer.airborne(t0 + 5s), true);
}

TEST(FlightRecorderRestart, BackOffDoublesUpToTenSeconds) {
    EXPECT_EQ(restartBackoff(1).count(), 1);
    EXPECT_EQ(restartBackoff(2).count(), 2);
    EXPECT_EQ(restartBackoff(3).count(), 4);
    EXPECT_EQ(restartBackoff(4).count(), 8);
    EXPECT_EQ(restartBackoff(5).count(), 10);
    EXPECT_EQ(restartBackoff(50).count(), 10);
}
