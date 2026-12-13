#include <gtest/gtest.h>

#include <iii_drone_mission/operations/operation_failure.hpp>

using iii_drone::mission::FailedManeuver;
using iii_drone::mission::PublishedManeuverRejection;
using iii_drone::mission::RefusedManeuver;
using Code = iii_drone_interfaces::msg::ManeuverReasonCode;

// The Custom Operation's error_code is the underlying maneuver's stable code;
// its error keeps the wording operators know.
TEST(OperationFailure, AFailedManeuverTakesItsResultsCodeAndMessage) {
    const auto failure = FailedManeuver(Code::PLANNING_TIME_LIMIT,
        "initial cable-aware trajectory generation failed after 5.01 s: planning exceeded its 5 s time limit",
        PublishedManeuverRejection{"published text", Code::PLANNER_FAILED, false});
    EXPECT_EQ(failure.code, Code::PLANNING_TIME_LIMIT);
    EXPECT_EQ(failure.message, "underlying maneuver action failed: initial cable-aware trajectory generation "
                               "failed after 5.01 s: planning exceeded its 5 s time limit");
    EXPECT_FALSE(failure.goal_refused);

    // A result with a code but no message names the published reason.
    const auto code_only = FailedManeuver(Code::TRANSIT_FOLLOWING_ERROR, "",
        PublishedManeuverRejection{"stopped following its reference", Code::TRANSIT_FOLLOWING_ERROR, false});
    EXPECT_EQ(code_only.message, "underlying maneuver action failed: stopped following its reference");
}

TEST(OperationFailure, AResultWithoutACodeFallsBackToThePublishedFailure) {
    // An older Core head: the result has no code; goal_rejections names it.
    const auto published = FailedManeuver("", "",
        PublishedManeuverRejection{"stopped following its reference", Code::TRANSIT_FOLLOWING_ERROR, false});
    EXPECT_EQ(published.code, Code::TRANSIT_FOLLOWING_ERROR);
    EXPECT_EQ(published.message, "underlying maneuver action failed: stopped following its reference");

    // Published without a code (older still): the generic failure.
    EXPECT_EQ(FailedManeuver("", "", PublishedManeuverRejection{"why", "", false}).code, Code::MANEUVER_FAILED);
    const auto nothing = FailedManeuver("", "", std::nullopt);
    EXPECT_EQ(nothing.code, Code::MANEUVER_FAILED);
    EXPECT_EQ(nothing.message, "underlying maneuver action failed");
}

TEST(OperationFailure, ARefusalAtAdmissionCarriesTheRefusalsCode) {
    const auto refused = RefusedManeuver("cable_aware_fly_to_position", PublishedManeuverRejection{
        "the target is 1.8000 m from conductor 4; a cable-aware target must be at least 2.1010 m from every conductor",
        Code::TARGET_TOO_CLOSE_TO_CONDUCTOR, true});
    EXPECT_TRUE(refused.goal_refused);
    EXPECT_EQ(refused.code, Code::TARGET_TOO_CLOSE_TO_CONDUCTOR);
    EXPECT_EQ(refused.message.rfind("cable_aware_fly_to_position rejected: the target is 1.8000 m", 0), 0U)
        << refused.message;

    // No refusal arrived within the wait: the generic refusal.
    const auto unknown = RefusedManeuver("fly_to_position", std::nullopt);
    EXPECT_TRUE(unknown.goal_refused);
    EXPECT_EQ(unknown.code, Code::GOAL_REFUSED);
    EXPECT_EQ(unknown.message, "fly_to_position rejected: the maneuver controller refused the goal");
    EXPECT_EQ(RefusedManeuver("hover", PublishedManeuverRejection{"why", "", true}).code, Code::GOAL_REFUSED);
}
