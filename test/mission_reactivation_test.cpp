#include <chrono>
#include <memory>
#include <string>

#include <gtest/gtest.h>

#include <behaviortree_cpp/blackboard.h>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <rclcpp/rclcpp.hpp>

#include <iii_drone_mission/behavior/trees/tree_executor.hpp>
#include <iii_drone_mission/mission/mission_exit.hpp>
#include <iii_drone_mission/px4/modes/mode_provider.hpp>
#include <iii_drone_mission/px4/modes/mode_start_plan.hpp>
#include "ros_test_isolation.hpp"

// Re-activating a mission after any end of its earlier run (a pilot takeover
// by a mode change or the sticks, completion, abort, failure), airborne or
// after landing, always starts the mission from the beginning: the first mode
// start of every run is a FreshRun, which never adopts a retained terminal
// hold, never resumes a tree and never reads blackboard entries of an earlier
// run. Only the executor's next mode inside one run adopts its predecessor's
// hold. The Core side (release of every earlier owner) is tested in
// III-Drone-Core's maneuver_reference_client_transaction_test (MissionReactivation*,
// FreshRunAfterEnd*).

namespace {

using iii_drone::mission::MissionControl;
using iii_drone::mission::MissionExitReason;
using iii_drone::mission::ModeStartAdmission;
using iii_drone::px4::NextPendingStartStep;
using iii_drone::px4::PendingStartStep;
using iii_drone::px4::ResumesRunningTree;
using Status = px4_msgs::msg::VehicleStatus;

enum class RunEnd {
    PilotModeChange,
    PilotStickOverride,
    Failsafe,
    Completion,
    Abort,
    Failure
};

enum class Place { Airborne, Landed };

const char * runEndLabel(RunEnd end) {
    switch (end) {
        case RunEnd::PilotModeChange: return "PilotModeChange";
        case RunEnd::PilotStickOverride: return "PilotStickOverride";
        case RunEnd::Failsafe: return "Failsafe";
        case RunEnd::Completion: return "Completion";
        case RunEnd::Abort: return "Abort";
        case RunEnd::Failure: return "Failure";
    }
    return "Unknown";
}

// Ends the active run the way the executor does for that kind of end.
void endRun(MissionControl & control, RunEnd end, Place place) {
    const uint8_t nav_state = place == Place::Airborne
        ? Status::NAVIGATION_STATE_POSCTL : Status::NAVIGATION_STATE_AUTO_LAND;
    switch (end) {
        case RunEnd::PilotModeChange:
            ASSERT_TRUE(control.LatchExit(MissionExitReason::OperatorModeChange, nav_state, 10));
            break;
        case RunEnd::PilotStickOverride:
            ASSERT_TRUE(control.LatchExit(MissionExitReason::OperatorStickOverride, nav_state, 10));
            break;
        case RunEnd::Failsafe:
            ASSERT_TRUE(control.LatchExit(MissionExitReason::Failsafe, nav_state, 10));
            break;
        case RunEnd::Completion:
        case RunEnd::Abort:
        case RunEnd::Failure:
            // The executor ends these itself (mission-done mode, mode failure).
            break;
    }
    control.EndRun();
}

class ReactivationAfterEnd : public ::testing::TestWithParam<std::tuple<RunEnd, Place>> {};

}  // namespace

TEST_P(ReactivationAfterEnd, NextRunStartsFreshAndOnlyItsOwnSuccessorsAdopt) {
    const auto [end, place] = GetParam();
    MissionControl control;

    const auto first_run = control.BeginRun();
    EXPECT_EQ(control.ActiveRun(), first_run);
    EXPECT_EQ(control.AdmitModeStart(), ModeStartAdmission::FreshRun);
    // The executor's next modes of the same run (Reach Cable -> Cable Charging).
    EXPECT_EQ(control.AdmitModeStart(), ModeStartAdmission::RunSuccessor);
    EXPECT_EQ(control.AdmitModeStart(), ModeStartAdmission::RunSuccessor);
    endRun(control, end, place);
    EXPECT_EQ(control.ActiveRun(), 0U);

    // Re-activation: a new run, started from the beginning.
    const auto second_run = control.BeginRun();
    EXPECT_NE(second_run, first_run);
    EXPECT_FALSE(control.ExitLatched());
    EXPECT_FALSE(control.DispatchClosed());
    EXPECT_EQ(control.AdmitModeStart(), ModeStartAdmission::FreshRun) << runEndLabel(end);
    EXPECT_EQ(control.AdmitModeStart(), ModeStartAdmission::RunSuccessor);

    // A tree the earlier run left running is never resumed by the new run.
    EXPECT_FALSE(ResumesRunningTree(first_run, control.ActiveRun()));
    EXPECT_TRUE(ResumesRunningTree(second_run, control.ActiveRun()));
}

INSTANTIATE_TEST_SUITE_P(
    EveryEndAirborneAndLanded,
    ReactivationAfterEnd,
    ::testing::Combine(
        ::testing::Values(RunEnd::PilotModeChange, RunEnd::PilotStickOverride, RunEnd::Failsafe,
                          RunEnd::Completion, RunEnd::Abort, RunEnd::Failure),
        ::testing::Values(Place::Airborne, Place::Landed)),
    [](const ::testing::TestParamInfo<ReactivationAfterEnd::ParamType> & info) {
        return std::string(runEndLabel(std::get<0>(info.param))) +
            (std::get<1>(info.param) == Place::Airborne ? "Airborne" : "Landed");
    });

// Field 2026-12-08 15:13:34-15:15:18 (real): powerline-approach-experimental
// started, the pilot switched to Position at 15:14:17, and switched back to
// Mission in the air at 15:14:45 and 15:15:02. Both re-activations queried the
// earlier run's terminal hold for adoption and were rejected. Every one of
// them is now a fresh run.
TEST(MissionReactivation, Field1514SequenceReactivatesFreshEveryTime) {
    MissionControl control;
    control.BeginRun();                                        // 15:13:34
    ASSERT_EQ(control.AdmitModeStart(), ModeStartAdmission::FreshRun);
    ASSERT_TRUE(control.LatchExit(                             // 15:14:17
        MissionExitReason::OperatorModeChange, Status::NAVIGATION_STATE_POSCTL, 1));
    control.EndRun();

    for (int reactivation = 0; reactivation < 2; ++reactivation) {  // 15:14:45, 15:15:02
        const auto run = control.BeginRun();
        EXPECT_EQ(control.AdmitModeStart(), ModeStartAdmission::FreshRun) << reactivation;
        EXPECT_TRUE(control.AcquireDispatch().allowed());
        EXPECT_EQ(control.ActiveRun(), run);
        ASSERT_TRUE(control.LatchExit(
            MissionExitReason::OperatorModeChange, Status::NAVIGATION_STATE_POSCTL, 2 + reactivation));
        control.EndRun();
    }
}

TEST(MissionReactivation, StaleActivationDuringMissionExitIsStillRefused) {
    MissionControl control;
    control.BeginRun();
    ASSERT_EQ(control.AdmitModeStart(), ModeStartAdmission::FreshRun);
    ASSERT_TRUE(control.LatchExit(MissionExitReason::OperatorModeChange, 4, 1));
    EXPECT_EQ(control.AdmitModeStart(), ModeStartAdmission::Refused);
    control.EndRun();
}

TEST(MissionReactivation, EveryStandaloneModeStartIsFresh) {
    MissionControl control;
    EXPECT_EQ(control.ActiveRun(), 0U);
    EXPECT_EQ(control.AdmitModeStart(), ModeStartAdmission::FreshRun);
    EXPECT_EQ(control.AdmitModeStart(), ModeStartAdmission::FreshRun);
    // A standalone mode's tree is never resumed by a later activation.
    EXPECT_FALSE(ResumesRunningTree(0, control.ActiveRun()));
}

TEST(MissionReactivation, StartWaitsForEarlierTreesThenProceedsOrFailsClosed) {
    const auto now = std::chrono::steady_clock::now();
    const auto deadline = now + iii_drone::px4::kEarlierTreeStopTimeout;
    EXPECT_EQ(NextPendingStartStep(false, now, deadline), PendingStartStep::Proceed);
    EXPECT_EQ(NextPendingStartStep(true, now, deadline), PendingStartStep::Wait);
    EXPECT_EQ(NextPendingStartStep(true, deadline, deadline), PendingStartStep::Fail);
    // Once the earlier tree has stopped, even a late tick starts the mode.
    EXPECT_EQ(NextPendingStartStep(false, deadline + std::chrono::seconds(1), deadline),
        PendingStartStep::Proceed);
}

TEST(MissionReactivation, TreeExecutorStoppingFlags) {
    using iii_drone::behavior::TreeExecutor;
    EXPECT_FALSE(TreeExecutor::ExecutionStopping(false, false, false));  // never started
    EXPECT_FALSE(TreeExecutor::ExecutionStopping(true, true, false));    // running
    EXPECT_TRUE(TreeExecutor::ExecutionStopping(true, false, false));    // asked to stop, tearing down
    EXPECT_FALSE(TreeExecutor::ExecutionStopping(true, false, true));    // finished
}

// Inspection progress, stored targets and other tree entries of an earlier
// run are not read by the new run; the global blackboard stays the parent.
TEST(MissionReactivation, NewRunTreeBlackboardHasNoEntryOfTheEarlierRun) {
    int argc = 0;
    char ** argv = nullptr;
    iii_drone_test::IsolatedInit(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("mission_reactivation_blackboard_test");
    auto global = BT::Blackboard::create();
    {
        iii_drone::behavior::TreeExecutor executor(
            "inspection_demo", "", nullptr, nullptr, nullptr, node.get(), global, nullptr);
        executor.ResetLocalBlackboard();
        const auto earlier = executor.local_blackboard();
        ASSERT_TRUE(earlier);
        earlier->set("inspection_demo.waypoint_index", 7);
        global->set("@target_cable_id", 3);

        // Same run: a second execution of the mode keeps its own progress.
        EXPECT_EQ(executor.local_blackboard(), earlier);

        executor.ResetLocalBlackboard();
        const auto fresh = executor.local_blackboard();
        ASSERT_TRUE(fresh);
        EXPECT_NE(fresh, earlier);
        int index = 0;
        EXPECT_FALSE(fresh->get("inspection_demo.waypoint_index", index));
        EXPECT_EQ(fresh->parent(), global);
        EXPECT_FALSE(executor.stopping());
    }
    rclcpp::shutdown();
}

// W7 precheck: a mission selection built a new ModeProvider, and each made its
// own px4_mode node; the old node outlived its provider in the graph and rosout
// warned "Publisher already registered for node name: px4_mode". The mission
// executor now keeps one node and every provider registers on it.
TEST(MissionReactivation, EveryModeProviderRegistersOnTheExecutorsOnePx4ModeNode) {
    int argc = 0;
    char ** argv = nullptr;
    iii_drone_test::IsolatedInit(argc, argv);
    rclcpp::Node::SharedPtr kept = iii_drone::px4::ModeProvider::ModeNode(nullptr);
    ASSERT_TRUE(kept);
    EXPECT_STREQ(kept->get_name(), "px4_mode");
    // Later providers are handed the same node: no second px4_mode node.
    for (int selection = 0; selection < 3; ++selection) {
        kept = iii_drone::px4::ModeProvider::ModeNode(kept);
        EXPECT_EQ(iii_drone::px4::ModeProvider::ModeNode(kept), kept);
    }
    EXPECT_EQ(kept.use_count(), 1);
    rclcpp::shutdown();
}
