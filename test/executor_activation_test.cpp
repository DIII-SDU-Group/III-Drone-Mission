#include <gtest/gtest.h>

#include <string>
#include <vector>

#include <iii_drone_mission/mission/mission_catalog.hpp>
#include <iii_drone_mission/mission/mission_specification.hpp>
#include <iii_drone_mission/px4/mode_executors/executor_activation.hpp>

using iii_drone::px4::ActivationArming;
using iii_drone::px4::DecideActivationArming;
using iii_drone::px4::ExecutorActivation;
using iii_drone::px4::MissionStartStopsPlMapper;
using iii_drone::px4::ReactivateOnOwnedModeReselection;
using Activation = px4_ros2::ModeExecutorBase::Settings::Activation;

namespace {

iii_drone::mission::mission_specification_entry_t Entry(const std::string & key, bool allow_activate_when_disarmed) {
    iii_drone::mission::mission_specification_entry_t entry;
    entry.key = key;
    entry.allow_activate_when_disarmed = allow_activate_when_disarmed;
    return entry;
}

Activation InstalledMissionActivation(const std::string & catalog_id) {
    const auto catalog = iii_drone::mission::MissionCatalog::LoadInstalled();
    const iii_drone::mission::MissionSpecification specification(
        catalog,
        catalog->entry(catalog_id),
        nullptr
    );
    return ExecutorActivation(specification.entries());
}

}  // namespace

TEST(ExecutorActivation, MissionWithoutDisarmedModesActivatesOnlyWhenArmed) {
    EXPECT_EQ(ExecutorActivation({Entry("hover", false)}), Activation::ActivateOnlyWhenArmed);
    EXPECT_EQ(
        ExecutorActivation({Entry("a", false), Entry("b", false)}),
        Activation::ActivateOnlyWhenArmed
    );
}

TEST(ExecutorActivation, AnyModeThatMayRunDisarmedKeepsTheExecutorInChargeWhileDisarmed) {
    EXPECT_EQ(ExecutorActivation({Entry("takeoff", true), Entry("shuttle", false)}), Activation::ActivateAlways);
    // An airborne-only owned mode followed by modes on the cable.
    EXPECT_EQ(
        ExecutorActivation({Entry("inspect", false), Entry("reach_cable", true), Entry("charge", true)}),
        Activation::ActivateAlways
    );
}

TEST(ExecutorActivation, ArmsOnlyWhenTheOwnedModeMayRunDisarmed) {
    EXPECT_EQ(DecideActivationArming(true, false), ActivationArming::ScheduleOwnedMode);
    EXPECT_EQ(DecideActivationArming(true, true), ActivationArming::ScheduleOwnedMode);
    EXPECT_EQ(DecideActivationArming(false, true), ActivationArming::ArmFirst);
    EXPECT_EQ(DecideActivationArming(false, false), ActivationArming::Refuse);
}

TEST(ExecutorActivation, InstalledMissions) {
    // Airborne-only OptiTrack missions: PX4 must be armed by someone else.
    EXPECT_EQ(InstalledMissionActivation("opti-track-hover"), Activation::ActivateOnlyWhenArmed);
    EXPECT_EQ(InstalledMissionActivation("opti-track-maneuvers"), Activation::ActivateOnlyWhenArmed);
    // Missions that take off from the ground themselves.
    EXPECT_EQ(InstalledMissionActivation("opti-track-cycle"), Activation::ActivateAlways);
    EXPECT_EQ(InstalledMissionActivation("opti-track-mode-loop"), Activation::ActivateAlways);
    // The inspection disarms on the cable and re-arms to leave it; its owned
    // mode still refuses a disarmed activation (DecideActivationArming).
    EXPECT_EQ(InstalledMissionActivation("inspection-production"), Activation::ActivateAlways);
    EXPECT_EQ(InstalledMissionActivation("reach-charge-leave-experimental"), Activation::ActivateAlways);
}

TEST(ExecutorActivation, ReactivatesOnlyOnAGroundReselectionAfterARunEnded) {
    // field-cycle landed and disarmed; PX4 kept the executor in charge: the
    // owned mode selected again starts the next run.
    EXPECT_TRUE(ReactivateOnOwnedModeReselection(true, false, true, false, false));
    // The first activation: the executor was not in charge (px4_ros2 activates it).
    EXPECT_FALSE(ReactivateOnOwnedModeReselection(true, false, false, false, false));
    // Already selected before (no new selection), or a run still going.
    EXPECT_FALSE(ReactivateOnOwnedModeReselection(true, true, true, false, false));
    EXPECT_FALSE(ReactivateOnOwnedModeReselection(true, false, true, true, false));
    // Armed: px4_ros2 re-activates the executor itself.
    EXPECT_FALSE(ReactivateOnOwnedModeReselection(true, false, true, false, true));
    // Another mode selected.
    EXPECT_FALSE(ReactivateOnOwnedModeReselection(false, false, true, false, false));
}

// A mission without perception stops a mapper left running; a perception
// mission starts it itself. The installed field-maneuvers (F6 on 2026-12-08)
// stops it, the powerline approach does not.
TEST(ExecutorActivation, OnlyMissionsWithoutPerceptionStopThePlMapperAtStart) {
    EXPECT_TRUE(MissionStartStopsPlMapper({}));
    EXPECT_TRUE(MissionStartStopsPlMapper({"payload"}));
    EXPECT_FALSE(MissionStartStopsPlMapper({"perception"}));
    EXPECT_FALSE(MissionStartStopsPlMapper({"overview", "payload", "perception"}));

    const auto catalog = iii_drone::mission::MissionCatalog::LoadInstalled();
    const auto required = [&](const std::string & catalog_id) {
        return iii_drone::mission::MissionSpecification(catalog, catalog->entry(catalog_id), nullptr)
            .required_capabilities();
    };
    EXPECT_TRUE(MissionStartStopsPlMapper(required("field-maneuvers")));
    EXPECT_FALSE(MissionStartStopsPlMapper(required("powerline-approach-experimental")));
    EXPECT_FALSE(MissionStartStopsPlMapper(required("reach-charge-leave-experimental")));
}
