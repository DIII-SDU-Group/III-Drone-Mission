#include <gtest/gtest.h>

#include <cmath>

#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

#include <iii_drone_mission/px4/modes/mission_switch_mode.hpp>

using iii_drone::px4::MissionSwitchMode;

TEST(MissionSwitchMode, ReplacesPx4MissionAndNeverActivatesOnTheGround) {
    const auto settings = MissionSwitchMode::ModeSettings();
    // The RC switch's Mission position (COM_FLTMODE6 = 3) lands here.
    EXPECT_EQ(
        settings.replace_internal_mode,
        static_cast<px4_ros2::ModeBase::ModeID>(px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_MISSION)
    );
    // A mission whose first mode arms must not take off on a flick of the switch.
    EXPECT_FALSE(settings.activate_even_while_disarmed);
    EXPECT_EQ(settings.name, "III Mission");
    EXPECT_LT(settings.name.size(), 25u);  // PX4's limit for external mode names
}

TEST(MissionSwitchMode, RequestsTheOwnedModeLikeTheGuiStart) {
    // Requesting the owned mode's own nav_state is what puts the mission's
    // mode executor in charge in PX4.
    const auto command = MissionSwitchMode::OwnedModeRequest(23, 123456);
    EXPECT_EQ(command.command, px4_msgs::msg::VehicleCommand::VEHICLE_CMD_SET_NAV_STATE);
    EXPECT_FLOAT_EQ(command.param1, 23.0f);
    EXPECT_TRUE(std::isnan(command.param2));
    EXPECT_EQ(command.target_system, 0);
    EXPECT_EQ(command.target_component, 0);
    EXPECT_TRUE(command.from_external);
    EXPECT_EQ(command.timestamp, 123456u);
}

TEST(MissionSwitchMode, HoldsOneSecondThenRequestsTheOwnedModeAFewTimes) {
    // Nothing during the first second.
    EXPECT_FALSE(MissionSwitchMode::RequestDue(0.0, 0));
    EXPECT_FALSE(MissionSwitchMode::RequestDue(0.99, 0));
    // The first request at 1 s.
    EXPECT_TRUE(MissionSwitchMode::RequestDue(1.0, 0));
    // Repeats every 0.5 s while PX4 has not switched.
    EXPECT_FALSE(MissionSwitchMode::RequestDue(1.2, 1));
    EXPECT_TRUE(MissionSwitchMode::RequestDue(1.5, 1));
    EXPECT_TRUE(MissionSwitchMode::RequestDue(3.5, 5));
    // At most six requests; then it only holds.
    EXPECT_FALSE(MissionSwitchMode::RequestDue(10.0, MissionSwitchMode::kMaxRequests));
    EXPECT_EQ(MissionSwitchMode::kMaxRequests, 6);
    EXPECT_DOUBLE_EQ(MissionSwitchMode::kHandoverDelaySeconds, 1.0);
}
