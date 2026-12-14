#include <gtest/gtest.h>

#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <string>
#include <vector>

#include <rcutils/logging.h>
#include <rclcpp/rclcpp.hpp>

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

namespace {

std::vector<std::pair<int, std::string>> & CapturedLogs() {
    static std::vector<std::pair<int, std::string>> logs;
    return logs;
}

void CaptureLog(const rcutils_log_location_t *, int severity, const char *, rcutils_time_point_value_t,
                const char * format, va_list * args) {
    va_list copy;
    va_copy(copy, *args);
    char buffer[1024];
    std::vsnprintf(buffer, sizeof(buffer), format, copy);
    va_end(copy);
    CapturedLogs().emplace_back(severity, buffer);
}

}  // namespace

// Field 2026-12-14 10:23: the pilot flicked the switch to Mission and back
// within 0.6 s; no mission started and nothing said so.
TEST(MissionSwitchMode, LeavingDuringTheHoldIsACancelledStartThatIsLoggedAndNoted) {
    // 0.6 s into the 1 s hold: no request was due, so nothing started.
    EXPECT_FALSE(MissionSwitchMode::RequestDue(0.6, 0));
    auto cancellation = MissionSwitchMode::CancelledStart(0, false, 0.6, "reach-charge-leave-experimental");
    ASSERT_TRUE(cancellation.has_value());
    cancellation->px4_nav_state = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_POSCTL;

    const auto previous = rcutils_logging_get_output_handler();
    CapturedLogs().clear();
    rcutils_logging_set_output_handler(&CaptureLog);
    MissionSwitchMode::ReportStartCancelled(rclcpp::get_logger("mission_switch_mode_test"), *cancellation);
    rcutils_logging_set_output_handler(previous);

    ASSERT_EQ(CapturedLogs().size(), 1u);
    EXPECT_EQ(CapturedLogs()[0].first, RCUTILS_LOG_SEVERITY_WARN);
    const std::string & line = CapturedLogs()[0].second;
    EXPECT_NE(line.find("Mission start cancelled: PX4 left the mission mode after 0.6 s of the 1.0 s hold"),
              std::string::npos) << line;
    EXPECT_NE(line.find("(now Position)"), std::string::npos) << line;
    EXPECT_NE(line.find("no mission started"), std::string::npos) << line;
    EXPECT_NE(line.find("reach-charge-leave-experimental"), std::string::npos) << line;

    // The mission status carries it to the flight timeline and the GUI.
    const auto noted = iii_drone::px4::MissionStartCancellations::Process().Last();
    ASSERT_TRUE(noted.has_value());
    EXPECT_EQ(noted->mission_id, "reach-charge-leave-experimental");
    EXPECT_DOUBLE_EQ(noted->elapsed_s, 0.6);
    EXPECT_EQ(noted->px4_nav_state, px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_POSCTL);
}

TEST(MissionSwitchMode, AStartedOrRefusedMissionIsNoCancelledStart) {
    // The owned mode was requested: leaving III Mission is the mission starting.
    EXPECT_FALSE(MissionSwitchMode::CancelledStart(1, false, 1.1, "m").has_value());
    // A missing capability refused the mission: already an ERROR.
    EXPECT_FALSE(MissionSwitchMode::CancelledStart(0, true, 3.0, "m").has_value());
}

TEST(MissionSwitchMode, NamesPx4Modes) {
    EXPECT_EQ(MissionSwitchMode::Px4NavStateName(2), "Position");
    EXPECT_EQ(MissionSwitchMode::Px4NavStateName(4), "Hold");
    EXPECT_EQ(MissionSwitchMode::Px4NavStateName(24), "External 2");
    EXPECT_EQ(MissionSwitchMode::Px4NavStateName(255), "unknown");
}
