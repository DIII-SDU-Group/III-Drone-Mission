#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <px4_ros2/utils/message_version.hpp>

#include <iii_drone_mission/px4/control_mode_config.hpp>
#include <iii_drone_mission/px4/control_mode_config_guard.hpp>

using namespace std::chrono_literals;
using iii_drone::px4::ControlModeConfigCheck;
using iii_drone::px4::ControlModeConfigGuard;
using iii_drone::px4::ControlModeFlags;
using Action = ControlModeConfigCheck::Action;

namespace {

// The flags III's TrajectorySetpoint registers (all control loops, offboard).
ControlModeFlags registered() {
    ControlModeFlags flags;
    flags.offboard = true;
    flags.position = true;
    flags.velocity = true;
    flags.altitude = true;
    flags.climb_rate = true;
    flags.acceleration = true;
    flags.attitude = true;
    flags.rates = true;
    flags.allocation = true;
    return flags;
}

// What PX4 applies for an external mode whose config never arrived
// (ModeManagement's Mode::setControlModeDefaults): no offboard flag.
ControlModeFlags px4_defaults() {
    ControlModeFlags flags = registered();
    flags.offboard = false;
    return flags;
}

// PX4 Hold (nav_state 4): position control without the offboard flag.
ControlModeFlags hold() {
    ControlModeFlags flags = registered();
    flags.offboard = false;
    return flags;
}

constexpr uint8_t kCableCharging = 24;
constexpr uint8_t kLeaveCable = 25;
constexpr uint8_t kLand = 18;

}  // namespace

// Soak-5 S014 (int3, flight 2026-12-13_05-15-48Z), replayed from its bag:
// Leave Cable (nav_state 25) registered at activation 6, but PX4 never applied
// its config_control_setpoints. Cable Charging (24) ran with the offboard flag;
// at the switch to 25 (timestamp 10148164000 us) and in every cycle after it,
// PX4 published Leave Cable's flags without offboard. The switch cycle is not
// judged; the next cycle (PX4's 2 Hz republish, 0.5 s later) is: the check
// sends the control mode again, every 0.5 s while it lasts, and reports the
// restore when PX4 applies it. Leave Cable armed 2.3 s after the switch.
TEST(ControlModeConfigCheck, S014LeaveCableWithoutOffboardIsResentUntilApplied) {
    ControlModeConfigCheck check;
    check.Expect(kLeaveCable, registered());
    const auto t0 = ControlModeConfigCheck::Clock::time_point{} + 1000s;

    // Cable Charging runs with its own (correct) flags: not this mode's business.
    EXPECT_EQ(check.OnControlMode(registered(), 10148152000ULL, t0), Action::kNone);
    EXPECT_EQ(check.OnStatus(kCableCharging, 10148152000ULL, t0), Action::kNone);
    EXPECT_FALSE(check.mismatch());

    // The switch cycle: PX4 publishes the control mode before the status.
    EXPECT_EQ(check.OnControlMode(px4_defaults(), 10148164000ULL, t0 + 12ms), Action::kNone);
    EXPECT_EQ(check.OnStatus(kLeaveCable, 10148164000ULL, t0 + 12ms), Action::kNone);
    EXPECT_FALSE(check.mismatch());

    // PX4's 2 Hz republish: still without it. Each cycle's control mode is
    // judged once its cycle's status arrives; one re-send per 0.5 s.
    EXPECT_EQ(check.OnControlMode(px4_defaults(), 10148668000ULL, t0 + 516ms), Action::kNone);
    EXPECT_EQ(check.OnStatus(kLeaveCable, 10148668000ULL, t0 + 516ms), Action::kResend);
    EXPECT_TRUE(check.mismatch());
    EXPECT_EQ(check.resends(), 1);
    EXPECT_EQ(check.applied()->DescribeDifference(check.expected()), "offboard 0 (registered 1)");
    EXPECT_EQ(check.OnControlMode(px4_defaults(), 10148680000ULL, t0 + 528ms), Action::kNone);
    EXPECT_EQ(check.OnStatus(kLeaveCable, 10148680000ULL, t0 + 528ms), Action::kNone);
    EXPECT_EQ(check.OnControlMode(px4_defaults(), 10149184000ULL, t0 + 1032ms), Action::kNone);
    EXPECT_EQ(check.OnStatus(kLeaveCable, 10149184000ULL, t0 + 1032ms), Action::kResend);
    EXPECT_EQ(check.resends(), 2);

    // PX4 applies the re-sent control mode (it republishes on the change).
    EXPECT_EQ(check.OnControlMode(registered(), 10149196000ULL, t0 + 1044ms), Action::kNone);
    EXPECT_EQ(check.OnStatus(kLeaveCable, 10149196000ULL, t0 + 1044ms), Action::kRestored);
    EXPECT_FALSE(check.mismatch());
    EXPECT_EQ(check.resends(), 2);
    EXPECT_NEAR(check.episode_seconds(t0 + 1044ms), 0.528, 1e-9);
    EXPECT_EQ(check.OnControlMode(registered(), 10149688000ULL, t0 + 1540ms), Action::kNone);
    EXPECT_EQ(check.OnStatus(kLeaveCable, 10149688000ULL, t0 + 1540ms), Action::kNone);
}

// W7 n89-a (2026-12-13, env1, flight 07-27-21Z), replayed from its bag: at
// the switch from Hold to Custom Operation (28), PX4 published two
// vehicle_control_mode samples stamped with the switch, Hold's flags first
// (offboard 0, acceleration 0) and then the mode's. The switch cycle is not
// judged, so this is no mismatch.
TEST(ControlModeConfigCheck, W7TransientPreviousFlagsInTheSwitchCycleAreNotAMismatch) {
    constexpr uint8_t kCustomOperation = 28;
    ControlModeConfigCheck check;
    check.Expect(kCustomOperation, registered());
    const auto t0 = ControlModeConfigCheck::Clock::time_point{} + 1000s;
    ControlModeFlags hold_flags = hold();
    hold_flags.acceleration = false;

    EXPECT_EQ(check.OnControlMode(hold_flags, 51428000ULL, t0), Action::kNone);
    EXPECT_EQ(check.OnStatus(4, 51428000ULL, t0), Action::kNone);
    EXPECT_EQ(check.OnControlMode(hold_flags, 51608000ULL, t0 + 181ms), Action::kNone);
    EXPECT_EQ(check.OnStatus(kCustomOperation, 51608000ULL, t0 + 181ms), Action::kNone);
    EXPECT_EQ(check.OnControlMode(registered(), 51608000ULL, t0 + 181ms), Action::kNone);
    EXPECT_EQ(check.OnStatus(kCustomOperation, 51608000ULL, t0 + 182ms), Action::kNone);
    EXPECT_EQ(check.OnControlMode(registered(), 51620000ULL, t0 + 192ms), Action::kNone);
    EXPECT_EQ(check.OnStatus(kCustomOperation, 51620000ULL, t0 + 192ms), Action::kNone);
    EXPECT_FALSE(check.mismatch());
    EXPECT_EQ(check.resends(), 0);
}

// PX4 publishes the control mode before the status in each cycle, so at a
// switch out of the mode the next mode's flags arrive while the last status
// still names this mode. They are judged only with their own cycle's status
// (2026-12-13 SIM, before this rule: Land's flags reported as Reach Cable's,
// and Leave Cable's as Cable Charging's).
TEST(ControlModeConfigCheck, SwitchOutOfTheModeIsNotAMismatch) {
    constexpr uint8_t kReachCable = 26;
    ControlModeConfigCheck check;
    check.Expect(kReachCable, registered());
    const auto t0 = ControlModeConfigCheck::Clock::time_point{} + 1000s;

    EXPECT_EQ(check.OnControlMode(registered(), 7000000ULL, t0), Action::kNone);
    EXPECT_EQ(check.OnStatus(kReachCable, 7000000ULL, t0), Action::kNone);

    ControlModeFlags land = hold();
    land.acceleration = false;
    EXPECT_EQ(check.OnControlMode(land, 7012000ULL, t0 + 12ms), Action::kNone);
    EXPECT_FALSE(check.mismatch());
    EXPECT_EQ(check.OnStatus(kLand, 7012000ULL, t0 + 12ms), Action::kNone);
    EXPECT_FALSE(check.mismatch());
    EXPECT_EQ(check.resends(), 0);

    // Cable Charging -> Leave Cable with Leave Cable's control mode lost:
    // Cable Charging's check sees nothing wrong.
    ControlModeConfigCheck charging;
    charging.Expect(kCableCharging, registered());
    EXPECT_EQ(charging.OnControlMode(registered(), 9000000ULL, t0), Action::kNone);
    EXPECT_EQ(charging.OnStatus(kCableCharging, 9000000ULL, t0), Action::kNone);
    EXPECT_EQ(charging.OnControlMode(px4_defaults(), 9012000ULL, t0 + 12ms), Action::kNone);
    EXPECT_EQ(charging.OnStatus(kLeaveCable, 9012000ULL, t0 + 12ms), Action::kNone);
    EXPECT_FALSE(charging.mismatch());
    EXPECT_EQ(charging.resends(), 0);
}

// A control-mode sample from before the switch describes the previous mode
// (here PX4 Hold, without the offboard flag) and is not judged, whatever order
// the two topics arrive in.
TEST(ControlModeConfigCheck, SampleOfThePreviousModeIsNotJudged) {
    ControlModeConfigCheck check;
    check.Expect(kLeaveCable, registered());
    const auto t0 = ControlModeConfigCheck::Clock::time_point{} + 1000s;

    EXPECT_EQ(check.OnControlMode(hold(), 5000000ULL, t0), Action::kNone);
    EXPECT_EQ(check.OnStatus(4, 5000000ULL, t0), Action::kNone);
    // The switch to the mode arrives first; the last control-mode sample is a
    // cycle (10 ms) older.
    EXPECT_EQ(check.OnStatus(kLeaveCable, 5010000ULL, t0 + 10ms), Action::kNone);
    EXPECT_FALSE(check.mismatch());
    // PX4's sample of the mode, with the registered flags.
    EXPECT_EQ(check.OnControlMode(registered(), 5010000ULL, t0 + 11ms), Action::kNone);
    EXPECT_FALSE(check.mismatch());
    EXPECT_EQ(check.resends(), 0);
}

// Leaving the mode ends an episode without a restore; the next activation
// starts a new one.
TEST(ControlModeConfigCheck, LeavingTheModeEndsTheEpisode) {
    ControlModeConfigCheck check;
    check.Expect(kLeaveCable, registered());
    const auto t0 = ControlModeConfigCheck::Clock::time_point{} + 1000s;

    EXPECT_EQ(check.OnStatus(kLeaveCable, 1000ULL, t0), Action::kNone);
    EXPECT_EQ(check.OnControlMode(px4_defaults(), 1000ULL, t0), Action::kNone);  // the switch cycle
    EXPECT_EQ(check.OnControlMode(px4_defaults(), 500000ULL, t0 + 500ms), Action::kNone);
    EXPECT_EQ(check.OnStatus(kLeaveCable, 500000ULL, t0 + 500ms), Action::kResend);
    EXPECT_TRUE(check.mismatch());

    EXPECT_EQ(check.OnStatus(kLand, 2000000ULL, t0 + 2s), Action::kNone);
    EXPECT_FALSE(check.mismatch());
    // Land's own flags are not judged.
    EXPECT_EQ(check.OnControlMode(hold(), 2000000ULL, t0 + 2s), Action::kNone);
    EXPECT_EQ(check.OnControlMode(hold(), 2500000ULL, t0 + 2500ms), Action::kNone);
    EXPECT_EQ(check.OnStatus(kLand, 2500000ULL, t0 + 2500ms), Action::kNone);

    EXPECT_EQ(check.OnStatus(kLeaveCable, 3000000ULL, t0 + 3s), Action::kNone);
    EXPECT_EQ(check.OnControlMode(px4_defaults(), 3000000ULL, t0 + 3s), Action::kNone);
    EXPECT_EQ(check.OnControlMode(px4_defaults(), 3500000ULL, t0 + 3500ms), Action::kNone);
    EXPECT_EQ(check.OnStatus(kLeaveCable, 3500000ULL, t0 + 3500ms), Action::kResend);
    EXPECT_EQ(check.resends(), 1);
}

// Unregistered, or never registered: nothing is judged.
TEST(ControlModeConfigCheck, NothingIsJudgedWithoutARegistration) {
    ControlModeConfigCheck check;
    const auto t0 = ControlModeConfigCheck::Clock::time_point{} + 1000s;
    EXPECT_EQ(check.OnStatus(kLeaveCable, 1000ULL, t0), Action::kNone);
    EXPECT_EQ(check.OnControlMode(px4_defaults(), 1000ULL, t0), Action::kNone);

    check.Expect(kLeaveCable, registered());
    EXPECT_EQ(check.OnControlMode(px4_defaults(), 600000ULL, t0 + 1s), Action::kNone);
    EXPECT_EQ(check.OnStatus(kLeaveCable, 600000ULL, t0 + 1s), Action::kResend);
    check.Clear();
    EXPECT_FALSE(check.mismatch());
    EXPECT_EQ(check.OnControlMode(px4_defaults(), 1100000ULL, t0 + 2s), Action::kNone);
    EXPECT_EQ(check.OnStatus(kLeaveCable, 1100000ULL, t0 + 2s), Action::kNone);
}

TEST(ControlModeFlags, DescribesEveryDifferingFlag) {
    ControlModeFlags applied = registered();
    applied.offboard = false;
    applied.acceleration = false;
    EXPECT_EQ(applied.DescribeDifference(registered()),
              "offboard 0 (registered 1), acceleration 0 (registered 1)");
    EXPECT_EQ(registered().DescribeDifference(registered()), "");
}

class ControlModeConfigGuardTest : public ::testing::Test {
protected:
    static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
    static void TearDownTestSuite() { rclcpp::shutdown(); }
};

// The guard sends the message px4_ros2 sent at registration (source_id, the
// setpoint type's flags) while PX4 runs the mode without it, reports the
// mismatch for the arming gate, and stops once PX4 applies it.
TEST_F(ControlModeConfigGuardTest, ResendsTheRegisteredControlModeAndReportsTheMismatch) {
    auto node = std::make_shared<rclcpp::Node>("control_mode_config_guard_test");
    std::vector<px4_msgs::msg::VehicleControlMode> sent;
    auto subscription = node->create_subscription<px4_msgs::msg::VehicleControlMode>(
        "/fmu/in/config_control_setpoints" +
            px4_ros2::getMessageNameVersion<px4_msgs::msg::VehicleControlMode>(),
        10,
        [&sent](const px4_msgs::msg::VehicleControlMode::SharedPtr message) { sent.push_back(*message); });

    ControlModeConfigGuard guard(*node, "Leave Cable");
    px4_ros2::SetpointBase::Configuration config{};
    config.rates_enabled = true;
    config.attitude_enabled = true;
    config.acceleration_enabled = true;
    config.velocity_enabled = true;
    config.position_enabled = true;
    config.altitude_enabled = true;
    config.climb_rate_enabled = true;
    config.offboard_enabled = true;
    guard.Expect(kLeaveCable, config);
    EXPECT_FALSE(guard.Mismatch());

    px4_msgs::msg::VehicleStatus status{};
    status.nav_state = kLeaveCable;
    status.timestamp = 10148164000ULL;
    px4_msgs::msg::VehicleControlMode applied{};
    applied.timestamp = 10148164000ULL;
    applied.flag_control_position_enabled = true;
    applied.flag_control_velocity_enabled = true;
    applied.flag_control_altitude_enabled = true;
    applied.flag_control_climb_rate_enabled = true;
    applied.flag_control_acceleration_enabled = true;
    applied.flag_control_attitude_enabled = true;
    applied.flag_control_rates_enabled = true;
    applied.flag_control_allocation_enabled = true;
    applied.flag_control_offboard_enabled = false;

    // The switch cycle is not judged; the next one (PX4's 2 Hz republish) is.
    guard.HandleControlMode(applied);
    guard.HandleStatus(status);
    EXPECT_FALSE(guard.Mismatch());
    applied.timestamp += 504000;
    status.timestamp = applied.timestamp;
    guard.HandleControlMode(applied);
    guard.HandleStatus(status);

    std::string description;
    ASSERT_TRUE(guard.Mismatch(&description));
    EXPECT_NE(description.find("Leave Cable (nav_state 25)"), std::string::npos);
    EXPECT_NE(description.find("offboard 0 (registered 1)"), std::string::npos);

    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (sent.empty() && std::chrono::steady_clock::now() < deadline) {
        rclcpp::spin_some(node);
        std::this_thread::sleep_for(10ms);
    }
    ASSERT_EQ(sent.size(), 1u);
    EXPECT_EQ(sent[0].source_id, kLeaveCable);
    EXPECT_TRUE(sent[0].flag_control_offboard_enabled);
    EXPECT_TRUE(sent[0].flag_control_acceleration_enabled);
    EXPECT_TRUE(sent[0].flag_control_climb_rate_enabled);
    EXPECT_EQ(sent[0].timestamp, 0u);

    applied.flag_control_offboard_enabled = true;
    applied.timestamp += 12000;
    status.timestamp = applied.timestamp;
    guard.HandleControlMode(applied);
    guard.HandleStatus(status);
    EXPECT_FALSE(guard.Mismatch());

    // The mode unregistered: nothing is judged.
    guard.Clear();
    applied.flag_control_offboard_enabled = false;
    applied.timestamp += 12000;
    status.timestamp = applied.timestamp;
    guard.HandleControlMode(applied);
    guard.HandleStatus(status);
    EXPECT_FALSE(guard.Mismatch());
}

// The flags the check compares are the ones px4_ros2's fillControlMode sends
// for III's trajectory setpoint configuration (offboard and climb rate on).
TEST(ControlModeConfig, FlagsMatchTheConfigurationPx4Ros2Sends) {
    px4_msgs::msg::VehicleControlMode message{};
    px4_ros2::SetpointBase::Configuration config{};
    config.offboard_enabled = true;
    config.climb_rate_enabled = true;
    config.fillControlMode(message);
    EXPECT_EQ(ControlModeFlags::From(message), registered());
}
