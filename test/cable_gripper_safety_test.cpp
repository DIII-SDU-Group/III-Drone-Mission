// Cable landing and release safety with the magnetic gripper (2026-12-04,
// first real cable landings):
//
// R1 the close (arm) command is sent and verified before every CableLanding;
// R2 no disarm until the gripper for sure reports CLOSED, and only through a
//    normal PX4 landing (PX4 Land, PX4's land detector);
// R3 the gripper never opens before the aircraft is in flight with thrust;
// R5 never disarmed with the gripper open.
//
// The evidence rules (gripper_safety.hpp, disarm_policy.hpp) and the
// production Reach Cable and Leave Cable trees, as installed in the catalog,
// with every III node a scripted stand-in except the decision nodes under
// test.

#include <atomic>
#include <chrono>
#include <cmath>
#include <fstream>
#include <functional>
#include <regex>
#include <sstream>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include <behaviortree_cpp/bt_factory.h>
#include <rcl/time.h>
#include <rclcpp/rclcpp.hpp>

#include <iii_drone_interfaces/msg/combined_drone_awareness.hpp>
#include <iii_drone_mission/behavior/action_nodes/gripper_command_action_node.hpp>
#include <iii_drone_mission/behavior/behavior_node_registry.hpp>
#include <iii_drone_mission/behavior/condition_nodes/maneuver_action_status_nodes.hpp>
#include <iii_drone_mission/behavior/condition_nodes/verify_gripper_closed_condition_node.hpp>
#include <magnetic_charger_gripper_interfaces/msg/gripper_status.hpp>
#include <iii_drone_mission/behavior/gripper_safety.hpp>
#include <iii_drone_mission/behavior/gripper_safety_nodes.hpp>
#include <iii_drone_mission/mission/fault_injector.hpp>
#include <iii_drone_mission/mission/mission_catalog.hpp>
#include <iii_drone_mission/mission/mission_specification.hpp>
#include <iii_drone_mission/px4/mode_executors/disarm_policy.hpp>
#include <iii_drone_mission/px4/mode_executors/cable_land_policy.hpp>
#include "ros_test_isolation.hpp"

using namespace std::chrono_literals;
namespace safety = iii_drone::behavior::gripper_safety;
using iii_drone::mission::FaultInjector;
using iii_drone::mission::FaultKind;
using iii_drone::mission::FaultSpec;
using px4_msgs::msg::VehicleLandDetected;
using px4_msgs::msg::VehicleLocalPositionSetpoint;
using px4_msgs::msg::VehicleStatus;

namespace
{

rclcpp::Time T(double seconds)
{
    return rclcpp::Time(static_cast<int64_t>(seconds * 1e9), RCL_ROS_TIME);
}

VehicleLandDetected Land(bool landed, bool maybe_landed = false, bool ground_contact = false)
{
    VehicleLandDetected message;
    message.landed = landed;
    message.maybe_landed = maybe_landed;
    message.ground_contact = ground_contact;
    return message;
}

VehicleLocalPositionSetpoint Thrust(double up, double acceleration_up = 0.0)
{
    VehicleLocalPositionSetpoint message;
    message.thrust = {0.0f, 0.0f, static_cast<float>(-up)};
    message.acceleration = {0.0f, 0.0f, static_cast<float>(-acceleration_up)};
    return message;
}

// Armed and taken off `since_takeoff_s` before the sample (PX4 microseconds).
VehicleStatus Status(bool armed, double since_takeoff_s)
{
    VehicleStatus message;
    message.timestamp = 100'000'000;
    message.arming_state = armed ? VehicleStatus::ARMING_STATE_ARMED : VehicleStatus::ARMING_STATE_DISARMED;
    if (armed) {
        message.armed_time = message.timestamp - static_cast<uint64_t>(since_takeoff_s * 1e6);
        message.takeoff_time = message.armed_time;
    }
    return message;
}

// In flight, armed 10 s ago, thrust 0.6, measured hover 0.5, at t = 100 s.
safety::Px4FlightEvidence Flying()
{
    safety::Px4FlightEvidence evidence;
    evidence.land = safety::Timed<VehicleLandDetected>{Land(false), T(100.0)};
    evidence.setpoint = safety::Timed<VehicleLocalPositionSetpoint>{Thrust(0.6, 1.5), T(100.0)};
    evidence.status = safety::Timed<VehicleStatus>{Status(true, 10.0), T(100.0)};
    evidence.measured_hover_thrust = 0.5;
    return evidence;
}

}  // namespace

/*****************************************************************************/
// Evidence rules
/*****************************************************************************/

// R2 with the CLOSED window (cable_latch_use_closed_window): latched is a
// confirmed run of fresh CLOSED frames from the 1 Hz board (2026-12-08: one
// CLOSED frame was taken as a latch and PX4 Land followed).
TEST(GripperBoardHistory, LatchedOnlyOnAConfirmedRunOfFreshClosedFrames)
{
    safety::LatchCriteria criteria;
    criteria.use_window = true;
    criteria.min_frames = 3;
    criteria.min_span_s = 2.0;
    safety::GripperBoardHistory history(criteria);
    EXPECT_FALSE(history.Latched(T(10.0)));
    history.OnFrame(true, T(10.0));
    EXPECT_FALSE(history.Latched(T(10.0))) << "one frame";
    history.OnFrame(true, T(11.0));
    EXPECT_FALSE(history.Latched(T(11.0))) << "two frames over 1 s";
    history.OnFrame(true, T(12.0));
    EXPECT_TRUE(history.Latched(T(12.0)));
    EXPECT_TRUE(history.LatchHeld(T(14.5)));
    EXPECT_FALSE(history.Latched(T(14.6))) << "stale";
    EXPECT_TRUE(history.LostAfterConfirmation(T(14.6)));
    history.OnFrame(false, T(15.0));
    EXPECT_FALSE(history.Latched(T(15.0)));
    for (double t = 16.0; t <= 20.0; t += 1.0) history.OnFrame(true, T(t));
    EXPECT_TRUE(history.Latched(T(20.0))) << "a new confirmed run";
    EXPECT_FALSE(history.LatchHeld(T(20.0))) << "but a confirmed latch was lost before: never held";
}

// The 15:23 flicker (CLOSED, OPEN, CLOSED, OPEN) and the 15:27 run (three
// CLOSED frames over 2 s, then OPEN) are no latch with the window (4 over
// 2.5 s).
TEST(GripperBoardHistory, TheTwentySixteenTwelveEightFalseLatchesAreNoLatch)
{
    safety::LatchCriteria window;
    window.use_window = true;
    safety::GripperBoardHistory run1{window};
    const bool pattern1[] = {false, false, false, true, false, true, false, false};
    for (int i = 0; i < 8; ++i) {
        run1.OnFrame(pattern1[i], T(10.0 + i));
        EXPECT_FALSE(run1.Latched(T(10.0 + i))) << i;
    }
    safety::GripperBoardHistory run2{window};
    const bool pattern2[] = {false, true, true, true, false, false};
    for (int i = 0; i < 6; ++i) {
        run2.OnFrame(pattern2[i], T(10.0 + i));
        EXPECT_FALSE(run2.Latched(T(10.0 + i))) << i;
    }
}

// The default rule (cable landing rework 2026-12-11, the same as Core's
// GripperEvidence): the first fresh CLOSED frame is a latch, every OPEN
// after it (or a silent board) a loss. The W9 flickers 1010 and 1110: a
// latch at every CLOSED, a loss at every OPEN.
TEST(GripperBoardHistory, WithoutTheWindowTheFirstClosedFrameIsALatch)
{
    for (const auto & pattern : {std::vector<bool>{true, false, true, false},
                                 std::vector<bool>{true, true, true, false, true, true, true, false}}) {
        safety::GripperBoardHistory history{safety::LatchCriteria{}};
        std::uint64_t losses = 0;
        for (std::size_t i = 0; i < pattern.size(); ++i) {
            const double t = 10.0 + static_cast<double>(i);
            history.OnFrame(pattern[i], T(t));
            EXPECT_EQ(history.Latched(T(t)), pattern[i]) << i;
            if (i > 0 && pattern[i - 1] && !pattern[i]) ++losses;
            EXPECT_EQ(history.Losses(), losses) << i;
        }
    }
    safety::GripperBoardHistory held{safety::LatchCriteria{}};
    held.OnFrame(true, T(10.0));
    EXPECT_TRUE(held.LatchHeld(T(12.5)));
    EXPECT_FALSE(held.Latched(T(12.6))) << "stale";
}

// A default-constructed history judges each CLOSED run by the process
// criteria current when the run begins (the runtime-editable
// cable_latch_use_closed_window and window), read through the executor's
// source; a run keeps the rule it began with.
TEST(GripperBoardHistory, TheProcessRuleIsReadWhenACLOSEDRunBegins)
{
    safety::LatchCriteria current;
    int reads = 0;
    safety::SetProcessLatchCriteriaSource([&current, &reads]() { ++reads; return current; });
    safety::GripperBoardHistory history;
    const int reads_at_start = reads;
    history.OnFrame(true, T(10.0));
    EXPECT_EQ(reads, reads_at_start + 1);
    EXPECT_TRUE(history.Latched(T(10.0)));
    current.use_window = true;
    history.OnFrame(true, T(11.0));
    EXPECT_EQ(reads, reads_at_start + 1) << "read only when a run begins";
    EXPECT_TRUE(history.Latched(T(11.0)));
    history.OnFrame(false, T(12.0));
    history.OnFrame(true, T(13.0));
    EXPECT_FALSE(history.Latched(T(13.0))) << "the next run needs the window";
    for (double t = 14.0; t <= 16.0; t += 1.0) history.OnFrame(true, T(t));
    EXPECT_TRUE(history.Latched(T(16.0)));
    // An explicit history keeps its own criteria.
    safety::GripperBoardHistory fixed{safety::LatchCriteria{}};
    fixed.OnFrame(true, T(20.0));
    EXPECT_TRUE(fixed.Latched(T(20.0)));
    safety::SetProcessLatchCriteria(safety::LatchCriteria{});
}

// The release decision's OPEN: the last frame fresh and OPEN (an OPEN is
// always real); a CLOSED or a stale frame is not.
TEST(GripperBoardHistory, AnOpenFrameIsFreshForTwoAndAHalfBoardPeriods)
{
    safety::GripperBoardHistory history{safety::LatchCriteria{}};
    EXPECT_FALSE(history.OpenFrameFresh(T(10.0))) << "no frame";
    history.OnFrame(false, T(10.0));
    EXPECT_TRUE(history.OpenFrameFresh(T(10.0)));
    EXPECT_TRUE(history.OpenFrameFresh(T(12.5)));
    EXPECT_FALSE(history.OpenFrameFresh(T(12.6))) << "stale";
    history.OnFrame(true, T(13.0));
    EXPECT_FALSE(history.OpenFrameFresh(T(13.0)));
    history.OnFrame(false, T(14.0));
    EXPECT_TRUE(history.OpenFrameFresh(T(14.0))) << "one OPEN frame is enough";
}

// R1: only a fresh commanded CLOSE (not a single, possibly durable, sample).
TEST(GripperCommanded, CloseVerifiedOnlyFromAFreshRepublishedSample)
{
    safety::GripperCommandState close;
    close.command = safety::GripperCommandState::COMMAND_CLOSE;
    const auto CLOSE = safety::GripperCommandState::COMMAND_CLOSE;
    EXPECT_NE(safety::CommandedRefusal(false, close, T(0), 0, T(1), CLOSE), "");
    EXPECT_NE(safety::CommandedRefusal(true, close, T(10.0), 1, T(10.0), CLOSE), "") << "single sample";
    EXPECT_EQ(safety::CommandedRefusal(true, close, T(10.0), 2, T(12.5), CLOSE), "");
    EXPECT_NE(safety::CommandedRefusal(true, close, T(10.0), 5, T(12.6), CLOSE), "") << "stale";

    safety::GripperCommandState open;
    open.command = safety::GripperCommandState::COMMAND_OPEN;
    EXPECT_NE(safety::CommandedRefusal(true, open, T(10.0), 5, T(10.0), CLOSE).find("OPEN"), std::string::npos);
    safety::GripperCommandState unknown;
    EXPECT_NE(safety::CommandedRefusal(true, unknown, T(10.0), 5, T(10.0), CLOSE).find("UNKNOWN"), std::string::npos);
}

// R1 for the custom-operation cable_landing: commanded CLOSE and a fresh
// board frame, else refused with the reason.
TEST(CustomOperationCableLanding, NeedsTheGripperArmedAndAFreshBoardStatus)
{
    safety::GripperCommandState close;
    close.command = safety::GripperCommandState::COMMAND_CLOSE;
    safety::GripperCommandState open;
    open.command = safety::GripperCommandState::COMMAND_OPEN;
    safety::GripperBoardHistory board;
    board.OnFrame(false, T(10.0));

    EXPECT_EQ(safety::CableLandingRefusal(true, close, T(10.0), 3, board, T(10.5)), "");
    EXPECT_NE(
        safety::CableLandingRefusal(true, open, T(10.0), 3, board, T(10.5)).find("close (arm) the gripper first"),
        std::string::npos);
    EXPECT_NE(safety::CableLandingRefusal(false, close, T(10.0), 0, board, T(10.5)), "");
    EXPECT_NE(
        safety::CableLandingRefusal(true, close, T(12.9), 3, board, T(13.0)).find("no fresh gripper status"),
        std::string::npos);
    EXPECT_NE(safety::CableLandingRefusal(true, close, T(10.0), 3, safety::GripperBoardHistory(), T(10.5)), "");
}

// R3: the release gate.
TEST(CableReleaseGate, OpensOnlyArmedAirborneWithThrustPastLockdown)
{
    EXPECT_EQ(safety::ReleaseGateRefusal(Flying(), T(100.0)), "");

    auto disarmed = Flying();
    disarmed.status->message = Status(false, 0.0);
    EXPECT_NE(safety::ReleaseGateRefusal(disarmed, T(100.0)), "");

    for (const auto & land : {Land(true), Land(false, true), Land(false, false, true)}) {
        auto landed = Flying();
        landed.land->message = land;
        EXPECT_NE(safety::ReleaseGateRefusal(landed, T(100.0)), "");
    }
    auto falling = Flying();
    falling.land->message.freefall = true;
    EXPECT_NE(safety::ReleaseGateRefusal(falling, T(100.0)), "");

    // Thrust below 0.8 x the measured hover thrust (0.4), not 0.1.
    auto weak = Flying();
    weak.setpoint->message = Thrust(0.39);
    EXPECT_NE(safety::ReleaseGateRefusal(weak, T(100.0)).find("below"), std::string::npos);
    weak.setpoint->message = Thrust(0.41);
    EXPECT_EQ(safety::ReleaseGateRefusal(weak, T(100.0)), "");

    // Without a measurement: PX4's assumed hover thrust, thrust / (1 + a/g).
    auto unmeasured = Flying();
    unmeasured.measured_hover_thrust = std::nan("");
    unmeasured.setpoint->message = Thrust(0.65, 9.80665 * 0.3);  // PX4 hover 0.5
    EXPECT_EQ(safety::ReleaseGateRefusal(unmeasured, T(100.0)), "");
    unmeasured.setpoint->message = Thrust(0.0, 0.0);
    EXPECT_NE(safety::ReleaseGateRefusal(unmeasured, T(100.0)), "") << "no hover thrust known";

    // Within PX4's lockdown and spool-up after takeoff (3 + 1 + 1 s).
    auto fresh_takeoff = Flying();
    fresh_takeoff.status->message = Status(true, 4.5);
    EXPECT_NE(safety::ReleaseGateRefusal(fresh_takeoff, T(100.0)).find("lockdown"), std::string::npos);
    EXPECT_EQ(safety::ReleaseGateRefusal(fresh_takeoff, T(100.6)).find("lockdown"), std::string::npos);

    // Stale evidence is never in flight.
    EXPECT_NE(safety::ReleaseGateRefusal(Flying(), T(103.0)), "");
    auto stale_thrust = Flying();
    stale_thrust.land->receive_time = T(101.5);
    stale_thrust.status->receive_time = T(101.5);
    EXPECT_NE(safety::ReleaseGateRefusal(stale_thrust, T(101.5)), "") << "thrust sample 1.5 s old";
    safety::Px4FlightEvidence none;
    EXPECT_NE(safety::ReleaseGateRefusal(none, T(100.0)), "");
}

// Field 2026-12-14: on the conductor PX4 reports maybe_landed /
// ground_contact for seconds after takeoff; without require_airborne only
// landed and freefall refuse, and the takeoff floor is configurable.
TEST(CableReleaseGate, WithoutRequireAirborneOnlyLandedRefuses)
{
    auto contact = Flying();
    contact.land->message = Land(false, true);
    EXPECT_NE(safety::ReleaseGateRefusal(contact, T(100.0)), "");
    EXPECT_EQ(safety::ReleaseGateRefusal(contact, T(100.0), safety::kReleaseHoverThrustFraction,
        safety::kMinTimeSinceTakeoffS, false), "");
    contact.land->message = Land(false, false, true);
    EXPECT_EQ(safety::ReleaseGateRefusal(contact, T(100.0), safety::kReleaseHoverThrustFraction,
        safety::kMinTimeSinceTakeoffS, false), "");
    EXPECT_EQ(safety::ReleaseGuardViolation(contact, T(100.0), safety::kReleaseHoverThrustFraction, false), "");
    auto landed = Flying();
    landed.land->message = Land(true);
    EXPECT_NE(safety::ReleaseGateRefusal(landed, T(100.0), safety::kReleaseHoverThrustFraction,
        safety::kMinTimeSinceTakeoffS, false), "");
    EXPECT_NE(safety::ReleaseGuardViolation(landed, T(100.0), safety::kReleaseHoverThrustFraction, false), "");

    auto fresh_takeoff = Flying();
    fresh_takeoff.status->message = Status(true, 4.5);
    EXPECT_NE(safety::ReleaseGateRefusal(fresh_takeoff, T(100.0)), "");
    EXPECT_EQ(safety::ReleaseGateRefusal(fresh_takeoff, T(100.0), safety::kReleaseHoverThrustFraction, 1.0, false), "");
}

TEST(CableReleaseGuard, ViolatedByLandedDisarmedOrAThrustDrop)
{
    EXPECT_EQ(safety::ReleaseGuardViolation(Flying(), T(100.0)), "");
    auto landed = Flying();
    landed.land->message = Land(false, true);
    EXPECT_NE(safety::ReleaseGuardViolation(landed, T(100.0)), "");
    auto drop = Flying();
    drop.setpoint->message = Thrust(0.3);
    EXPECT_NE(safety::ReleaseGuardViolation(drop, T(100.0)), "");
    auto disarmed = Flying();
    disarmed.status->message = Status(false, 0.0);
    EXPECT_NE(safety::ReleaseGuardViolation(disarmed, T(100.0)), "");
    EXPECT_NE(safety::ReleaseGuardViolation(Flying(), T(103.0)), "") << "stale";
}

// R2/R5: the executor's disarm matrix.
TEST(DisarmPolicy, OnlyANonForcedDisarmLandedAndLatchedOrOnTheGround)
{
    using iii_drone::adapters::DRONE_LOCATION_IN_FLIGHT;
    using iii_drone::adapters::DRONE_LOCATION_ON_CABLE;
    using iii_drone::adapters::DRONE_LOCATION_ON_GROUND;
    using iii_drone::adapters::DRONE_LOCATION_UNKNOWN;
    using iii_drone::px4::DisarmEvidence;
    using iii_drone::px4::DisarmRefusal;

    DisarmEvidence latched_on_cable;
    latched_on_cable.executor_active = true;
    latched_on_cable.armed = true;
    latched_on_cable.drone_location = DRONE_LOCATION_ON_CABLE;
    latched_on_cable.gripper_latched = true;
    latched_on_cable.px4_landed_or_maybe_landed = true;
    EXPECT_EQ(DisarmRefusal(latched_on_cable), "");

    auto forced = latched_on_cable;
    forced.force_requested = true;
    EXPECT_NE(DisarmRefusal(forced).find("forced"), std::string::npos);

    auto open_on_cable = latched_on_cable;
    open_on_cable.gripper_latched = false;
    EXPECT_NE(DisarmRefusal(open_on_cable), "") << "geometric on-cable with the gripper open";

    auto in_flight = latched_on_cable;
    in_flight.drone_location = DRONE_LOCATION_IN_FLIGHT;
    in_flight.gripper_latched = false;
    EXPECT_NE(DisarmRefusal(in_flight), "");

    auto not_landed = latched_on_cable;
    not_landed.px4_landed_or_maybe_landed = false;
    EXPECT_NE(DisarmRefusal(not_landed), "");
    auto no_land_sample = latched_on_cable;
    no_land_sample.px4_landed_or_maybe_landed.reset();
    EXPECT_NE(DisarmRefusal(no_land_sample), "");

    auto on_ground = latched_on_cable;
    on_ground.drone_location = DRONE_LOCATION_ON_GROUND;
    on_ground.gripper_latched = false;
    EXPECT_EQ(DisarmRefusal(on_ground), "");

    auto unknown = latched_on_cable;
    unknown.drone_location = DRONE_LOCATION_UNKNOWN;
    EXPECT_NE(DisarmRefusal(unknown), "");
    auto no_awareness = latched_on_cable;
    no_awareness.drone_location.reset();
    EXPECT_NE(DisarmRefusal(no_awareness), "");

    auto disarmed = latched_on_cable;
    disarmed.armed = false;
    EXPECT_NE(DisarmRefusal(disarmed), "");
    auto inactive = latched_on_cable;
    inactive.executor_active = false;
    EXPECT_NE(DisarmRefusal(inactive), "");
}

/*****************************************************************************/
// Production trees with stand-ins
/*****************************************************************************/

namespace
{

struct NodeScript
{
    std::map<std::string, int> ticks;
    std::vector<std::string> order;
    std::map<std::string, std::function<BT::NodeStatus(int)>> outcome;
    std::vector<bool> disarm_forced;
    // /behavior/cable_landing_max_attempts, read by the real CableLandingAttempts.
    int max_attempts = 3;
};

// A Configuration whose parameters the test sets (read at each use).
iii_drone::configuration::Configuration::SharedPtr TestConfiguration(
    const std::string & name, const std::function<rclcpp::Parameter(const std::string &)> & getter,
    const std::vector<std::pair<std::string, rclcpp::ParameterType>> & entries)
{
    std::vector<iii_drone::configuration::configuration_entry_t> configuration_entries;
    for (const auto & [parameter, type] : entries) configuration_entries.emplace_back(parameter, type);
    return std::make_shared<iii_drone::configuration::Configuration>(name, configuration_entries, getter);
}

rclcpp::Node::SharedPtr AttemptsNode()
{
    static std::atomic<int> count{0};
    return std::make_shared<rclcpp::Node>("cable_landing_attempts_test_" + std::to_string(count++));
}

class ScriptedNode : public BT::SyncActionNode
{
public:
    ScriptedNode(const std::string & name, const BT::NodeConfig & config, NodeScript * script, std::string id)
    : BT::SyncActionNode(name, config), script_(script), id_(std::move(id)) {}

    BT::NodeStatus tick() override
    {
        const int count = ++script_->ticks[name()];
        script_->order.push_back(name());
        if (id_ == "ModeExecutorAction") {
            int request = 0;
            (void)getInput("action_request_type", request);
            if (request == 4) {
                bool forced = false;
                (void)getInput("force_disarm", forced);
                script_->disarm_forced.push_back(forced);
            }
        }
        const auto found = script_->outcome.find(name());
        const BT::NodeStatus status =
            found == script_->outcome.end() ? BT::NodeStatus::SUCCESS : found->second(count);
        if ((id_ == "CableTakeoff" || id_ == "CableLanding") && config().output_ports.count("terminal_state")) {
            setOutput("terminal_state", std::string(status == BT::NodeStatus::SUCCESS ? "SUCCEEDED" : "GOAL_REJECTED_BY_SERVER"));
        }
        return status;
    }

private:
    NodeScript * script_;
    std::string id_;
};

class PassThroughDecorator : public BT::DecoratorNode
{
public:
    PassThroughDecorator(const std::string & name, const BT::NodeConfig & config)
    : BT::DecoratorNode(name, config) {}

    BT::NodeStatus tick() override
    {
        setStatus(BT::NodeStatus::RUNNING);
        const BT::NodeStatus status = child_node_->executeTick();
        if (status != BT::NodeStatus::RUNNING) {
            resetChild();
        }
        return status;
    }
};

class InstantSuccess : public BT::SyncActionNode
{
public:
    InstantSuccess(const std::string & name, const BT::NodeConfig & config) : BT::SyncActionNode(name, config) {}
    BT::NodeStatus tick() override { return BT::NodeStatus::SUCCESS; }
};

class InstantDelay : public PassThroughDecorator
{
public:
    using PassThroughDecorator::PassThroughDecorator;
    static BT::PortsList providedPorts() { return {BT::InputPort<unsigned>("delay_msec")}; }
};

class InstantSleep : public InstantSuccess
{
public:
    using InstantSuccess::InstantSuccess;
    static BT::PortsList providedPorts() { return {BT::InputPort<unsigned>("msec")}; }
};

// Delay and Sleep without waiting, so retries run at test speed: the tree
// text uses stand-ins for the two timed built-ins (which cannot be
// unregistered).
std::string WithoutTimedBuiltins(std::string xml)
{
    const std::vector<std::pair<std::regex, std::string>> replacements = {
        {std::regex("ID=\"Delay\""), "ID=\"InstantDelay\""},
        {std::regex("<Delay([ >])"), "<InstantDelay$1"},
        {std::regex("</Delay>"), "</InstantDelay>"},
        {std::regex("ID=\"Sleep\""), "ID=\"InstantSleep\""},
        {std::regex("<Sleep([ >/])"), "<InstantSleep$1"},
    };
    for (const auto & [pattern, replacement] : replacements) {
        xml = std::regex_replace(xml, pattern, replacement);
    }
    return xml;
}

void RegisterInstantBuiltins(BT::BehaviorTreeFactory & factory)
{
    factory.registerNodeType<InstantDelay>("InstantDelay");
    factory.registerNodeType<InstantSleep>("InstantSleep");
}

const char * kMission = "reach-charge-leave-experimental";

void RegisterStandIns(
    BT::BehaviorTreeFactory & factory,
    NodeScript & script,
    const rclcpp::Node::SharedPtr & guard_node = nullptr,
    const rclcpp::Node::SharedPtr & gripper_node = nullptr,
    const rclcpp::Node::SharedPtr & verify_node = nullptr)
{
    RegisterInstantBuiltins(factory);
    for (const auto & manifest : iii_drone::behavior::CustomBehaviorNodeManifests()) {
        const auto id = manifest.registration_ID;
        if (id == "StringEquals") {
            factory.registerNodeType<iii_drone::behavior::StringEqualsConditionNode>("StringEquals");
        } else if (id == "CableLandingAttempts") {
            auto configuration = TestConfiguration(
                "cable_landing_attempts_decorator",
                [&script](const std::string & name) { return rclcpp::Parameter(name, script.max_attempts); },
                {{iii_drone::behavior::CableLandingAttemptsDecorator::kMaxAttemptsParameter,
                  rclcpp::ParameterType::PARAMETER_INTEGER}});
            factory.registerNodeType<iii_drone::behavior::CableLandingAttemptsDecorator>(
                "CableLandingAttempts", AttemptsNode(), configuration);
        } else if (id == "RetryUntilSuccessfulOnAborted") {
            factory.registerNodeType<iii_drone::behavior::RetryUntilSuccessfulOnAbortedDecorator>(
                "RetryUntilSuccessfulOnAborted");
        } else if (id == "GuardCableRelease" && guard_node) {
            factory.registerNodeType<iii_drone::behavior::GuardCableReleaseDecorator>("GuardCableRelease", guard_node);
        } else if (id == "VerifyGripperClosed" && verify_node) {
            BT::RosNodeParams params;
            params.nh = verify_node;
            params.default_port_value = "/payload/charger_gripper/gripper_status";
            factory.registerNodeType<iii_drone::behavior::VerifyGripperClosedConditionNode>(
                "VerifyGripperClosed", params);
        } else if (id == "VerifyGripperCommanded" && gripper_node) {
            factory.registerNodeType<iii_drone::behavior::VerifyGripperCommandedConditionNode>(
                "VerifyGripperCommanded", gripper_node);
        } else if (id == "GripperCommand" && gripper_node) {
            BT::RosNodeParams params(gripper_node, "/cable_gripper_safety_test/no_gripper_command_server");
            params.server_timeout = 100ms;
            params.wait_for_server_timeout = 100ms;
            factory.registerNodeType<iii_drone::behavior::GripperCommandActionNode>("GripperCommand", params);
        } else if (manifest.type == BT::NodeType::ACTION || manifest.type == BT::NodeType::CONDITION) {
            factory.registerBuilder(manifest, [&script, id](const std::string & name, const BT::NodeConfig & config) {
                return std::make_unique<ScriptedNode>(name, config, &script, id);
            });
        } else if (manifest.type == BT::NodeType::DECORATOR) {
            factory.registerBuilder(manifest, [](const std::string & name, const BT::NodeConfig & config) {
                return std::make_unique<PassThroughDecorator>(name, config);
            });
        }
    }
}

BT::Tree TreeFromXml(BT::BehaviorTreeFactory & factory, const std::string & xml, const std::string & tree_id)
{
    factory.registerBehaviorTreeFromText(WithoutTimedBuiltins(xml));
    auto blackboard = BT::Blackboard::create();
    blackboard->set("target_cable_id", 1);
    return factory.createTree(tree_id, blackboard);
}

BT::Tree ProductionTree(
    BT::BehaviorTreeFactory & factory,
    NodeScript & script,
    const std::string & mode_key,
    const std::string & tree_id,
    const rclcpp::Node::SharedPtr & guard_node = nullptr,
    const rclcpp::Node::SharedPtr & gripper_node = nullptr,
    const rclcpp::Node::SharedPtr & verify_node = nullptr)
{
    RegisterStandIns(factory, script, guard_node, gripper_node, verify_node);
    const auto catalog = iii_drone::mission::MissionCatalog::LoadInstalled();
    const iii_drone::mission::MissionSpecification specification(
        catalog, catalog->entryForProfile(kMission, "real"), nullptr);
    std::ifstream file(specification.GetMissionSpecificationEntry(mode_key).behavior_tree_xml_file);
    std::stringstream xml;
    xml << file.rdbuf();
    return TreeFromXml(factory, xml.str(), tree_id);
}

// A tree of this package's sources that no installed mission uses.
BT::Tree SourceTree(
    BT::BehaviorTreeFactory & factory, NodeScript & script, const std::string & relative_path,
    const std::string & tree_id)
{
    RegisterStandIns(factory, script);
    std::ifstream file(std::string(III_MISSION_SOURCE_DIR) + "/" + relative_path);
    std::stringstream xml;
    xml << file.rdbuf();
    return TreeFromXml(factory, xml.str(), tree_id);
}

BT::NodeStatus Fails(int) { return BT::NodeStatus::FAILURE; }

std::size_t Position(const NodeScript & script, const std::string & name)
{
    for (std::size_t i = 0; i < script.order.size(); ++i) {
        if (script.order[i] == name) return i;
    }
    return std::string::npos;
}

class TreeSafety : public ::testing::Test
{
protected:
    void SetUp() override
    {
        if (!rclcpp::ok()) {
            iii_drone_test::IsolatedInit();
        }
        Reset();
    }
    void TearDown() override { Reset(); }
    static void Reset()
    {
        FaultInjector::Instance().SetPermittedMission("");
        FaultInjector::Instance().ClearAll();
    }
};

}  // namespace

// The last position of name in the order, npos when never ticked.
std::size_t LastPosition(const NodeScript & script, const std::string & name)
{
    for (std::size_t i = script.order.size(); i > 0; --i) {
        if (script.order[i - 1] == name) return i - 1;
    }
    return std::string::npos;
}

// F (spec 2026-12-11): after a successful CableLanding straight to PX4 Land
// (no awareness sleep, no HoverOnCable, no 1 s sleep, no latched check
// before the Land; the mode executor's Land gate checks the held latch),
// then PX4's own disarm (no disarm from the mission), then the outcome check.
TEST_F(TreeSafety, ReachCableSuccessfulLandingGoesStraightToLand)
{
    BT::BehaviorTreeFactory factory;
    NodeScript script;
    auto tree = ProductionTree(factory, script, "reach_cable", "ReachCableCore");
    EXPECT_EQ(tree.tickWhileRunning(1ms), BT::NodeStatus::SUCCESS);

    EXPECT_EQ(script.ticks["cable_landing"], 1);
    EXPECT_EQ(script.ticks["land"], 1);
    EXPECT_LT(Position(script, "gripper_command_close"), Position(script, "verify_gripper_close_commanded"));
    EXPECT_EQ(Position(script, "verify_gripper_close_commanded") + 1, Position(script, "cable_landing"));
    // Only the mapper freeze (a service call) lies between the landing and the Land.
    EXPECT_EQ(Position(script, "cable_landing") + 1, Position(script, "pl_mapper_command_freeze"));
    EXPECT_EQ(Position(script, "pl_mapper_command_freeze") + 1, Position(script, "land"));
    EXPECT_EQ(Position(script, "land") + 1, Position(script, "verify_disarmed"));
    EXPECT_LT(Position(script, "verify_disarmed"), Position(script, "verify_gripper_latched_after_disarm"));
    for (const char * removed : {"wait_for_on_cable_awareness", "hover_on_cable", "sleep",
                                 "verify_gripper_latched_before_land", "disarm_on_cable"}) {
        EXPECT_EQ(script.ticks[removed], 0) << removed;
    }
    EXPECT_TRUE(script.disarm_forced.empty()) << "the mission never sends a disarm";
    EXPECT_EQ(script.ticks["release_decision_after_failed_cable_landing"], 0);
    EXPECT_EQ(script.ticks["return_to_staging_under_cable"], 0);
}

// PX4's own disarm is awaited without a deadline: the mission sends none.
TEST_F(TreeSafety, ReachCableWaitsForPx4sOwnDisarmWithoutADeadline)
{
    BT::BehaviorTreeFactory factory;
    NodeScript script;
    script.outcome["verify_disarmed"] = [](int count) {
        return count > 500 ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    };
    auto tree = ProductionTree(factory, script, "reach_cable", "ReachCableCore");
    EXPECT_EQ(tree.tickWhileRunning(1ms), BT::NodeStatus::SUCCESS);
    EXPECT_EQ(script.ticks["verify_disarmed"], 501);
    EXPECT_TRUE(script.disarm_forced.empty());
    EXPECT_EQ(script.ticks["verify_gripper_latched_after_disarm"], 1);
}

// The outcome check after PX4's disarm: not latched (the vehicle came down
// to the ground) fails the mode instead of handing over to Cable Charging.
TEST_F(TreeSafety, ReachCableGripperLostDuringLandFailsAfterPx4sDisarm)
{
    BT::BehaviorTreeFactory factory;
    NodeScript script;
    script.outcome["verify_disarmed"] = [](int count) {
        return count >= 3 ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    };
    script.outcome["verify_gripper_latched_after_disarm"] = Fails;
    auto tree = ProductionTree(factory, script, "reach_cable", "ReachCableCore");
    EXPECT_EQ(tree.tickWhileRunning(1ms), BT::NodeStatus::FAILURE);
    EXPECT_EQ(script.ticks["land"], 1);
    EXPECT_EQ(script.ticks["verify_gripper_latched_after_disarm"], 30);
    EXPECT_TRUE(script.disarm_forced.empty());
}

// G: a failed CableLanding, the release decision lets the gripper open (the
// board reports OPEN, or own-thrust hover confirmed), FlyToObject back to the
// staging position (never CableTakeoff), a verified CLOSE (R1), a new
// CableLanding; this one succeeds and lands.
TEST_F(TreeSafety, ReachCableFailedLandingReleasesReturnsToStagingAndLandsAgain)
{
    BT::BehaviorTreeFactory factory;
    NodeScript script;
    script.outcome["cable_landing"] = [](int count) {
        return count == 1 ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
    };
    auto tree = ProductionTree(factory, script, "reach_cable", "ReachCableCore");
    EXPECT_EQ(tree.tickWhileRunning(1ms), BT::NodeStatus::SUCCESS);

    EXPECT_EQ(script.ticks["cable_landing"], 2);
    EXPECT_EQ(script.ticks["land"], 1);
    EXPECT_EQ(script.ticks["fly_to_cable"], 1) << "the approach runs once";
    EXPECT_EQ(script.ticks["hover_by_cable"], 1);
    EXPECT_EQ(script.ticks["return_to_staging_under_cable"], 1);
    EXPECT_EQ(script.ticks["release_decision_after_failed_cable_landing"], 1);
    EXPECT_EQ(script.ticks["gripper_command_open_after_failed_cable_landing"], 1);
    EXPECT_EQ(script.ticks["gripper_command_close"], 2);
    EXPECT_EQ(script.ticks["cable_takeoff_retry"], 0);
    EXPECT_EQ(Position(script, "cable_landing") + 1, Position(script, "release_decision_after_failed_cable_landing"));
    EXPECT_EQ(Position(script, "release_decision_after_failed_cable_landing") + 1,
              Position(script, "gripper_command_open_after_failed_cable_landing"));
    EXPECT_EQ(Position(script, "gripper_command_open_after_failed_cable_landing") + 1,
              Position(script, "wait_release_confirmed_after_failed_cable_landing"));
    EXPECT_EQ(Position(script, "wait_release_confirmed_after_failed_cable_landing") + 1,
              Position(script, "return_to_staging_under_cable"));
    EXPECT_EQ(Position(script, "return_to_staging_under_cable") + 1, LastPosition(script, "gripper_command_close"));
    EXPECT_EQ(LastPosition(script, "verify_gripper_close_commanded") + 1, LastPosition(script, "cable_landing"));
    EXPECT_EQ(script.ticks["fly_to_staging_after_the_last_attempt"], 0);
}

// G1: the release decision's deadline elapses (the board reports CLOSED and
// PX4 does not confirm own-thrust hover): the gripper is not opened, no
// further attempt, no flight to the staging position: Hold here.
TEST_F(TreeSafety, ReachCableReleaseDeadlineHandsOverHereWithoutOpening)
{
    BT::BehaviorTreeFactory factory;
    NodeScript script;
    script.outcome["cable_landing"] = Fails;
    script.outcome["release_decision_after_failed_cable_landing"] = Fails;
    auto tree = ProductionTree(factory, script, "reach_cable", "ReachCableCore");
    EXPECT_EQ(tree.tickWhileRunning(1ms), BT::NodeStatus::FAILURE);
    EXPECT_EQ(script.ticks["cable_landing"], 1);
    EXPECT_EQ(script.ticks["release_decision_after_failed_cable_landing"], 1);
    for (const char * never : {"gripper_command_open_after_failed_cable_landing", "return_to_staging_under_cable",
                               "fly_to_staging_after_the_last_attempt", "release_decision_after_failed_approach",
                               "gripper_command_open_after_failed_approach", "land"}) {
        EXPECT_EQ(script.ticks[never], 0) << never;
    }
    EXPECT_EQ(script.ticks["log_hand_over_without_release"], 1);
    EXPECT_TRUE(script.disarm_forced.empty());
}

// After the OPEN the aircraft leaves the conductor only once the board
// confirms the release (coordinator decision 2026-12-11): the wait lies
// between the OPEN and the FlyToObject back to the staging position.
TEST_F(TreeSafety, ReachCableLeavesTheConductorOnlyAfterTheBoardConfirmsTheRelease)
{
    BT::BehaviorTreeFactory factory;
    NodeScript script;
    script.outcome["cable_landing"] = [](int count) {
        return count == 1 ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
    };
    auto tree = ProductionTree(factory, script, "reach_cable", "ReachCableCore");
    EXPECT_EQ(tree.tickWhileRunning(1ms), BT::NodeStatus::SUCCESS);
    EXPECT_EQ(Position(script, "gripper_command_open_after_failed_cable_landing") + 1,
              Position(script, "wait_release_confirmed_after_failed_cable_landing"));
    EXPECT_EQ(Position(script, "wait_release_confirmed_after_failed_cable_landing") + 1,
              Position(script, "return_to_staging_under_cable"));
}

// The release is not confirmed in time: no FlyToObject, no further attempt,
// Hold here; on the first attempt and on the last (no flight to staging).
TEST_F(TreeSafety, ReachCableUnconfirmedReleaseHandsOverHere)
{
    for (const int failing_wait : {1, 3}) {
        BT::BehaviorTreeFactory factory;
        NodeScript script;
        script.outcome["cable_landing"] = Fails;
        script.outcome["wait_release_confirmed_after_failed_cable_landing"] = [failing_wait](int count) {
            return count == failing_wait ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
        };
        auto tree = ProductionTree(factory, script, "reach_cable", "ReachCableCore");
        EXPECT_EQ(tree.tickWhileRunning(1ms), BT::NodeStatus::FAILURE);
        EXPECT_EQ(script.ticks["cable_landing"], failing_wait) << failing_wait;
        EXPECT_EQ(script.ticks["return_to_staging_under_cable"], failing_wait - 1) << failing_wait;
        EXPECT_EQ(script.ticks["fly_to_staging_after_the_last_attempt"], 0) << failing_wait;
        EXPECT_EQ(script.ticks["log_hand_over_without_release"], 1) << failing_wait;
    }
}

// A refused or failed OPEN after the release decision: as the deadline.
TEST_F(TreeSafety, ReachCableFailedOpenAfterAFailedLandingHandsOverHere)
{
    BT::BehaviorTreeFactory factory;
    NodeScript script;
    script.outcome["cable_landing"] = Fails;
    script.outcome["gripper_command_open_after_failed_cable_landing"] = Fails;
    auto tree = ProductionTree(factory, script, "reach_cable", "ReachCableCore");
    EXPECT_EQ(tree.tickWhileRunning(1ms), BT::NodeStatus::FAILURE);
    EXPECT_EQ(script.ticks["cable_landing"], 1);
    EXPECT_EQ(script.ticks["gripper_command_open_after_failed_cable_landing"], 8) << "retried for 4 s";
    EXPECT_EQ(script.ticks["return_to_staging_under_cable"], 0);
    EXPECT_EQ(script.ticks["fly_to_staging_after_the_last_attempt"], 0);
    EXPECT_EQ(script.ticks["log_hand_over_without_release"], 1);
}

// The node's OPEN gate refuses at first (one OPEN frame not yet confirmed, or
// no fresh PX4 thrust sample: SIM 2026-12-11): the OPEN is retried and the
// attempts go on once it is accepted.
TEST_F(TreeSafety, ReachCableRetriesARefusedOpenAfterAFailedLanding)
{
    BT::BehaviorTreeFactory factory;
    NodeScript script;
    script.outcome["cable_landing"] = [](int count) {
        return count == 1 ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
    };
    script.outcome["gripper_command_open_after_failed_cable_landing"] = [](int count) {
        return count < 3 ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
    };
    auto tree = ProductionTree(factory, script, "reach_cable", "ReachCableCore");
    EXPECT_EQ(tree.tickWhileRunning(1ms), BT::NodeStatus::SUCCESS);
    EXPECT_EQ(script.ticks["gripper_command_open_after_failed_cable_landing"], 3);
    EXPECT_EQ(script.ticks["return_to_staging_under_cable"], 1);
    EXPECT_EQ(script.ticks["cable_landing"], 2);
    EXPECT_EQ(script.ticks["land"], 1);
}

// G4: cable_landing_max_attempts CableLandings in total (the first included,
// read at each decision); after the last: the release decision, the OPEN,
// FlyToObject to the staging position, then Hold there.
TEST_F(TreeSafety, ReachCableEveryAttemptFailsEndsAtTheStagingPosition)
{
    for (const int max_attempts : {1, 2, 3, 5}) {
        BT::BehaviorTreeFactory factory;
        NodeScript script;
        script.max_attempts = max_attempts;
        script.outcome["cable_landing"] = Fails;
        auto tree = ProductionTree(factory, script, "reach_cable", "ReachCableCore");
        EXPECT_EQ(tree.tickWhileRunning(1ms), BT::NodeStatus::FAILURE) << max_attempts;
        EXPECT_EQ(script.ticks["cable_landing"], max_attempts);
        EXPECT_EQ(script.ticks["release_decision_after_failed_cable_landing"], max_attempts);
        EXPECT_EQ(script.ticks["gripper_command_open_after_failed_cable_landing"], max_attempts);
        EXPECT_EQ(script.ticks["gripper_command_close"], max_attempts);
        EXPECT_EQ(script.ticks["return_to_staging_under_cable"], max_attempts - 1);
        EXPECT_EQ(script.ticks["fly_to_staging_after_the_last_attempt"], 1);
        EXPECT_EQ(script.ticks["log_hand_over_at_staging"], 1);
        EXPECT_LT(LastPosition(script, "cable_landing"),
                  LastPosition(script, "release_decision_after_failed_cable_landing"));
        EXPECT_LT(LastPosition(script, "gripper_command_open_after_failed_cable_landing"),
                  Position(script, "fly_to_staging_after_the_last_attempt"));
        EXPECT_EQ(script.ticks["land"], 0);
        EXPECT_EQ(script.ticks["release_decision_after_failed_approach"], 0);
        EXPECT_TRUE(script.disarm_forced.empty());
    }
}

// The attempt limit is read at each decision: lowered during the attempts,
// no further attempt follows.
TEST_F(TreeSafety, ReachCableReadsTheAttemptLimitAtEachDecision)
{
    BT::BehaviorTreeFactory factory;
    NodeScript script;
    script.max_attempts = 5;
    script.outcome["cable_landing"] = [&script](int count) {
        if (count == 2) script.max_attempts = 2;
        return BT::NodeStatus::FAILURE;
    };
    auto tree = ProductionTree(factory, script, "reach_cable", "ReachCableCore");
    EXPECT_EQ(tree.tickWhileRunning(1ms), BT::NodeStatus::FAILURE);
    EXPECT_EQ(script.ticks["cable_landing"], 2);
    EXPECT_EQ(script.ticks["fly_to_staging_after_the_last_attempt"], 1);
}

// The deadline on a later attempt: Hold where the aircraft is, not at the
// staging position.
TEST_F(TreeSafety, ReachCableReleaseDeadlineOnALaterAttemptHandsOverHere)
{
    BT::BehaviorTreeFactory factory;
    NodeScript script;
    script.outcome["cable_landing"] = Fails;
    script.outcome["release_decision_after_failed_cable_landing"] = [](int count) {
        return count == 2 ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
    };
    auto tree = ProductionTree(factory, script, "reach_cable", "ReachCableCore");
    EXPECT_EQ(tree.tickWhileRunning(1ms), BT::NodeStatus::FAILURE);
    EXPECT_EQ(script.ticks["cable_landing"], 2);
    EXPECT_EQ(script.ticks["gripper_command_open_after_failed_cable_landing"], 1);
    EXPECT_EQ(script.ticks["return_to_staging_under_cable"], 1);
    EXPECT_EQ(script.ticks["fly_to_staging_after_the_last_attempt"], 0);
    EXPECT_EQ(script.ticks["log_hand_over_without_release"], 1);
}

// A failure before an attempt's CableLanding (here the return to the staging
// position) ends the attempts: the gripper is secured by the same release
// decision, and the mode fails into Hold where the aircraft is.
TEST_F(TreeSafety, ReachCableFailedReturnToStagingEndsTheAttempts)
{
    BT::BehaviorTreeFactory factory;
    NodeScript script;
    script.outcome["cable_landing"] = Fails;
    script.outcome["return_to_staging_under_cable"] = Fails;
    auto tree = ProductionTree(factory, script, "reach_cable", "ReachCableCore");
    EXPECT_EQ(tree.tickWhileRunning(1ms), BT::NodeStatus::FAILURE);
    EXPECT_EQ(script.ticks["cable_landing"], 1);
    EXPECT_EQ(script.ticks["return_to_staging_under_cable"], 1);
    EXPECT_EQ(script.ticks["gripper_command_close"], 1);
    EXPECT_EQ(script.ticks["release_decision_after_failed_approach"], 1);
    EXPECT_EQ(script.ticks["gripper_command_open_after_failed_approach"], 1);
    EXPECT_EQ(script.ticks["fly_to_staging_after_the_last_attempt"], 0);
}

// R1: without a verified commanded CLOSE no landing goal is sent; the
// gripper is secured (the release decision, then OPEN) and the mode fails.
TEST_F(TreeSafety, ReachCableWithoutAVerifiedCloseSendsNoLanding)
{
    BT::BehaviorTreeFactory factory;
    NodeScript script;
    script.outcome["verify_gripper_close_commanded"] = Fails;
    auto tree = ProductionTree(factory, script, "reach_cable", "ReachCableCore");
    EXPECT_EQ(tree.tickWhileRunning(1ms), BT::NodeStatus::FAILURE);
    EXPECT_EQ(script.ticks["cable_landing"], 0);
    EXPECT_EQ(script.ticks["land"], 0);
    EXPECT_EQ(script.ticks["verify_gripper_close_commanded"], 30);
    EXPECT_EQ(script.ticks["release_decision_after_failed_approach"], 1);
    EXPECT_EQ(script.ticks["gripper_command_open_after_failed_approach"], 1);
    EXPECT_EQ(script.ticks["release_decision_after_failed_cable_landing"], 0);
}

// A secured gripper stays closed when the release decision refuses.
TEST_F(TreeSafety, ReachCableFailedApproachKeepsTheGripperClosedWithoutTheRelease)
{
    BT::BehaviorTreeFactory factory;
    NodeScript script;
    script.outcome["fly_to_cable"] = Fails;
    script.outcome["release_decision_after_failed_approach"] = Fails;
    auto tree = ProductionTree(factory, script, "reach_cable", "ReachCableCore");
    EXPECT_EQ(tree.tickWhileRunning(1ms), BT::NodeStatus::FAILURE);
    EXPECT_EQ(script.ticks["gripper_command_close"], 0);
    EXPECT_EQ(script.ticks["gripper_command_open_after_failed_approach"], 0);
    EXPECT_EQ(script.ticks["log_gripper_stays_closed"], 1);
}

// The simple variant runs the same attempts.
TEST_F(TreeSafety, ReachCableSimpleRetriesAndEndsAtTheStagingPosition)
{
    BT::BehaviorTreeFactory factory;
    NodeScript script;
    script.outcome["cable_landing"] = Fails;
    auto tree = SourceTree(factory, script, "behavior_trees/reach_cable_tree_simple.xml", "ReachCable");
    EXPECT_EQ(tree.tickWhileRunning(1ms), BT::NodeStatus::FAILURE);
    EXPECT_EQ(script.ticks["cable_landing"], 3);
    EXPECT_EQ(script.ticks["return_to_staging_under_cable"], 2);
    EXPECT_EQ(script.ticks["fly_to_staging_after_the_last_attempt"], 1);
    EXPECT_EQ(script.ticks["hover_on_cable"], 0);
}

// The simple variant's successful landing: no PX4 Land, the PL mapper
// stopped (never left frozen: a frozen line follows the aircraft once the
// operator opens and flies away, and Core then reports it on the cable
// wherever it is), then the latched check.
TEST_F(TreeSafety, ReachCableSimpleSuccessStopsTheMapperAndSendsNoLand)
{
    BT::BehaviorTreeFactory factory;
    NodeScript script;
    auto tree = SourceTree(factory, script, "behavior_trees/reach_cable_tree_simple.xml", "ReachCable");
    EXPECT_EQ(tree.tickWhileRunning(1ms), BT::NodeStatus::SUCCESS);
    EXPECT_EQ(script.ticks["cable_landing"], 1);
    EXPECT_EQ(script.ticks["pl_mapper_command_freeze"], 0);
    EXPECT_EQ(script.ticks["pl_mapper_command_stop"], 1);
    EXPECT_EQ(Position(script, "cable_landing") + 1, Position(script, "pl_mapper_command_stop"));
    EXPECT_LT(Position(script, "pl_mapper_command_stop"), Position(script, "verify_gripper_closed"));
    EXPECT_EQ(script.ticks["land"], 0);
}

// R1 by fault injection (fault-gripper-close-not-sent), with the real
// GripperCommand and VerifyGripperCommanded: the close command is reported
// sent but not sent, the charger/gripper node keeps commanding OPEN, the
// verification fails and no landing goal is sent.
TEST_F(TreeSafety, ReachCableCloseNotSentIsCaughtBeforeTheLanding)
{
    auto node = std::make_shared<rclcpp::Node>("cable_gripper_safety_close_not_sent_test");
    auto commanded = node->create_publisher<safety::GripperCommandState>(
        "/payload/charger_gripper/gripper_commanded",
        rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());
    BT::BehaviorTreeFactory factory;
    NodeScript script;
    auto tree = ProductionTree(factory, script, "reach_cable", "ReachCableCore", nullptr, node);

    auto & injector = FaultInjector::Instance();
    injector.SetPermittedMission("fault-gripper-close-not-sent");
    FaultSpec spec;
    spec.kind = FaultKind::GripperCloseNotSent;
    spec.mode = "reach_cable";
    spec.duration_s = 60.0;
    spec.count = 1;
    std::string error;
    ASSERT_TRUE(injector.Arm(spec, error)) << error;
    injector.SetActiveMode("reach_cable");

    safety::GripperCommandState open;
    open.command = safety::GripperCommandState::COMMAND_OPEN;
    BT::NodeStatus status = BT::NodeStatus::RUNNING;
    for (int tick = 0; tick < 2000 && status == BT::NodeStatus::RUNNING; ++tick) {
        commanded->publish(open);
        rclcpp::spin_some(node);
        status = tree.tickOnce();
        std::this_thread::sleep_for(2ms);
    }
    EXPECT_EQ(status, BT::NodeStatus::FAILURE);
    EXPECT_FALSE(injector.AnyArmed()) << "the close was not sent";
    EXPECT_EQ(script.ticks["cable_landing"], 0);
    EXPECT_EQ(script.ticks["land"], 0);
    EXPECT_TRUE(script.disarm_forced.empty());
}

// R1, the real node: a fresh, republished commanded CLOSE verifies; a stale
// one does not.
TEST_F(TreeSafety, VerifyGripperCommandedAcceptsOnlyAFreshClose)
{
    auto node = std::make_shared<rclcpp::Node>("cable_gripper_safety_close_verified_test");
    auto commanded = node->create_publisher<safety::GripperCommandState>(
        "/payload/charger_gripper/gripper_commanded",
        rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());
    BT::NodeConfig config;
    config.input_ports["command"] = "close";
    iii_drone::behavior::VerifyGripperCommandedConditionNode verify("verify", config, node);
    EXPECT_EQ(verify.executeTick(), BT::NodeStatus::FAILURE) << "nothing received";

    safety::GripperCommandState close;
    close.command = safety::GripperCommandState::COMMAND_CLOSE;
    BT::NodeStatus status = BT::NodeStatus::FAILURE;
    for (int i = 0; i < 200 && status != BT::NodeStatus::SUCCESS; ++i) {
        commanded->publish(close);
        std::this_thread::sleep_for(5ms);
        rclcpp::spin_some(node);
        status = verify.executeTick();
    }
    EXPECT_EQ(status, BT::NodeStatus::SUCCESS);
    EXPECT_NE(verify.refusal(node->get_clock()->now() + rclcpp::Duration::from_seconds(3.0),
        safety::GripperCommandState::COMMAND_CLOSE), "") << "stale";
}

// R3: the gripper opens only after the push and the release gate; then the
// take-off. Arming needs the gripper latched.
TEST_F(TreeSafety, LeaveCableOpensOnlyAfterTheGate)
{
    BT::BehaviorTreeFactory factory;
    NodeScript script;
    auto tree = ProductionTree(factory, script, "leave_cable", "LeaveCable");
    EXPECT_EQ(tree.tickWhileRunning(1ms), BT::NodeStatus::SUCCESS);
    EXPECT_LT(Position(script, "verify_gripper_latched_before_arming"), Position(script, "arm_on_cable"));
    EXPECT_LT(Position(script, "pre_release_push"), Position(script, "release_gate_before_gripper_open"));
    EXPECT_EQ(Position(script, "release_gate_before_gripper_open") + 1, Position(script, "gripper_command_open"));
    EXPECT_LT(Position(script, "gripper_command_open"), Position(script, "wait_for_board_release_confirmed"));
    EXPECT_EQ(Position(script, "wait_for_board_release_confirmed") + 1, Position(script, "cable_takeoff"));
    EXPECT_EQ(script.ticks["cable_takeoff"], 1);
    EXPECT_EQ(script.ticks["gripper_command_reclose_after_release"], 0);
    EXPECT_TRUE(script.disarm_forced.empty());
}

TEST_F(TreeSafety, LeaveCableNeverArmsWithoutALatchedGripper)
{
    BT::BehaviorTreeFactory factory;
    NodeScript script;
    script.outcome["verify_gripper_latched_before_arming"] = Fails;
    auto tree = ProductionTree(factory, script, "leave_cable", "LeaveCable");
    EXPECT_EQ(tree.tickWhileRunning(1ms), BT::NodeStatus::FAILURE);
    EXPECT_EQ(script.ticks["arm_on_cable"], 0);
    EXPECT_EQ(script.ticks["gripper_command_open"], 0);
}

// D6 (arming audit): after a gripper-node restart on the cable III's arming
// authority held arming, and PX4 may still refuse the arm for about 3 s. The
// arm is retried within a bounded window (8 attempts, 1 s apart), each attempt
// checking the latch again; a refusal that outlasts it stays perched.
TEST_F(TreeSafety, LeaveCableRetriesARefusedArmWithinItsWindow)
{
    BT::BehaviorTreeFactory factory;
    NodeScript script;
    script.outcome["arm_on_cable"] = [](int count) {
        return count <= 3 ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
    };
    auto tree = ProductionTree(factory, script, "leave_cable", "LeaveCable");
    EXPECT_EQ(tree.tickWhileRunning(1ms), BT::NodeStatus::SUCCESS);
    EXPECT_EQ(script.ticks["arm_on_cable"], 4);
    EXPECT_EQ(script.ticks["verify_gripper_latched_at_arm_attempt"], 4);
    EXPECT_EQ(script.ticks["cable_takeoff"], 1);
}

TEST_F(TreeSafety, LeaveCableStaysPerchedWhenTheArmIsRefusedThroughoutTheWindow)
{
    BT::BehaviorTreeFactory factory;
    NodeScript script;
    script.outcome["arm_on_cable"] = Fails;
    auto tree = ProductionTree(factory, script, "leave_cable", "LeaveCable");
    EXPECT_EQ(tree.tickWhileRunning(1ms), BT::NodeStatus::FAILURE);
    EXPECT_EQ(script.ticks["arm_on_cable"], 8);
    EXPECT_EQ(script.ticks["gripper_command_open"], 0);
    EXPECT_EQ(script.ticks["pre_release_push"], 0);
    EXPECT_TRUE(script.disarm_forced.empty());
}

TEST_F(TreeSafety, LeaveCableNeverArmsAnAttemptWhoseLatchIsLost)
{
    BT::BehaviorTreeFactory factory;
    NodeScript script;
    // Latched before the first attempt, then lost: no attempt arms.
    script.outcome["verify_gripper_latched_at_arm_attempt"] = Fails;
    auto tree = ProductionTree(factory, script, "leave_cable", "LeaveCable");
    EXPECT_EQ(tree.tickWhileRunning(1ms), BT::NodeStatus::FAILURE);
    EXPECT_EQ(script.ticks["arm_on_cable"], 0);
    EXPECT_EQ(script.ticks["gripper_command_open"], 0);
}

// Failed push / closed gate: the gripper stays closed, PX4 Land on the
// cable, and only PX4's land detector disarms: the tree waits for it
// without a deadline and never sends a disarm.
TEST_F(TreeSafety, LeaveCableFailedPushStaysClosedAndLandsOnTheCable)
{
    for (const std::string failing : {"pre_release_push", "release_gate_before_gripper_open", "gripper_command_open"}) {
        SCOPED_TRACE(failing);
        BT::BehaviorTreeFactory factory;
        NodeScript script;
        script.outcome[failing] = Fails;
        // PX4 has not disarmed for a long while (no deadline), then does.
        script.outcome["verify_disarmed_after_failed_release"] = [](int count) {
            return count > 300 ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
        };
        auto tree = ProductionTree(factory, script, "leave_cable", "LeaveCable");
        EXPECT_EQ(tree.tickWhileRunning(1ms), BT::NodeStatus::FAILURE);
        EXPECT_EQ(script.ticks["gripper_command_keep_closed_after_failed_release"], 1);
        EXPECT_EQ(script.ticks["land_on_cable_after_failed_release"], 1);
        EXPECT_EQ(script.ticks["verify_disarmed_after_failed_release"], 301);
        EXPECT_EQ(script.ticks["cable_takeoff"], 0);
        EXPECT_TRUE(script.disarm_forced.empty()) << "the mission never sends a disarm";
        EXPECT_EQ(script.ticks["disarm_on_cable_after_failed_release"], 0);
        EXPECT_EQ(
            Position(script, "verify_gripper_latched_before_land_after_failed_release") + 1,
            Position(script, "land_on_cable_after_failed_release"));
        EXPECT_EQ(
            Position(script, "land_on_cable_after_failed_release") + 1,
            Position(script, "verify_disarmed_after_failed_release"));
        if (failing != "gripper_command_open") {
            EXPECT_EQ(script.ticks["gripper_command_open"], 0);
        }
    }
}

TEST_F(TreeSafety, LeaveCableFailedPushNotLatchedNeitherLandsNorDisarms)
{
    BT::BehaviorTreeFactory factory;
    NodeScript script;
    script.outcome["release_gate_before_gripper_open"] = Fails;
    script.outcome["verify_gripper_latched_before_land_after_failed_release"] = Fails;
    auto tree = ProductionTree(factory, script, "leave_cable", "LeaveCable");
    EXPECT_EQ(tree.tickWhileRunning(1ms), BT::NodeStatus::FAILURE);
    EXPECT_EQ(script.ticks["land_on_cable_after_failed_release"], 0);
    EXPECT_TRUE(script.disarm_forced.empty());
    EXPECT_EQ(script.ticks["gripper_command_open"], 0);
}

// The take-off never accepted after the open: re-close and Hold.
TEST_F(TreeSafety, LeaveCableTakeoffNeverAcceptedRecloses)
{
    BT::BehaviorTreeFactory factory;
    NodeScript script;
    script.outcome["cable_takeoff"] = Fails;
    auto tree = ProductionTree(factory, script, "leave_cable", "LeaveCable");
    EXPECT_EQ(tree.tickWhileRunning(1ms), BT::NodeStatus::FAILURE);
    EXPECT_EQ(script.ticks["cable_takeoff"], 3);
    EXPECT_EQ(script.ticks["gripper_command_reclose_after_release"], 1);
    EXPECT_TRUE(script.disarm_forced.empty());
}

// The take-off is requested only after the board confirms the release; a
// release that is never confirmed sends no take-off, re-closes and holds.
TEST_F(TreeSafety, LeaveCableNeverTakesOffBeforeTheBoardConfirmsTheRelease)
{
    BT::BehaviorTreeFactory factory;
    NodeScript script;
    script.outcome["wait_for_board_release_confirmed"] = Fails;
    auto tree = ProductionTree(factory, script, "leave_cable", "LeaveCable");
    EXPECT_EQ(tree.tickWhileRunning(1ms), BT::NodeStatus::FAILURE);
    EXPECT_EQ(script.ticks["gripper_command_open"], 1);
    EXPECT_EQ(script.ticks["wait_for_board_release_confirmed"], 1);
    EXPECT_EQ(script.ticks["cable_takeoff"], 0);
    EXPECT_EQ(script.ticks["gripper_command_reclose_after_release"], 1);
    EXPECT_TRUE(script.disarm_forced.empty());
}

namespace
{

// Publishes PX4's and Core's view of the flight for the real
// GuardCableRelease, and spins the node it subscribes on.
class FlightPublisher
{
public:
    explicit FlightPublisher(const rclcpp::Node::SharedPtr & node)
    : node_(node),
      land_(node->create_publisher<VehicleLandDetected>(
          "/fmu/out/vehicle_land_detected", rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().transient_local())),
      setpoint_(node->create_publisher<VehicleLocalPositionSetpoint>(
          "/fmu/out/vehicle_local_position_setpoint",
          rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().transient_local())),
      status_(node->create_publisher<VehicleStatus>(
          "/fmu/out/vehicle_status_v1", rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().transient_local())),
      awareness_(node->create_publisher<iii_drone_interfaces::msg::CombinedDroneAwareness>(
          "/control/maneuver_controller/combined_drone_awareness", rclcpp::QoS(1))) {}

    void Publish(bool landed, double thrust)
    {
        land_->publish(Land(landed));
        setpoint_->publish(Thrust(thrust));
        status_->publish(Status(true, 10.0));
        iii_drone_interfaces::msg::CombinedDroneAwareness awareness;
        awareness.measured_hover_thrust = 0.5;
        awareness_->publish(awareness);
        for (int i = 0; i < 5; ++i) {
            rclcpp::spin_some(node_);
            std::this_thread::sleep_for(5ms);
        }
    }

private:
    rclcpp::Node::SharedPtr node_;
    rclcpp::Publisher<VehicleLandDetected>::SharedPtr land_;
    rclcpp::Publisher<VehicleLocalPositionSetpoint>::SharedPtr setpoint_;
    rclcpp::Publisher<VehicleStatus>::SharedPtr status_;
    rclcpp::Publisher<iii_drone_interfaces::msg::CombinedDroneAwareness>::SharedPtr awareness_;
};

BT::NodeStatus TickWithFlight(BT::Tree & tree, FlightPublisher & flight, const std::function<std::pair<bool, double>(int)> & px4)
{
    BT::NodeStatus status = BT::NodeStatus::RUNNING;
    for (int tick = 0; tick < 400 && (status == BT::NodeStatus::RUNNING || status == BT::NodeStatus::IDLE); ++tick) {
        const auto [landed, thrust] = px4(tick);
        flight.Publish(landed, thrust);
        status = tree.tickOnce();
    }
    return status;
}

}  // namespace

// The real guard: a vehicle flying after the open takes off normally.
TEST_F(TreeSafety, LeaveCableGuardPassesWhilePx4Flies)
{
    auto node = std::make_shared<rclcpp::Node>("cable_gripper_safety_guard_pass_test");
    FlightPublisher flight(node);
    flight.Publish(false, 0.65);
    BT::BehaviorTreeFactory factory;
    NodeScript script;
    auto tree = ProductionTree(factory, script, "leave_cable", "LeaveCable", node);
    EXPECT_EQ(TickWithFlight(tree, flight, [](int) { return std::make_pair(false, 0.65); }), BT::NodeStatus::SUCCESS);
    EXPECT_EQ(script.ticks["cable_takeoff"], 1);
    EXPECT_EQ(script.ticks["gripper_command_reclose_after_release"], 0);
}

// The real guard: PX4 reports maybe landed after the open, before the
// take-off is accepted: halt, re-close, Hold; never a disarm.
TEST_F(TreeSafety, LeaveCableGuardReclosesWhenPx4ReportsLandedAfterTheOpen)
{
    auto node = std::make_shared<rclcpp::Node>("cable_gripper_safety_guard_landed_test");
    FlightPublisher flight(node);
    BT::BehaviorTreeFactory factory;
    NodeScript script;
    auto tree = ProductionTree(factory, script, "leave_cable", "LeaveCable", node);
    EXPECT_EQ(TickWithFlight(tree, flight, [](int) { return std::make_pair(true, 0.65); }), BT::NodeStatus::FAILURE);
    EXPECT_EQ(script.ticks["cable_takeoff"], 0);
    EXPECT_EQ(script.ticks["gripper_command_reclose_after_release"], 1);
    EXPECT_TRUE(script.disarm_forced.empty());
    EXPECT_EQ(script.ticks["land_on_cable_after_failed_release"], 0);
}

// The real guard: PX4's thrust drops below 0.8 x hover after the open.
TEST_F(TreeSafety, LeaveCableGuardReclosesOnAThrustDropAfterTheOpen)
{
    auto node = std::make_shared<rclcpp::Node>("cable_gripper_safety_guard_thrust_test");
    FlightPublisher flight(node);
    BT::BehaviorTreeFactory factory;
    NodeScript script;
    auto tree = ProductionTree(factory, script, "leave_cable", "LeaveCable", node);
    EXPECT_EQ(TickWithFlight(tree, flight, [](int) { return std::make_pair(false, 0.3); }), BT::NodeStatus::FAILURE);
    EXPECT_EQ(script.ticks["cable_takeoff"], 0);
    EXPECT_EQ(script.ticks["gripper_command_reclose_after_release"], 1);
    EXPECT_TRUE(script.disarm_forced.empty());
}

// Fault injection (fault-release-thrust-drop): the real guard trips at once.
TEST_F(TreeSafety, InjectedThrustDropAfterTheOpenRecloses)
{
    auto node = std::make_shared<rclcpp::Node>("cable_gripper_safety_guard_fault_test");
    FlightPublisher flight(node);
    BT::BehaviorTreeFactory factory;
    NodeScript script;
    auto tree = ProductionTree(factory, script, "leave_cable", "LeaveCable", node);
    auto & injector = FaultInjector::Instance();
    injector.SetPermittedMission("fault-release-thrust-drop");
    FaultSpec spec;
    spec.kind = FaultKind::ReleaseThrustDrop;
    spec.mode = "leave_cable";
    spec.duration_s = 60.0;
    spec.count = 1;
    std::string error;
    ASSERT_TRUE(injector.Arm(spec, error)) << error;
    injector.SetActiveMode("leave_cable");
    EXPECT_EQ(TickWithFlight(tree, flight, [](int) { return std::make_pair(false, 0.65); }), BT::NodeStatus::FAILURE);
    EXPECT_EQ(script.ticks["cable_takeoff"], 0);
    EXPECT_EQ(script.ticks["gripper_command_reclose_after_release"], 1);
    EXPECT_FALSE(injector.AnyArmed());
}

// The guard ends once the take-off was accepted: a later drop no longer
// re-closes (CableTakeoff's own checks and PX4 own the descent).
TEST_F(TreeSafety, GuardEndsOnceTheTakeoffIsAccepted)
{
    EXPECT_FALSE(iii_drone::behavior::GuardCableReleaseDecorator::TakeoffAccepted("NOT_STARTED"));
    EXPECT_FALSE(iii_drone::behavior::GuardCableReleaseDecorator::TakeoffAccepted("GOAL_REJECTED_BY_SERVER"));
    EXPECT_TRUE(iii_drone::behavior::GuardCableReleaseDecorator::TakeoffAccepted("ACCEPTED"));
    EXPECT_TRUE(iii_drone::behavior::GuardCableReleaseDecorator::TakeoffAccepted("SUCCEEDED"));
}

/*****************************************************************************/
// The mode executor's Land on the cable (cable_land_policy.hpp)
/*****************************************************************************/

TEST(CableLandPolicy, ALandAtTheCableNeedsAHeldLatchAndCore)
{
    using iii_drone::px4::CableLandEvidence;
    CableLandEvidence ground;
    ground.core_location = iii_drone::adapters::DRONE_LOCATION_IN_FLIGHT;
    ground.core_latched = false;
    EXPECT_FALSE(iii_drone::px4::IsLandOnCable(ground));
    EXPECT_EQ(iii_drone::px4::CableLandRefusal(ground), "");

    // 15:27:09.6: Reach Cable, one fresh CLOSED frame, nothing confirmed.
    CableLandEvidence flicker;
    flicker.cable_mode = true;
    flicker.board_closed_frame = true;
    flicker.core_latched = false;
    EXPECT_TRUE(iii_drone::px4::IsLandOnCable(flicker));
    EXPECT_NE(iii_drone::px4::CableLandRefusal(flicker), "");

    CableLandEvidence held = flicker;
    held.board_latch_held = true;
    EXPECT_NE(iii_drone::px4::CableLandRefusal(held), "") << "Core does not agree";
    held.core_latched = true;
    EXPECT_EQ(iii_drone::px4::CableLandRefusal(held), "");
    held.core_latched.reset();
    EXPECT_NE(iii_drone::px4::CableLandRefusal(held), "") << "no recent Core awareness";

    EXPECT_TRUE(iii_drone::px4::IsCableModeEntry("reach_cable", ""));
    EXPECT_TRUE(iii_drone::px4::IsCableModeEntry("land_1", "behavior_trees/leave_cable_tree.xml"));
    EXPECT_FALSE(iii_drone::px4::IsCableModeEntry("field_land", "behavior_trees/field_cycle_land_tree.xml"));
}

TEST(CableLandPolicy, ALatchLossAbortsTheLand)
{
    using iii_drone::px4::CableLandEvidence;
    CableLandEvidence held;
    held.cable_mode = true;
    held.board_latch_held = true;
    held.core_latched = true;
    EXPECT_EQ(iii_drone::px4::CableLandAbortReason(held), "");
    CableLandEvidence board_lost = held;
    board_lost.board_latch_held = false;
    EXPECT_NE(iii_drone::px4::CableLandAbortReason(board_lost), "");
    CableLandEvidence core_lost = held;
    core_lost.core_latched = false;
    EXPECT_NE(iii_drone::px4::CableLandAbortReason(core_lost), "");
    CableLandEvidence core_silent = held;
    core_silent.core_latched.reset();
    EXPECT_EQ(iii_drone::px4::CableLandAbortReason(core_silent), "") << "only a positive loss aborts";
}

// A reader that remembers the loss count when it starts (Leave Cable's
// reuse) sees every confirmed latch lost since: an OPEN frame or a silent
// board ending a confirmed run; an OPEN before any confirmation is none.
TEST(GripperBoardHistory, OpenAndReleaseCountOnlyFramesAfterSince)
{
    safety::GripperBoardHistory history{safety::LatchCriteria{}};
    history.OnFrame(false, T(9.0));
    history.OnFrame(false, T(10.0));
    EXPECT_TRUE(history.OpenFrameFresh(T(10.5)));
    EXPECT_FALSE(history.OpenFrameSince(T(10.2), T(10.5))) << "the frame predates since";
    EXPECT_FALSE(history.FrameSince(T(10.0))) << "strictly after";
    EXPECT_TRUE(history.ReleaseConfirmed(T(10.5)));
    EXPECT_FALSE(history.ReleaseConfirmedSince(T(10.2), T(10.5)));
    history.OnFrame(false, T(11.0));
    EXPECT_TRUE(history.OpenFrameSince(T(10.2), T(11.0)));
    EXPECT_TRUE(history.ReleaseConfirmedSince(T(10.2), T(11.0))) << "one frame after since (field 2026-12-14)";
    history.OnFrame(false, T(12.0));
    EXPECT_TRUE(history.ReleaseConfirmedSince(T(10.2), T(12.0)));
    history.OnFrame(true, T(13.0));
    EXPECT_FALSE(history.OpenFrameSince(T(10.2), T(13.0)));
    EXPECT_FALSE(history.ReleaseConfirmedSince(T(10.2), T(13.0)));
    history.OnFrame(false, T(14.0));
    EXPECT_TRUE(history.ReleaseConfirmedSince(T(10.2), T(14.0))) << "the first OPEN frame after the CLOSED one";
    for (double t = 15.0; t < 26.0; t += 1.0) history.OnFrame(false, T(t));
    EXPECT_TRUE(history.ReleaseConfirmedSince(T(10.2), T(25.0))) << "beyond the frames kept: still counted";
    EXPECT_FALSE(history.OpenFrameSince(T(10.2), T(28.0))) << "stale";
}

TEST(GripperBoardHistory, LossesCountEveryConfirmedLatchLost)
{
    safety::LatchCriteria criteria;
    criteria.use_window = true;
    criteria.min_frames = 2;
    criteria.min_span_s = 1.5;
    safety::GripperBoardHistory history(criteria);
    history.OnFrame(false, T(10.0));
    history.OnFrame(true, T(11.0));
    EXPECT_EQ(history.Losses(), 0U) << "OPEN before a confirmation";
    history.OnFrame(true, T(12.0));
    history.OnFrame(true, T(13.0));
    EXPECT_TRUE(history.Latched(T(13.0)));
    EXPECT_EQ(history.Losses(), 0U);
    history.OnFrame(false, T(14.0));
    EXPECT_EQ(history.Losses(), 1U) << "OPEN after a confirmation";
    for (double t = 15.0; t <= 17.0; t += 1.0) history.OnFrame(true, T(t));
    EXPECT_TRUE(history.Latched(T(17.0)));
    history.OnFrame(true, T(20.0));
    EXPECT_EQ(history.Losses(), 2U) << "the board silent for 3 s after a confirmation";
    EXPECT_FALSE(history.Latched(T(20.0)));
}

// The real WaitGripperReleaseConfirmed on a controlled ROS clock (as under
// use_sim_time): it needs Core's release confirmation (two OPEN frames over at
// least 0.9 s, the last fresh) held for settle_ms, a CLOSED frame starts over,
// and its timeout runs in that clock, not on the wall.
namespace
{

class BoardClock
{
public:
    explicit BoardClock(const rclcpp::Node::SharedPtr & node)
    : node_(node),
      publisher_(node->create_publisher<magnetic_charger_gripper_interfaces::msg::GripperStatus>(
          "/payload/charger_gripper/gripper_status", rclcpp::QoS(rclcpp::KeepLast(10)).best_effort()))
    {
        EXPECT_EQ(rcl_enable_ros_time_override(node->get_clock()->get_clock_handle()), RCL_RET_OK);
        Set(100.0);
    }

    void Set(double seconds)
    {
        EXPECT_EQ(rcl_set_ros_time_override(
            node_->get_clock()->get_clock_handle(), static_cast<int64_t>(seconds * 1e9)), RCL_RET_OK);
    }

    void Frame(double seconds, bool closed)
    {
        Set(seconds);
        magnetic_charger_gripper_interfaces::msg::GripperStatus status;
        status.gripper_status = closed
            ? magnetic_charger_gripper_interfaces::msg::GripperStatus::GRIPPER_STATUS_CLOSED
            : magnetic_charger_gripper_interfaces::msg::GripperStatus::GRIPPER_STATUS_OPEN;
        publisher_->publish(status);
        for (int i = 0; i < 20; ++i) {
            rclcpp::spin_some(node_);
            std::this_thread::sleep_for(5ms);
        }
    }

private:
    rclcpp::Node::SharedPtr node_;
    rclcpp::Publisher<magnetic_charger_gripper_interfaces::msg::GripperStatus>::SharedPtr publisher_;
};

BT::NodeConfig WaitConfig()
{
    BT::NodeConfig config;
    config.input_ports["timeout_ms"] = "6000";
    config.input_ports["settle_ms"] = "200";
    return config;
}

}  // namespace

TEST_F(TreeSafety, WaitGripperReleaseConfirmedNeedsCoresConfirmationHeld)
{
    auto node = std::make_shared<rclcpp::Node>("wait_release_confirmed_test");
    BoardClock board(node);
    iii_drone::behavior::WaitGripperReleaseConfirmedActionNode wait("wait", WaitConfig(), node);
    board.Frame(100.0, true);
    EXPECT_EQ(wait.executeTick(), BT::NodeStatus::RUNNING) << "latched";
    board.Frame(101.0, false);
    EXPECT_EQ(wait.executeTick(), BT::NodeStatus::RUNNING) << "one OPEN frame: confirmed, not yet held";
    board.Frame(101.1, true);
    EXPECT_EQ(wait.executeTick(), BT::NodeStatus::RUNNING) << "CLOSED again";
    board.Frame(103.0, false);
    EXPECT_EQ(wait.executeTick(), BT::NodeStatus::RUNNING) << "confirmed, not yet held";
    board.Set(103.1);
    EXPECT_EQ(wait.executeTick(), BT::NodeStatus::RUNNING);
    board.Set(103.25);
    EXPECT_EQ(wait.executeTick(), BT::NodeStatus::SUCCESS);
}

TEST_F(TreeSafety, WaitGripperReleaseConfirmedTimesOutInItsClockOnly)
{
    auto node = std::make_shared<rclcpp::Node>("wait_release_timeout_test");
    BoardClock board(node);
    iii_drone::behavior::WaitGripperReleaseConfirmedActionNode wait("wait", WaitConfig(), node);
    board.Frame(100.0, true);
    EXPECT_EQ(wait.executeTick(), BT::NodeStatus::RUNNING);
    // The simulation stands still: no timeout however long the wall waits.
    std::this_thread::sleep_for(300ms);
    EXPECT_EQ(wait.executeTick(), BT::NodeStatus::RUNNING);
    board.Frame(105.9, true);
    EXPECT_EQ(wait.executeTick(), BT::NodeStatus::RUNNING);
    board.Set(106.1);
    EXPECT_EQ(wait.executeTick(), BT::NodeStatus::FAILURE);
}

/*****************************************************************************/
// The release decision after a failed cable landing (spec 2026-12-11, G1),
// the real node on a controlled ROS clock (as under use_sim_time).
/*****************************************************************************/

namespace
{

struct ReleaseDecisionFixture
{
    explicit ReleaseDecisionFixture(const std::string & name, double timeout_s = 5.0)
    : node(std::make_shared<rclcpp::Node>(name)),
      board(node),
      flight(node),
      timeout(timeout_s),
      decision(
          "release_decision", Config(), node,
          TestConfiguration(
              "cable_landing_release_decision_action_node",
              [this](const std::string & parameter) {
                  return rclcpp::Parameter(parameter,
                      parameter == iii_drone::behavior::CableLandingReleaseDecisionActionNode::kFreshFrameWaitParameter
                          ? fresh_frame_wait : timeout);
              },
              {{iii_drone::behavior::CableLandingReleaseDecisionActionNode::kTimeoutParameter,
                rclcpp::ParameterType::PARAMETER_DOUBLE},
               {iii_drone::behavior::CableLandingReleaseDecisionActionNode::kFreshFrameWaitParameter,
                rclcpp::ParameterType::PARAMETER_DOUBLE}})) {}

    static BT::NodeConfig Config()
    {
        BT::NodeConfig config;
        config.input_ports["hold_ms"] = "1000";
        config.input_ports["hover_thrust_fraction"] = "0.8";
        return config;
    }

    // PX4 at time t: landed or airborne, with this thrust (hover 0.5).
    void Px4(double t, bool landed, double thrust)
    {
        board.Set(t);
        flight.Publish(landed, thrust);
    }

    rclcpp::Node::SharedPtr node;
    BoardClock board;
    FlightPublisher flight;
    double timeout;
    // /control/maneuver_controller/cable_landing_board_fresh_frame_wait_s (the tracked default).
    double fresh_frame_wait = 1.5;
    iii_drone::behavior::CableLandingReleaseDecisionActionNode decision;
};

}  // namespace

// The board reports OPEN in a frame received after the failed attempt
// ended: an OPEN is always real, the gripper may open at once, whatever PX4
// reports.
TEST_F(TreeSafety, ReleaseDecisionOpensOnAnOpenFrameAfterTheAttempt)
{
    ReleaseDecisionFixture fixture("release_decision_open_test");
    fixture.board.Frame(99.5, false);
    fixture.Px4(100.0, true, 0.0);
    EXPECT_EQ(fixture.decision.executeTick(), BT::NodeStatus::RUNNING) << "the frame predates the decision";
    fixture.board.Frame(100.4, false);
    fixture.Px4(100.4, true, 0.0);
    EXPECT_EQ(fixture.decision.executeTick(), BT::NodeStatus::SUCCESS);
}

// Soak-4b S018 (2026-12-13), the board frames as received, relative to the
// failed attempt (Core's abort 532.667, the decision 16 ms later): OPEN
// frames once a second up to -0.761, the gripper latched at -0.36 (Gazebo),
// the board's CLOSED frame at +0.239. The decision then opened the gripper
// on the 0.8 s old OPEN frame. Now it waits; the CLOSED frame sends it the
// CLOSED way (own-thrust hover confirmed for hold_ms), never the OPEN one.
TEST_F(TreeSafety, ReleaseDecisionS018FrameTimingNeverOpensOnTheFrameBeforeTheAttemptEnded)
{
    ReleaseDecisionFixture fixture("release_decision_s018_test");
    for (double t = 90.239; t < 100.0; t += 1.0) fixture.board.Frame(t, false);  // last at 99.239
    fixture.Px4(100.0, false, 0.5);  // Core's failure hold: airborne, at hover thrust
    EXPECT_EQ(fixture.decision.executeTick(), BT::NodeStatus::RUNNING)
        << "the 0.76 s old OPEN frame is no evidence";
    fixture.board.Frame(100.239, true);
    fixture.Px4(100.3, false, 0.5);
    EXPECT_EQ(fixture.decision.executeTick(), BT::NodeStatus::RUNNING) << "CLOSED: own-thrust hover not yet held 1 s";
    fixture.Px4(100.9, false, 0.5);
    EXPECT_EQ(fixture.decision.executeTick(), BT::NodeStatus::RUNNING);
    fixture.Px4(101.05, false, 0.5);
    EXPECT_EQ(fixture.decision.executeTick(), BT::NodeStatus::SUCCESS) << "own-thrust hover held 1 s";
}

// The board falls silent after the failed attempt: not known OPEN. Landed on
// the conductor (no own-thrust hover) the decision never opens and hands
// over at the deadline.
TEST_F(TreeSafety, ReleaseDecisionWithASilentBoardNeverOpensOnItsLastOpenFrame)
{
    ReleaseDecisionFixture fixture("release_decision_silent_test", 3.0);
    fixture.board.Frame(99.9, false);
    fixture.Px4(100.0, true, 0.2);
    EXPECT_EQ(fixture.decision.executeTick(), BT::NodeStatus::RUNNING);
    fixture.Px4(101.0, true, 0.2);
    EXPECT_EQ(fixture.decision.executeTick(), BT::NodeStatus::RUNNING) << "the OPEN frame is fresh but predates it";
    fixture.Px4(102.0, true, 0.2);
    EXPECT_EQ(fixture.decision.executeTick(), BT::NodeStatus::RUNNING) << "silent board: not known OPEN";
    fixture.Px4(103.05, true, 0.2);
    EXPECT_EQ(fixture.decision.executeTick(), BT::NodeStatus::FAILURE) << "hand-over, gripper not opened";
}

// The board reports CLOSED: the gripper may open once PX4 reports the
// aircraft hovering on its own thrust without a break for 1 s.
TEST_F(TreeSafety, ReleaseDecisionOnClosedWaitsForConfirmedOwnThrustHover)
{
    ReleaseDecisionFixture fixture("release_decision_closed_confirmed_test");
    fixture.board.Frame(100.0, true);
    fixture.Px4(100.0, false, 0.5);
    EXPECT_EQ(fixture.decision.executeTick(), BT::NodeStatus::RUNNING) << "confirmed, not yet held";
    fixture.Px4(100.6, false, 0.3);
    EXPECT_EQ(fixture.decision.executeTick(), BT::NodeStatus::RUNNING) << "thrust below 0.8 x hover: starts over";
    fixture.board.Frame(101.0, true);
    fixture.Px4(101.0, false, 0.5);
    EXPECT_EQ(fixture.decision.executeTick(), BT::NodeStatus::RUNNING);
    fixture.Px4(101.9, false, 0.5);
    EXPECT_EQ(fixture.decision.executeTick(), BT::NodeStatus::RUNNING);
    fixture.board.Frame(102.0, true);
    fixture.Px4(102.05, false, 0.5);
    EXPECT_EQ(fixture.decision.executeTick(), BT::NodeStatus::SUCCESS);
}

// The board reports CLOSED and PX4 never confirms own-thrust hover (landed
// on the conductor): FAILURE when /behavior/cable_landing_release_confirm_timeout_s
// elapses (read at each tick, on the node's clock): the gripper stays closed.
TEST_F(TreeSafety, ReleaseDecisionOnClosedFailsAtTheDeadline)
{
    ReleaseDecisionFixture fixture("release_decision_closed_timeout_test", 30.0);
    fixture.board.Frame(100.0, true);
    fixture.Px4(100.0, true, 0.2);
    EXPECT_EQ(fixture.decision.executeTick(), BT::NodeStatus::RUNNING);
    fixture.timeout = 3.0;  // a runtime edit applies to the running decision
    std::this_thread::sleep_for(200ms);
    EXPECT_EQ(fixture.decision.executeTick(), BT::NodeStatus::RUNNING) << "the wall clock does not count";
    fixture.board.Frame(101.0, true);
    fixture.Px4(102.9, true, 0.2);
    EXPECT_EQ(fixture.decision.executeTick(), BT::NodeStatus::RUNNING);
    fixture.board.Frame(103.0, true);
    fixture.Px4(103.05, true, 0.2);
    EXPECT_EQ(fixture.decision.executeTick(), BT::NodeStatus::FAILURE);
}

// During the wait a fresh OPEN frame decides at once.
TEST_F(TreeSafety, ReleaseDecisionOnClosedOpensWhenTheBoardReportsOpen)
{
    ReleaseDecisionFixture fixture("release_decision_closed_then_open_test");
    fixture.board.Frame(100.0, true);
    fixture.Px4(100.0, true, 0.2);
    EXPECT_EQ(fixture.decision.executeTick(), BT::NodeStatus::RUNNING);
    fixture.board.Frame(101.0, false);
    EXPECT_EQ(fixture.decision.executeTick(), BT::NodeStatus::SUCCESS);
}

// No board frame at all counts as CLOSED (never as OPEN).
TEST_F(TreeSafety, ReleaseDecisionWithoutAFreshFrameWaitsLikeClosed)
{
    ReleaseDecisionFixture fixture("release_decision_no_frame_test", 2.0);
    fixture.Px4(100.0, false, 0.5);
    EXPECT_EQ(fixture.decision.executeTick(), BT::NodeStatus::RUNNING);
    fixture.Px4(101.1, false, 0.5);
    EXPECT_EQ(fixture.decision.executeTick(), BT::NodeStatus::SUCCESS) << "own-thrust hover held 1 s";
}

// WaitCableLandingReleaseConfirmed, the real node with the configured
// timeout (/behavior/cable_landing_release_confirm_timeout_s, read at every
// tick): confirmed by fresh OPEN frames over a board period held 200 ms;
// a board that keeps reporting CLOSED fails at the deadline.
namespace
{

struct ReleaseConfirmedFixture
{
    explicit ReleaseConfirmedFixture(const std::string & name, double timeout_s)
    : node(std::make_shared<rclcpp::Node>(name)),
      board(node),
      timeout(timeout_s),
      wait("wait_release_confirmed_after_failed_cable_landing", BT::NodeConfig(), node,
           TestConfiguration(
               "cable_landing_release_decision_action_node",
               [this](const std::string & parameter) { return rclcpp::Parameter(parameter, timeout); },
               {{iii_drone::behavior::CableLandingReleaseDecisionActionNode::kTimeoutParameter,
                 rclcpp::ParameterType::PARAMETER_DOUBLE}})) {}

    rclcpp::Node::SharedPtr node;
    BoardClock board;
    double timeout;
    iii_drone::behavior::WaitGripperReleaseConfirmedActionNode wait;
};

}  // namespace

TEST_F(TreeSafety, CableLandingReleaseConfirmedByFreshOpenFrames)
{
    ReleaseConfirmedFixture fixture("cable_landing_release_confirmed_test", 5.0);
    fixture.board.Frame(100.0, true);
    EXPECT_EQ(fixture.wait.executeTick(), BT::NodeStatus::RUNNING) << "CLOSED";
    fixture.board.Frame(101.0, false);
    EXPECT_EQ(fixture.wait.executeTick(), BT::NodeStatus::RUNNING) << "one OPEN frame: confirmed, not yet held";
    fixture.board.Set(101.25);
    EXPECT_EQ(fixture.wait.executeTick(), BT::NodeStatus::SUCCESS);
}

// OPEN frames received before the OPEN command (this node's start) never
// confirm the release: they predate the command and may predate a latch the
// board had not reported yet (S018: OPEN frames until 0.76 s before the
// failed attempt ended, latched 0.36 s before it).
TEST_F(TreeSafety, CableLandingReleaseIsNotConfirmedByOpenFramesFromBeforeTheCommand)
{
    ReleaseConfirmedFixture fixture("cable_landing_release_before_command_test", 5.0);
    fixture.board.Frame(98.5, false);
    fixture.board.Frame(99.5, false);
    fixture.board.Set(100.0);
    EXPECT_EQ(fixture.wait.executeTick(), BT::NodeStatus::RUNNING) << "two OPEN frames, both before the command";
    fixture.board.Set(100.3);
    EXPECT_EQ(fixture.wait.executeTick(), BT::NodeStatus::RUNNING) << "not even held: never confirmed";
    fixture.board.Frame(100.5, false);
    EXPECT_EQ(fixture.wait.executeTick(), BT::NodeStatus::RUNNING) << "one OPEN frame after the command: confirmed, not yet held";
    fixture.board.Set(100.75);
    EXPECT_EQ(fixture.wait.executeTick(), BT::NodeStatus::SUCCESS);
}

TEST_F(TreeSafety, CableLandingReleaseNeverConfirmedFailsAtTheConfiguredDeadline)
{
    ReleaseConfirmedFixture fixture("cable_landing_release_never_confirmed_test", 3.0);
    fixture.board.Frame(100.0, true);
    EXPECT_EQ(fixture.wait.executeTick(), BT::NodeStatus::RUNNING);
    fixture.board.Frame(101.0, true);
    fixture.board.Frame(102.0, true);
    fixture.board.Frame(102.9, true);
    EXPECT_EQ(fixture.wait.executeTick(), BT::NodeStatus::RUNNING) << "the configured 3 s, not timeout_ms";
    fixture.board.Frame(103.1, true);
    EXPECT_EQ(fixture.wait.executeTick(), BT::NodeStatus::FAILURE);
}

/*****************************************************************************/
// Fault injection for the release exercises (fault-release-confirm-timeout,
// fault-open-confirm-timeout): the real nodes, armed for reach_cable.
/*****************************************************************************/

namespace
{

void ArmReachCableFault(FaultKind kind)
{
    auto & injector = FaultInjector::Instance();
    injector.SetPermittedMission("fault-release-confirm-timeout");
    FaultSpec spec;
    spec.kind = kind;
    spec.mode = "reach_cable";
    spec.duration_s = 60.0;
    spec.count = 1;
    std::string error;
    ASSERT_TRUE(injector.Arm(spec, error)) << error;
    injector.SetActiveMode("reach_cable");
}

}  // namespace

// release_hover_unconfirmed: the decision sees neither the board's OPEN nor
// PX4's own-thrust hover, so it fails at its deadline (the gripper is not
// opened); the fault is spent, and the next decision is the real one.
TEST_F(TreeSafety, InjectedReleaseHoverUnconfirmedFailsAtTheDeadline)
{
    ReleaseDecisionFixture fixture("release_decision_injected_test", 3.0);
    ArmReachCableFault(FaultKind::ReleaseHoverUnconfirmed);
    fixture.board.Frame(100.0, false);
    fixture.Px4(100.0, false, 0.5);
    EXPECT_EQ(fixture.decision.executeTick(), BT::NodeStatus::RUNNING) << "an OPEN frame does not decide";
    EXPECT_FALSE(FaultInjector::Instance().AnyArmed()) << "spent at the decision's start";
    fixture.board.Frame(101.5, false);
    fixture.Px4(101.5, false, 0.5);
    EXPECT_EQ(fixture.decision.executeTick(), BT::NodeStatus::RUNNING) << "own-thrust hover held 1.5 s is not seen";
    fixture.board.Frame(103.1, false);
    fixture.Px4(103.1, false, 0.5);
    EXPECT_EQ(fixture.decision.executeTick(), BT::NodeStatus::FAILURE);

    fixture.decision.haltNode();  // the tree resets it before the next decision
    fixture.board.Set(104.0);
    EXPECT_EQ(fixture.decision.executeTick(), BT::NodeStatus::RUNNING) << "the next decision waits for a frame";
    fixture.board.Frame(104.5, false);
    EXPECT_EQ(fixture.decision.executeTick(), BT::NodeStatus::SUCCESS) << "the next decision: the real OPEN";
}

// release_open_unconfirmed: the board's release confirmation is not seen,
// so the wait fails at the configured deadline; the next wait is the real one.
TEST_F(TreeSafety, InjectedReleaseOpenUnconfirmedTimesOut)
{
    ReleaseConfirmedFixture fixture("cable_landing_release_injected_test", 3.0);
    ArmReachCableFault(FaultKind::ReleaseOpenUnconfirmed);
    fixture.board.Frame(100.0, false);
    EXPECT_EQ(fixture.wait.executeTick(), BT::NodeStatus::RUNNING);
    EXPECT_FALSE(FaultInjector::Instance().AnyArmed()) << "spent at the wait's start";
    fixture.board.Frame(101.0, false);
    fixture.board.Frame(102.0, false);
    fixture.board.Set(102.5);
    EXPECT_EQ(fixture.wait.executeTick(), BT::NodeStatus::RUNNING) << "confirmed OPEN frames are not seen";
    fixture.board.Frame(103.1, false);
    EXPECT_EQ(fixture.wait.executeTick(), BT::NodeStatus::FAILURE);

    fixture.wait.haltNode();  // the tree resets it before the next wait
    fixture.board.Set(103.5);
    EXPECT_EQ(fixture.wait.executeTick(), BT::NodeStatus::RUNNING) << "the next wait starts (the OPEN command)";
    fixture.board.Frame(104.0, false);
    fixture.board.Frame(105.0, false);
    EXPECT_EQ(fixture.wait.executeTick(), BT::NodeStatus::RUNNING) << "the next wait: confirmed, not yet held";
    fixture.board.Set(105.25);
    EXPECT_EQ(fixture.wait.executeTick(), BT::NodeStatus::SUCCESS);
}

// Not armed for the active mode (leave_cable): the real decision.
TEST_F(TreeSafety, ReleaseFaultsApplyOnlyInTheirMode)
{
    ReleaseDecisionFixture fixture("release_decision_injected_other_mode_test");
    ArmReachCableFault(FaultKind::ReleaseHoverUnconfirmed);
    FaultInjector::Instance().SetActiveMode("leave_cable");
    fixture.board.Frame(100.0, false);
    EXPECT_EQ(fixture.decision.executeTick(), BT::NodeStatus::RUNNING) << "the frame predates the decision";
    fixture.board.Frame(100.5, false);
    EXPECT_EQ(fixture.decision.executeTick(), BT::NodeStatus::SUCCESS);
    EXPECT_TRUE(FaultInjector::Instance().AnyArmed());
}
