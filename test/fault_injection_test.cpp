// Fault injection for the fallback exercises (fault-* missions): the
// injector is off unless a fault-* mission arms it, bounded, mode-scoped and
// cleared at the end of a run; the production nodes behave as before without
// it and take their fallback inputs from it when armed.

#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <thread>

#include <gtest/gtest.h>

#include <behaviortree_cpp/bt_factory.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>

#include <magnetic_charger_gripper_interfaces/msg/charger_status.hpp>
#include <iii_drone_mission/behavior/action_nodes/cable_charging_monitor_action_node.hpp>
#include <iii_drone_mission/behavior/action_nodes/cable_landing_maneuver_action_node.hpp>
#include <iii_drone_mission/behavior/action_nodes/cable_takeoff_maneuver_action_node.hpp>
#include <iii_drone_mission/behavior/action_nodes/inject_fault_action_node.hpp>
#include <iii_drone_mission/behavior/action_nodes/runtime_intent_action_nodes.hpp>
#include <iii_drone_mission/behavior/behavior_node_registry.hpp>
#include <iii_drone_mission/behavior/gripper_safety_nodes.hpp>
#include <iii_drone_mission/behavior/condition_nodes/battery_recharge_condition_node.hpp>
#include <iii_drone_mission/behavior/condition_nodes/maneuver_action_status_nodes.hpp>
#include <iii_drone_mission/behavior/condition_nodes/px4_battery_warning_condition_node.hpp>
#include <iii_drone_mission/mission/fault_injector.hpp>
#include <iii_drone_mission/mission/mission_catalog.hpp>
#include <iii_drone_mission/mission/mission_specification.hpp>
#include <iii_drone_mission/mission/runtime_intent_buffer.hpp>
#include "ros_test_isolation.hpp"

using namespace std::chrono_literals;
using iii_drone::mission::FaultInjector;
using iii_drone::mission::FaultKind;
using iii_drone::mission::FaultKindFromName;
using iii_drone::mission::FaultKindName;
using iii_drone::mission::FaultKindNames;
using iii_drone::mission::FaultSpec;

namespace
{

// A steady clock the tests advance by hand.
struct FakeClock
{
    FaultInjector::Clock::time_point now{std::chrono::seconds(1000)};
    FaultInjector::ClockFunction function()
    {
        return [this]() { return now; };
    }
};

FaultSpec Spec(FaultKind kind, const std::string & mode, double duration_s, double delay_s = 0.0, int count = 0)
{
    FaultSpec spec;
    spec.kind = kind;
    spec.mode = mode;
    spec.duration_s = duration_s;
    spec.delay_s = delay_s;
    spec.count = count;
    return spec;
}

const FaultKind kAllKinds[] = {
    FaultKind::BatteryVoltageLow, FaultKind::BatteryVoltageMissing, FaultKind::ChargerStatusMissing,
    FaultKind::PowerlineNotDetected, FaultKind::CableYawUnsettled, FaultKind::CableLandingAborted,
    FaultKind::CableTakeoffRejected, FaultKind::CurrentStateUnavailable,
    FaultKind::OperatorIntent, FaultKind::GripperCloseNotSent, FaultKind::CablePushFailed,
    FaultKind::ReleaseThrustDrop, FaultKind::ReleaseHoverUnconfirmed, FaultKind::ReleaseOpenUnconfirmed,
};

// The process-wide injector the production nodes consult: every test starts
// and ends with it off.
class ProcessInjector : public ::testing::Test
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
    static void ArmInMode(const FaultSpec & spec, const std::string & mission = "fault-test")
    {
        auto & injector = FaultInjector::Instance();
        injector.SetPermittedMission(mission);
        std::string error;
        ASSERT_TRUE(injector.Arm(spec, error)) << error;
        injector.SetActiveMode(spec.mode);
    }
};

}  // namespace

/*****************************************************************************/
// FaultInjector
/*****************************************************************************/

TEST(FaultInjector, NothingIsArmedByDefault)
{
    FakeClock clock;
    FaultInjector injector(clock.function());
    injector.SetActiveMode("inspection_demo");
    EXPECT_FALSE(injector.AnyArmed());
    for (const auto kind : kAllKinds) {
        EXPECT_FALSE(injector.Take(kind).has_value()) << FaultKindName(kind);
    }
    EXPECT_TRUE(injector.TakeDueIntents().empty());
    EXPECT_EQ(injector.ArmedCount(), 0U);
}

TEST(FaultInjector, KindNamesRoundTrip)
{
    EXPECT_EQ(FaultKindNames().size(), std::size(kAllKinds));
    for (const auto kind : kAllKinds) {
        const auto parsed = FaultKindFromName(FaultKindName(kind));
        ASSERT_TRUE(parsed.has_value());
        EXPECT_EQ(*parsed, kind);
    }
    EXPECT_FALSE(FaultKindFromName("disarm_motors").has_value());
}

TEST(FaultInjector, OnlyAFaultMissionMayArm)
{
    FakeClock clock;
    FaultInjector injector(clock.function());
    std::string error;
    const auto spec = Spec(FaultKind::PowerlineNotDetected, "reach_cable", 60.0);

    EXPECT_FALSE(injector.Arm(spec, error));
    EXPECT_NE(error.find("fault-*"), std::string::npos) << error;
    for (const std::string mission : {"inspection-production", "reach-charge-leave-experimental", "fault-", "field-hover"}) {
        injector.SetPermittedMission(mission);
        EXPECT_FALSE(injector.Permitted()) << mission;
        EXPECT_FALSE(injector.Arm(spec, error)) << mission;
    }
    EXPECT_FALSE(injector.AnyArmed());

    injector.SetPermittedMission("fault-powerline-not-detected");
    EXPECT_TRUE(injector.Permitted());
    EXPECT_TRUE(injector.Arm(spec, error)) << error;
    EXPECT_TRUE(injector.AnyArmed());
}

TEST(FaultInjector, EveryFaultIsBoundedAndValid)
{
    FakeClock clock;
    FaultInjector injector(clock.function());
    injector.SetPermittedMission("fault-test");
    std::string error;
    const double nan = std::numeric_limits<double>::quiet_NaN();

    EXPECT_FALSE(injector.Arm(Spec(FaultKind::CableYawUnsettled, "reach_cable", 0.0), error));
    EXPECT_FALSE(injector.Arm(Spec(FaultKind::CableYawUnsettled, "reach_cable", 900.5), error));
    EXPECT_FALSE(injector.Arm(Spec(FaultKind::CableYawUnsettled, "reach_cable", nan), error));
    EXPECT_FALSE(injector.Arm(Spec(FaultKind::CableYawUnsettled, "reach_cable", 60.0, 60.0), error));
    EXPECT_FALSE(injector.Arm(Spec(FaultKind::CableYawUnsettled, "reach_cable", 60.0, -1.0), error));
    EXPECT_FALSE(injector.Arm(Spec(FaultKind::CableYawUnsettled, "reach_cable", 60.0, 0.0, -1), error));
    EXPECT_FALSE(injector.Arm(Spec(FaultKind::CableYawUnsettled, "", 60.0), error));
    EXPECT_FALSE(injector.Arm(Spec(FaultKind::OperatorIntent, "cable_charging", 60.0), error));
    auto flagged = Spec(FaultKind::CableYawUnsettled, "reach_cable", 60.0);
    flagged.intent_flag = "charging.interrupt_requested";
    EXPECT_FALSE(injector.Arm(flagged, error));
    EXPECT_FALSE(injector.AnyArmed());

    EXPECT_TRUE(injector.Arm(Spec(FaultKind::CableYawUnsettled, "reach_cable", FaultInjector::kMaxDurationS), error)) << error;
}

TEST(FaultInjector, AppliesOnlyInItsMode)
{
    FakeClock clock;
    FaultInjector injector(clock.function());
    injector.SetPermittedMission("fault-test");
    std::string error;
    ASSERT_TRUE(injector.Arm(Spec(FaultKind::PowerlineNotDetected, "reach_cable", 60.0), error));

    EXPECT_FALSE(injector.Take(FaultKind::PowerlineNotDetected).has_value());  // no mode yet
    injector.SetActiveMode("inspection_demo");
    EXPECT_FALSE(injector.Take(FaultKind::PowerlineNotDetected).has_value());
    injector.SetActiveMode("reach_cable");
    EXPECT_FALSE(injector.Take(FaultKind::CableYawUnsettled).has_value());  // another kind
    EXPECT_TRUE(injector.Take(FaultKind::PowerlineNotDetected).has_value());
}

TEST(FaultInjector, StartsAfterItsDelayFromTheFirstConsultAndEndsAtItsDeadline)
{
    FakeClock clock;
    FaultInjector injector(clock.function());
    injector.SetPermittedMission("fault-test");
    injector.SetActiveMode("inspection_demo");
    std::string error;
    ASSERT_TRUE(injector.Arm(Spec(FaultKind::BatteryVoltageMissing, "inspection_demo", 100.0, 30.0), error));

    clock.now += 10s;  // first consult, 10 s after arming
    EXPECT_FALSE(injector.Take(FaultKind::BatteryVoltageMissing).has_value());
    clock.now += 29s;
    EXPECT_FALSE(injector.Take(FaultKind::BatteryVoltageMissing).has_value());
    clock.now += 1s;
    EXPECT_TRUE(injector.Take(FaultKind::BatteryVoltageMissing).has_value());
    clock.now += 59s;  // 99 s after arming
    EXPECT_TRUE(injector.Take(FaultKind::BatteryVoltageMissing).has_value());
    clock.now += 1s;   // the deadline: 100 s after arming
    EXPECT_FALSE(injector.Take(FaultKind::BatteryVoltageMissing).has_value());
    EXPECT_EQ(injector.ArmedCount(), 0U);
    EXPECT_FALSE(injector.AnyArmed());
}

TEST(FaultInjector, CountedFaultIsSpentAfterItsEffects)
{
    FakeClock clock;
    FaultInjector injector(clock.function());
    injector.SetPermittedMission("fault-test");
    injector.SetActiveMode("reach_cable");
    std::string error;
    ASSERT_TRUE(injector.Arm(Spec(FaultKind::CableLandingAborted, "reach_cable", 900.0, 0.0, 3), error));

    for (int effect = 1; effect <= 3; ++effect) {
        const auto taken = injector.Take(FaultKind::CableLandingAborted);
        ASSERT_TRUE(taken.has_value()) << effect;
        EXPECT_EQ(taken->effect_number, effect);
    }
    EXPECT_FALSE(injector.Take(FaultKind::CableLandingAborted).has_value());
    EXPECT_FALSE(injector.AnyArmed());
}

TEST(FaultInjector, SpendEndsTheFaultOfTheActiveMode)
{
    FakeClock clock;
    FaultInjector injector(clock.function());
    injector.SetPermittedMission("fault-test");
    injector.SetActiveMode("inspection_demo");
    std::string error;
    auto low = Spec(FaultKind::BatteryVoltageLow, "inspection_demo", 900.0);
    low.value = 10.0;
    ASSERT_TRUE(injector.Arm(low, error));
    const auto taken = injector.Take(FaultKind::BatteryVoltageLow);
    ASSERT_TRUE(taken.has_value());
    EXPECT_DOUBLE_EQ(taken->value, 10.0);

    injector.Spend(FaultKind::BatteryVoltageLow);
    EXPECT_FALSE(injector.Take(FaultKind::BatteryVoltageLow).has_value());
    EXPECT_FALSE(injector.AnyArmed());
}

TEST(FaultInjector, OperatorIntentsAreDueOnceInTheirMode)
{
    FakeClock clock;
    FaultInjector injector(clock.function());
    injector.SetPermittedMission("fault-test");
    std::string error;
    auto leave = Spec(FaultKind::OperatorIntent, "cable_charging", 900.0, 45.0);
    leave.intent_flag = "charging.interrupt_requested";
    ASSERT_TRUE(injector.Arm(leave, error)) << error;

    injector.SetActiveMode("inspection_demo");
    clock.now += 300s;
    EXPECT_TRUE(injector.TakeDueIntents().empty());
    EXPECT_FALSE(injector.Take(FaultKind::OperatorIntent).has_value());

    injector.SetActiveMode("cable_charging");
    EXPECT_TRUE(injector.TakeDueIntents().empty());  // the mode's first consult
    clock.now += 44s;
    EXPECT_TRUE(injector.TakeDueIntents().empty());
    clock.now += 1s;
    const auto due = injector.TakeDueIntents();
    ASSERT_EQ(due.size(), 1U);
    EXPECT_EQ(due.front().intent_flag, "charging.interrupt_requested");
    EXPECT_TRUE(injector.TakeDueIntents().empty());
    EXPECT_FALSE(injector.AnyArmed());
}

TEST(FaultInjector, ClearedWhenTheRunEndsAndWhenAnotherMissionIsSelected)
{
    FakeClock clock;
    FaultInjector injector(clock.function());
    injector.SetPermittedMission("fault-test");
    std::string error;
    ASSERT_TRUE(injector.Arm(Spec(FaultKind::CableLandingAborted, "reach_cable", 900.0), error));
    ASSERT_TRUE(injector.Arm(Spec(FaultKind::CableYawUnsettled, "reach_cable", 900.0), error));
    injector.SetActiveMode("reach_cable");

    // The executor's run ends (completion, Hold, failure, deactivation).
    EXPECT_EQ(injector.ClearAll(), 2U);
    EXPECT_FALSE(injector.AnyArmed());
    injector.SetActiveMode("reach_cable");
    EXPECT_FALSE(injector.Take(FaultKind::CableLandingAborted).has_value());

    ASSERT_TRUE(injector.Arm(Spec(FaultKind::CableLandingAborted, "reach_cable", 900.0), error));
    injector.SetPermittedMission("inspection-production");
    EXPECT_FALSE(injector.AnyArmed());
    injector.SetActiveMode("reach_cable");
    EXPECT_FALSE(injector.Take(FaultKind::CableLandingAborted).has_value());
}

/*****************************************************************************/
// InjectFault behavior node
/*****************************************************************************/

namespace
{

BT::NodeStatus TickInjectFault(const std::string & attributes)
{
    BT::BehaviorTreeFactory factory;
    factory.registerNodeType<iii_drone::behavior::InjectFaultActionNode>("InjectFault", std::shared_ptr<rclcpp::Node>());
    auto tree = factory.createTreeFromText(
        "<root BTCPP_format=\"4\" main_tree_to_execute=\"Main\"><BehaviorTree ID=\"Main\">"
        "<InjectFault " + attributes + "/></BehaviorTree></root>");
    return tree.tickWhileRunning();
}

}  // namespace

TEST_F(ProcessInjector, InjectFaultArmsOnlyInAFaultMission)
{
    const std::string attributes = "fault=\"cable_yaw_unsettled\" mode=\"reach_cable\" duration_s=\"600\"";
    FaultInjector::Instance().SetPermittedMission("inspection-production");
    EXPECT_EQ(TickInjectFault(attributes), BT::NodeStatus::FAILURE);
    EXPECT_FALSE(FaultInjector::Instance().AnyArmed());

    FaultInjector::Instance().SetPermittedMission("fault-cable-yaw-unsettled");
    EXPECT_EQ(TickInjectFault(attributes), BT::NodeStatus::SUCCESS);
    EXPECT_EQ(FaultInjector::Instance().ArmedCount(), 1U);
}

TEST_F(ProcessInjector, InjectFaultRefusesUnknownOrUnboundedFaults)
{
    FaultInjector::Instance().SetPermittedMission("fault-test");
    EXPECT_EQ(TickInjectFault("fault=\"disarm\" mode=\"reach_cable\" duration_s=\"60\""), BT::NodeStatus::FAILURE);
    EXPECT_EQ(TickInjectFault("fault=\"cable_yaw_unsettled\" mode=\"reach_cable\""), BT::NodeStatus::FAILURE);
    EXPECT_EQ(TickInjectFault("fault=\"cable_yaw_unsettled\" mode=\"reach_cable\" duration_s=\"3600\""), BT::NodeStatus::FAILURE);
    EXPECT_EQ(TickInjectFault("fault=\"operator_intent\" mode=\"cable_charging\" duration_s=\"60\""), BT::NodeStatus::FAILURE);
    EXPECT_FALSE(FaultInjector::Instance().AnyArmed());
}

/*****************************************************************************/
// Production nodes: unchanged without a fault, the fault's input with one
/*****************************************************************************/

TEST_F(ProcessInjector, BatteryCheckTriggersOnAnInjectedLowVoltageOnlyWhileArmed)
{
    auto node = std::make_shared<rclcpp::Node>("fault_injection_battery_test");
    BT::NodeConfig config;
    config.blackboard = BT::Blackboard::create();
    config.input_ports["battery_voltage_debounce_s"] = "0";
    iii_drone::behavior::ShouldRechargeBatteryLowConditionNode check("battery_low", config, node, nullptr);

    // No charger voltage and nothing armed: no recharge, as before.
    EXPECT_EQ(check.executeTick(), BT::NodeStatus::FAILURE);
    EXPECT_EQ(check.executeTick(), BT::NodeStatus::FAILURE);

    // Armed for another mode: still nothing.
    auto low = Spec(FaultKind::BatteryVoltageLow, "inspection_demo", 60.0);
    low.value = 10.0;
    ArmInMode(low);
    FaultInjector::Instance().SetActiveMode("reach_cable");
    EXPECT_EQ(check.executeTick(), BT::NodeStatus::FAILURE);

    // In its mode: the injected 10 V is below the 14 V default threshold;
    // the first low sample starts the (zero) debounce.
    FaultInjector::Instance().SetActiveMode("inspection_demo");
    EXPECT_EQ(check.executeTick(), BT::NodeStatus::FAILURE);
    EXPECT_EQ(check.executeTick(), BT::NodeStatus::SUCCESS);
    // The recharge it was armed for started: the fault is spent.
    EXPECT_FALSE(FaultInjector::Instance().AnyArmed());
    EXPECT_EQ(check.executeTick(), BT::NodeStatus::FAILURE);
}

TEST_F(ProcessInjector, ChargingMonitorWaitsWhileTheChargerStatusIsWithheld)
{
    auto node = std::make_shared<rclcpp::Node>("fault_injection_charging_test");
    auto global = BT::Blackboard::create();
    BT::NodeConfig config;
    config.blackboard = BT::Blackboard::create(global);
    config.input_ports["minimum_stay_on_cable_s"] = "0";
    auto publisher = node->create_publisher<magnetic_charger_gripper_interfaces::msg::ChargerStatus>(
        "/payload/charger_gripper/charger_status", rclcpp::QoS(1).best_effort());
    iii_drone::behavior::CableChargingMonitorActionNode monitor("charge_monitor", config, node, nullptr, global);
    magnetic_charger_gripper_interfaces::msg::ChargerStatus status;
    status.charger_status = status.CHARGER_STATUS_FULLY_CHARGED;

    bool observed_full = false;
    for (int attempt = 0; attempt < 50 && !observed_full; ++attempt) {
        publisher->publish(status);
        rclcpp::spin_some(node);
        observed_full = monitor.onStart() == BT::NodeStatus::SUCCESS;
        if (!observed_full) std::this_thread::sleep_for(20ms);
    }
    ASSERT_TRUE(observed_full);  // nothing armed: as before

    ArmInMode(Spec(FaultKind::ChargerStatusMissing, "cable_charging", 60.0));
    EXPECT_EQ(monitor.onStart(), BT::NodeStatus::RUNNING);

    FaultInjector::Instance().ClearAll();
    EXPECT_EQ(monitor.onStart(), BT::NodeStatus::SUCCESS);
}

TEST_F(ProcessInjector, InjectedOperatorIntentAppliesLikeAGroundIntent)
{
    auto node = std::make_shared<rclcpp::Node>("fault_injection_intent_test");
    auto global = BT::Blackboard::create();
    BT::NodeConfig config;
    config.blackboard = BT::Blackboard::create(global);
    auto buffer = std::make_shared<iii_drone::mission::RuntimeIntentBuffer>();
    iii_drone::behavior::ApplyPendingIntentUpdatesActionNode apply("apply", config, buffer, global, node);

    EXPECT_EQ(apply.executeTick(), BT::NodeStatus::SUCCESS);
    bool flag = false;
    EXPECT_FALSE(global->get("charging.interrupt_requested", flag));

    auto leave = Spec(FaultKind::OperatorIntent, "cable_charging", 60.0);
    leave.intent_flag = "charging.interrupt_requested";
    ArmInMode(leave);
    EXPECT_EQ(apply.executeTick(), BT::NodeStatus::SUCCESS);
    ASSERT_TRUE(global->get("charging.interrupt_requested", flag));
    EXPECT_TRUE(flag);
    EXPECT_FALSE(FaultInjector::Instance().AnyArmed());
}

namespace
{

// The reach-cable landing retry: RetryUntilSuccessfulOnAborted around a
// fallback whose abort branch fails after seeing ACTION_ABORTED (as the
// production tree's CableTakeoff retry and gripper check do).
const char * kLandingRetryTree = R"(
<root BTCPP_format="4" main_tree_to_execute="Main">
  <BehaviorTree ID="Main">
    <RetryUntilSuccessfulOnAborted num_attempts="3" terminal_state="{landing_terminal_state}">
      <Fallback>
        <CableLanding target_cable_id="1" terminal_state="{landing_terminal_state}"/>
        <Sequence>
          <StringEquals value="{landing_terminal_state}" expected="ACTION_ABORTED"/>
          <AlwaysFailure/>
        </Sequence>
      </Fallback>
    </RetryUntilSuccessfulOnAborted>
  </BehaviorTree>
</root>)";

}  // namespace

TEST_F(ProcessInjector, InjectedLandingAbortsAreRetriedUpToTheLimitWithoutAGoal)
{
    auto node = std::make_shared<rclcpp::Node>("fault_injection_landing_test");
    BT::RosNodeParams params(node, "/fault_injection_test/no_cable_landing_server");
    params.server_timeout = 100ms;
    params.wait_for_server_timeout = 100ms;
    BT::BehaviorTreeFactory factory;
    factory.registerNodeType<iii_drone::behavior::CableLandingManeuverActionNode>(
        "CableLanding", params, iii_drone::control::maneuver::ManeuverReferenceClient::SharedPtr());
    factory.registerNodeType<iii_drone::behavior::StringEqualsConditionNode>("StringEquals");
    factory.registerNodeType<iii_drone::behavior::RetryUntilSuccessfulOnAbortedDecorator>(
        "RetryUntilSuccessfulOnAborted");

    ArmInMode(Spec(FaultKind::CableLandingAborted, "reach_cable", 60.0, 0.0, 3));
    auto tree = factory.createTreeFromText(kLandingRetryTree);
    // Three accepted-then-aborted landings, then the retry limit.
    EXPECT_EQ(tree.tickWhileRunning(1ms), BT::NodeStatus::FAILURE);
    EXPECT_FALSE(FaultInjector::Instance().AnyArmed());
    std::string terminal_state;
    ASSERT_TRUE(tree.rootBlackboard()->get("landing_terminal_state", terminal_state));
    EXPECT_EQ(terminal_state, "ACTION_ABORTED");
}

TEST_F(ProcessInjector, HaltingAnInjectedLandingDropsTheInjectedAbort)
{
    auto node = std::make_shared<rclcpp::Node>("fault_injection_landing_halt_test");
    BT::RosNodeParams params(node, "/fault_injection_test/no_cable_landing_server");
    params.server_timeout = 100ms;
    params.wait_for_server_timeout = 100ms;
    BT::BehaviorTreeFactory factory;
    factory.registerNodeType<iii_drone::behavior::CableLandingManeuverActionNode>(
        "CableLanding", params, iii_drone::control::maneuver::ManeuverReferenceClient::SharedPtr());
    auto tree = factory.createTreeFromText(
        "<root BTCPP_format=\"4\" main_tree_to_execute=\"Main\"><BehaviorTree ID=\"Main\">"
        "<Sequence><CableLanding target_cable_id=\"1\" terminal_state=\"{terminal_state}\"/></Sequence>"
        "</BehaviorTree></root>");

    ArmInMode(Spec(FaultKind::CableLandingAborted, "reach_cable", 60.0, 0.0, 1));
    EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
    std::string terminal_state;
    ASSERT_TRUE(tree.rootBlackboard()->get("terminal_state", terminal_state));
    EXPECT_EQ(terminal_state, "ACCEPTED");

    // Halted (e.g. Mission Exit) before it reported the abort: nothing was
    // sent and nothing is left pending; a later attempt starts afresh
    // (a leaked abort would report ACTION_ABORTED on its first tick).
    tree.haltTree();
    EXPECT_FALSE(FaultInjector::Instance().AnyArmed());
    ArmInMode(Spec(FaultKind::CableLandingAborted, "reach_cable", 60.0, 0.0, 1));
    EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
    ASSERT_TRUE(tree.rootBlackboard()->get("terminal_state", terminal_state));
    EXPECT_EQ(terminal_state, "ACCEPTED");
    EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::FAILURE);
    ASSERT_TRUE(tree.rootBlackboard()->get("terminal_state", terminal_state));
    EXPECT_EQ(terminal_state, "ACTION_ABORTED");
}

namespace
{

// The production reach_cable tree (LandOnCableCoreTree, as installed in the
// catalog) with every III node a scripted stand-in, except the real
// CableLanding (aborting by fault injection), StringEquals and
// RetryUntilSuccessfulOnAborted. Stand-ins succeed unless scripted; ticks
// are counted by node instance name.
struct NodeScript
{
    std::map<std::string, int> ticks;
    std::map<std::string, std::function<BT::NodeStatus(int)>> outcome;
};

class ScriptedNode : public BT::SyncActionNode
{
public:
    ScriptedNode(const std::string & name, const BT::NodeConfig & config, NodeScript * script)
    : BT::SyncActionNode(name, config), script_(script) {}

    BT::NodeStatus tick() override
    {
        const int count = ++script_->ticks[name()];
        const auto found = script_->outcome.find(name());
        return found == script_->outcome.end() ? BT::NodeStatus::SUCCESS : found->second(count);
    }

private:
    NodeScript * script_;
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

BT::Tree ProductionLandOnCableTree(
    BT::BehaviorTreeFactory & factory,
    NodeScript & script,
    const std::shared_ptr<rclcpp::Node> & node)
{
    for (const auto & manifest : iii_drone::behavior::CustomBehaviorNodeManifests()) {
        const auto & id = manifest.registration_ID;
        if (id == "CableLanding" || id == "StringEquals" || id == "RetryUntilSuccessfulOnAborted" ||
            id == "CableLandingAttempts") {
            continue;
        }
        if (manifest.type == BT::NodeType::ACTION || manifest.type == BT::NodeType::CONDITION) {
            factory.registerBuilder(manifest, [&script](const std::string & name, const BT::NodeConfig & config) {
                return std::make_unique<ScriptedNode>(name, config, &script);
            });
        } else if (manifest.type == BT::NodeType::DECORATOR) {
            factory.registerBuilder(manifest, [](const std::string & name, const BT::NodeConfig & config) {
                return std::make_unique<PassThroughDecorator>(name, config);
            });
        }
    }
    BT::RosNodeParams params(node, "/fault_injection_test/no_cable_landing_server");
    params.server_timeout = 100ms;
    params.wait_for_server_timeout = 100ms;
    factory.registerNodeType<iii_drone::behavior::CableLandingManeuverActionNode>(
        "CableLanding", params, iii_drone::control::maneuver::ManeuverReferenceClient::SharedPtr());
    factory.registerNodeType<iii_drone::behavior::StringEqualsConditionNode>("StringEquals");
    factory.registerNodeType<iii_drone::behavior::RetryUntilSuccessfulOnAbortedDecorator>(
        "RetryUntilSuccessfulOnAborted");
    // The production attempt limit (/behavior/cable_landing_max_attempts default 3).
    auto attempts_configuration = std::make_shared<iii_drone::configuration::Configuration>(
        "cable_landing_attempts_decorator",
        std::vector<iii_drone::configuration::configuration_entry_t>{
            {iii_drone::behavior::CableLandingAttemptsDecorator::kMaxAttemptsParameter,
             rclcpp::ParameterType::PARAMETER_INTEGER}},
        [](const std::string & name) { return rclcpp::Parameter(name, 3); });
    factory.registerNodeType<iii_drone::behavior::CableLandingAttemptsDecorator>(
        "CableLandingAttempts", node, attempts_configuration);

    const auto catalog = iii_drone::mission::MissionCatalog::LoadInstalled();
    const iii_drone::mission::MissionSpecification specification(
        catalog, catalog->entryForProfile("inspection-production", "real"), nullptr);
    factory.registerBehaviorTreeFromFile(
        specification.GetMissionSpecificationEntry("reach_cable").behavior_tree_xml_file);

    auto blackboard = BT::Blackboard::create();
    blackboard->set("target_cable_id", 1);
    return factory.createTree("LandOnCableCoreTree", blackboard);
}

}  // namespace

// Injected aborts (fault-cable-landing-abort) through the real CableLanding:
// every aborted landing is followed by the release decision and the OPEN,
// the next attempt flies back to the staging position (never CableTakeoff),
// and after the third (the production limit) the aircraft flies back to the
// staging position and the mode fails there.
TEST_F(ProcessInjector, ReachCableAbortedLandingsRetryFromTheStagingPositionUpToTheLimit)
{
    auto node = std::make_shared<rclcpp::Node>("fault_injection_reach_cable_abort_limit_test");
    BT::BehaviorTreeFactory factory;
    NodeScript script;
    auto tree = ProductionLandOnCableTree(factory, script, node);
    // Not yet at the staging pose: the alignment FlyToPosition runs.
    script.outcome["already_aligned_at_staging"] = [](int) { return BT::NodeStatus::FAILURE; };

    ArmInMode(Spec(FaultKind::CableLandingAborted, "reach_cable", 60.0, 0.0, 4));
    EXPECT_EQ(tree.tickWhileRunning(1ms), BT::NodeStatus::FAILURE);

    EXPECT_EQ(FaultInjector::Instance().ArmedCount(), 1U);  // the fourth abort was never needed
    EXPECT_EQ(script.ticks["fly_to_position"], 1) << "the approach runs once";
    EXPECT_EQ(script.ticks["gripper_command_close"], 3);
    EXPECT_EQ(script.ticks["release_decision_after_failed_cable_landing"], 3);
    EXPECT_EQ(script.ticks["gripper_command_open_after_failed_cable_landing"], 3);
    EXPECT_EQ(script.ticks["return_to_staging_under_cable"], 2);
    EXPECT_EQ(script.ticks["fly_to_staging_after_the_last_attempt"], 1);
    EXPECT_EQ(script.ticks["cable_takeoff_retry"], 0);
    EXPECT_EQ(script.ticks["hover_on_cable"], 0);
    std::string terminal_state;
    ASSERT_TRUE(tree.rootBlackboard()->get("landing_terminal_state", terminal_state));
    EXPECT_EQ(terminal_state, "ACTION_ABORTED");
}

// An attempt that fails before its CableLanding (here: the return to the
// staging position) ends the attempts: no further landing, the gripper is
// secured and the mode fails where the aircraft is.
TEST_F(ProcessInjector, ReachCableAttemptFailingBeforeItsLandingEndsTheAttempts)
{
    auto node = std::make_shared<rclcpp::Node>("fault_injection_reach_cable_stale_abort_test");
    BT::BehaviorTreeFactory factory;
    NodeScript script;
    script.outcome["return_to_staging_under_cable"] = [](int) { return BT::NodeStatus::FAILURE; };
    auto tree = ProductionLandOnCableTree(factory, script, node);

    ArmInMode(Spec(FaultKind::CableLandingAborted, "reach_cable", 60.0, 0.0, 2));
    EXPECT_EQ(tree.tickWhileRunning(1ms), BT::NodeStatus::FAILURE);

    EXPECT_EQ(FaultInjector::Instance().ArmedCount(), 1U) << "one landing only";
    EXPECT_EQ(script.ticks["gripper_command_close"], 1);
    EXPECT_EQ(script.ticks["return_to_staging_under_cable"], 1);
    EXPECT_EQ(script.ticks["release_decision_after_failed_approach"], 1);
    EXPECT_EQ(script.ticks["fly_to_staging_after_the_last_attempt"], 0);
    EXPECT_EQ(script.ticks["cable_takeoff_retry"], 0);
}

TEST_F(ProcessInjector, InjectedTakeoffRejectionFailsWithoutAGoal)
{
    auto node = std::make_shared<rclcpp::Node>("fault_injection_takeoff_test");
    BT::RosNodeParams params(node, "/fault_injection_test/no_cable_takeoff_server");
    params.server_timeout = 100ms;
    params.wait_for_server_timeout = 100ms;
    BT::NodeConfig config;
    config.blackboard = BT::Blackboard::create();
    config.input_ports["target_cable_id"] = "1";
    config.output_ports["terminal_state"] = "{terminal_state}";
    iii_drone::behavior::CableTakeoffManeuverActionNode takeoff("cable_takeoff", config, params, nullptr, nullptr);

    ArmInMode(Spec(FaultKind::CableTakeoffRejected, "leave_cable", 60.0, 0.0, 1));
    EXPECT_EQ(takeoff.executeTick(), BT::NodeStatus::FAILURE);
    std::string terminal_state;
    ASSERT_TRUE(config.blackboard->get("terminal_state", terminal_state));
    EXPECT_EQ(terminal_state, "GOAL_REJECTED_BY_SERVER");
    EXPECT_FALSE(FaultInjector::Instance().AnyArmed());
}

/*****************************************************************************/
// PX4BatteryWarning (field-endurance-hover)
/*****************************************************************************/

TEST(PX4BatteryWarning, SucceedsFromTheRequestedWarningOfAConnectedBattery)
{
    using iii_drone::behavior::PX4BatteryWarningConditionNode;
    px4_msgs::msg::BatteryStatus status;
    status.connected = true;
    status.warning = px4_msgs::msg::BatteryStatus::WARNING_NONE;
    EXPECT_FALSE(PX4BatteryWarningConditionNode::WarningReached(status, 1));
    status.warning = px4_msgs::msg::BatteryStatus::WARNING_LOW;
    EXPECT_TRUE(PX4BatteryWarningConditionNode::WarningReached(status, 1));
    EXPECT_TRUE(PX4BatteryWarningConditionNode::WarningReached(status, 0));  // never below low
    EXPECT_FALSE(PX4BatteryWarningConditionNode::WarningReached(status, 2));
    status.warning = px4_msgs::msg::BatteryStatus::WARNING_CRITICAL;
    EXPECT_TRUE(PX4BatteryWarningConditionNode::WarningReached(status, 2));
    status.connected = false;
    EXPECT_FALSE(PX4BatteryWarningConditionNode::WarningReached(status, 1));
}
