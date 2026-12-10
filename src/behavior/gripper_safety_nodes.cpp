/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <iii_drone_mission/behavior/gripper_safety_nodes.hpp>
#include <iii_drone_core/utils/vehicle_clock.hpp>

#include <iii_drone_mission/mission/fault_injector.hpp>

#include <cmath>

using namespace iii_drone::behavior;
using namespace iii_drone::behavior::gripper_safety;
using namespace BT;

namespace {

constexpr double kFailureLogPeriodS = 1.0;

bool LogDue(std::optional<rclcpp::Time> & last, const rclcpp::Time & now) {
    if (last && (now - *last).seconds() < kFailureLogPeriodS) return false;
    last = now;
    return true;
}

}  // namespace

/*****************************************************************************/
// VerifyGripperCommanded
/*****************************************************************************/

VerifyGripperCommandedConditionNode::VerifyGripperCommandedConditionNode(
    const std::string & name,
    const NodeConfig & config,
    rclcpp::Node::SharedPtr node
) : ConditionNode(name, config),
    node_(node),
    commanded_(
        *node_,
        "/payload/charger_gripper/gripper_commanded",
        rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local()
    ) {}

PortsList VerifyGripperCommandedConditionNode::providedPorts() {
    return {
        InputPort<std::string>(
            "command", "close",
            "The command the charger/gripper node must be sending: close (gripper armed) or open")
    };
}

std::string VerifyGripperCommandedConditionNode::refusal(const rclcpp::Time & now, std::uint8_t command) const {
    const auto sample = commanded_.latest();
    return CommandedRefusal(
        sample.has_value(),
        sample ? sample->message : GripperCommandState(),
        sample ? sample->receive_time : now,
        sample ? sample->sequence : 0,
        now,
        command);
}

NodeStatus VerifyGripperCommandedConditionNode::tick() {
    std::string command_name = "close";
    getInput("command", command_name);
    std::uint8_t command = GripperCommandState::COMMAND_UNKNOWN;
    if (command_name == "close") {
        command = GripperCommandState::COMMAND_CLOSE;
    } else if (command_name == "open") {
        command = GripperCommandState::COMMAND_OPEN;
    } else {
        RCLCPP_ERROR(  // log: once-per-goal (returns FAILURE)
            node_->get_logger(),
            "VerifyGripperCommandedConditionNode::tick(): %s: command must be close or open, got '%s'",
            name().c_str(), command_name.c_str());
        return NodeStatus::FAILURE;
    }

    const rclcpp::Time now = node_->get_clock()->now();
    const std::string reason = refusal(now, command);
    if (reason.empty()) {
        RCLCPP_INFO(  // log: once-per-goal (returns SUCCESS)
            node_->get_logger(),
            "VerifyGripperCommandedConditionNode::tick(): %s: the charger/gripper node commands %s.",
            name().c_str(), CommandName(command));
        last_failure_log_.reset();
        return NodeStatus::SUCCESS;
    }
    if (LogDue(last_failure_log_, now)) {
        RCLCPP_WARN(  // log: once-per-goal (returns FAILURE)
            node_->get_logger(),
            "VerifyGripperCommandedConditionNode::tick(): %s: gripper %s not verified: %s",
            name().c_str(), CommandName(command), reason.c_str());
    }
    return NodeStatus::FAILURE;
}

/*****************************************************************************/
// CableReleaseGate
/*****************************************************************************/

CableReleaseGateActionNode::CableReleaseGateActionNode(
    const std::string & name,
    const NodeConfig & config,
    rclcpp::Node::SharedPtr node
) : StatefulActionNode(name, config),
    node_(node),
    px4_(*node_),
    start_time_(0, 0, node_->get_clock()->get_clock_type()) {}

PortsList CableReleaseGateActionNode::providedPorts() {
    return {
        InputPort<int>("hold_ms", 1000, "How long every release condition must hold without interruption"),
        InputPort<int>("timeout_ms", 10000, "Fail when the conditions do not hold within this time"),
        InputPort<double>(
            "hover_thrust_fraction", kReleaseHoverThrustFraction,
            "Minimum PX4 thrust as a fraction of the hover thrust (measured, else PX4's assumed)")
    };
}

NodeStatus CableReleaseGateActionNode::onStart() {
    int hold_ms = 1000;
    int timeout_ms = 10000;
    getInput("hold_ms", hold_ms);
    getInput("timeout_ms", timeout_ms);
    getInput("hover_thrust_fraction", hover_thrust_fraction_);
    if (hold_ms < 0 || timeout_ms <= hold_ms || !(hover_thrust_fraction_ >= kReleaseHoverThrustFraction)) {
        RCLCPP_ERROR(
            node_->get_logger(),
            "CableReleaseGateActionNode::onStart(): %s: need 0 <= hold_ms < timeout_ms and "
            "hover_thrust_fraction >= %.2f, got %d, %d and %.2f",
            name().c_str(), kReleaseHoverThrustFraction, hold_ms, timeout_ms, hover_thrust_fraction_);
        return NodeStatus::FAILURE;
    }

    // Fault injection (fault-* missions only): the release push reported as
    // not established, for the failed-push branch (stay on the cable).
    auto & injector = iii_drone::mission::FaultInjector::Instance();
    if (injector.AnyArmed() && injector.Take(iii_drone::mission::FaultKind::CablePushFailed)) {
        RCLCPP_WARN(
            node_->get_logger(),
            "FAULT INJECTION cable_push_failed: %s: reporting the release gate failed (push not established)",
            name().c_str());
        return NodeStatus::FAILURE;
    }

    hold_s_ = hold_ms / 1000.0;
    timeout_s_ = timeout_ms / 1000.0;
    start_time_ = node_->get_clock()->now();
    ready_since_.reset();
    last_refusal_.clear();
    return onRunning();
}

NodeStatus CableReleaseGateActionNode::onRunning() {
    const rclcpp::Time now = node_->get_clock()->now();
    const auto evidence = px4_.snapshot();
    const std::string refusal = ReleaseGateRefusal(
        evidence, now, hover_thrust_fraction_, kMinTimeSinceTakeoffS);

    if (refusal.empty()) {
        if (!ready_since_) ready_since_ = now;
        if ((now - *ready_since_).seconds() >= hold_s_) {
            RCLCPP_INFO(  // log: once-per-goal (returns SUCCESS)
                node_->get_logger(),
                "CableReleaseGateActionNode::onRunning(): %s: release permitted: PX4 armed and airborne for "
                "%.2f s, thrust %.3f >= %.3f (%.2f x hover %.3f), %.1f s since takeoff.",
                name().c_str(), (now - *ready_since_).seconds(),
                ThrustUp(evidence.setpoint->message), MinReleaseThrust(evidence, hover_thrust_fraction_),
                hover_thrust_fraction_, ReferenceHoverThrust(evidence), TimeSinceTakeoffS(evidence, now));
            return NodeStatus::SUCCESS;
        }
    } else {
        ready_since_.reset();
        last_refusal_ = refusal;
    }

    if ((now - start_time_).seconds() > timeout_s_) {
        RCLCPP_ERROR(  // log: once-per-goal (returns FAILURE)
            node_->get_logger(),
            "CableReleaseGateActionNode::onRunning(): %s: the gripper may not open: release conditions not "
            "held within %.1f s: %s",
            name().c_str(), timeout_s_, last_refusal_.empty() ? "held for less than hold_ms" : last_refusal_.c_str());
        return NodeStatus::FAILURE;
    }
    return NodeStatus::RUNNING;
}

void CableReleaseGateActionNode::onHalted() {
    ready_since_.reset();
}

/*****************************************************************************/
// GuardCableRelease
/*****************************************************************************/

GuardCableReleaseDecorator::GuardCableReleaseDecorator(
    const std::string & name,
    const NodeConfig & config,
    rclcpp::Node::SharedPtr node
) : DecoratorNode(name, config),
    node_(node),
    px4_(*node_) {}

PortsList GuardCableReleaseDecorator::providedPorts() {
    return {
        InputPort<std::string>(
            "takeoff_state", "",
            "The CableTakeoff terminal_state: the guard ends once it reads ACCEPTED or a later result"),
        InputPort<double>(
            "hover_thrust_fraction", kReleaseHoverThrustFraction,
            "Minimum PX4 thrust as a fraction of the hover thrust until the take-off is accepted"),
        InputPort<int>(
            "violation_hold_ms", 250,
            "How long a violation must persist before the guard re-closes (filters single samples)")
    };
}

bool GuardCableReleaseDecorator::TakeoffAccepted(const std::string & takeoff_state) {
    return takeoff_state == "ACCEPTED" || takeoff_state == "SUCCEEDED" ||
        takeoff_state == "ABORTED" || takeoff_state == "CANCELED";
}

void GuardCableReleaseDecorator::reset() {
    released_ = false;
    violation_since_.reset();
}

void GuardCableReleaseDecorator::halt() {
    reset();
    DecoratorNode::halt();
}

NodeStatus GuardCableReleaseDecorator::tick() {
    setStatus(NodeStatus::RUNNING);

    std::string takeoff_state;
    getInput("takeoff_state", takeoff_state);
    if (!released_ && TakeoffAccepted(takeoff_state)) {
        released_ = true;
        RCLCPP_INFO(  // log: edge released_
            node_->get_logger(),
            "GuardCableReleaseDecorator::tick(): %s: CableTakeoff accepted (%s): the release guard ends.",
            name().c_str(), takeoff_state.c_str());
    }

    if (!released_) {
        double fraction = kReleaseHoverThrustFraction;
        int hold_ms = 250;
        getInput("hover_thrust_fraction", fraction);
        getInput("violation_hold_ms", hold_ms);
        const rclcpp::Time now = node_->get_clock()->now();

        std::string violation;
        auto & injector = iii_drone::mission::FaultInjector::Instance();
        if (injector.AnyArmed() && injector.Take(iii_drone::mission::FaultKind::ReleaseThrustDrop)) {
            // Fault injection (fault-* missions only): as if PX4's thrust
            // dropped after the gripper opened.
            violation = "FAULT INJECTION release_thrust_drop: PX4 thrust reported below the release fraction";
            RCLCPP_WARN(node_->get_logger(), "%s: %s", name().c_str(), violation.c_str());  // log: once (the injected fault is spent)
            hold_ms = 0;
        } else {
            violation = ReleaseGuardViolation(px4_.snapshot(), now, fraction);
        }

        if (violation.empty()) {
            violation_since_.reset();
        } else {
            if (!violation_since_) violation_since_ = now;
            if ((now - *violation_since_).seconds() * 1000.0 >= hold_ms) {
                RCLCPP_ERROR(  // log: once-per-goal (halts the take-off)
                    node_->get_logger(),
                    "GuardCableReleaseDecorator::tick(): %s: the gripper is open and CableTakeoff is not accepted, "
                    "but the vehicle is no longer safely in flight: %s. Halting the take-off; the tree re-closes "
                    "the gripper and holds.",
                    name().c_str(), violation.c_str());
                haltChild();
                reset();
                return NodeStatus::FAILURE;
            }
            // While a violation is being confirmed the take-off does not
            // advance: it is never started from an unsafe state.
            return NodeStatus::RUNNING;
        }
    }

    const NodeStatus child_status = child_node_->executeTick();

    getInput("takeoff_state", takeoff_state);
    if (!released_ && TakeoffAccepted(takeoff_state)) {
        released_ = true;
        RCLCPP_INFO(  // log: edge released_
            node_->get_logger(),
            "GuardCableReleaseDecorator::tick(): %s: CableTakeoff accepted (%s): the release guard ends.",
            name().c_str(), takeoff_state.c_str());
    }

    if (child_status == NodeStatus::SUCCESS || child_status == NodeStatus::FAILURE) {
        resetChild();
        reset();
    }
    return child_status;
}

/*****************************************************************************/
// GripperUnlatchedInFlight
/*****************************************************************************/

GripperUnlatchedInFlightConditionNode::GripperUnlatchedInFlightConditionNode(
    const std::string & name,
    const NodeConfig & config,
    rclcpp::Node::SharedPtr node
) : ConditionNode(name, config),
    node_(node),
    board_(*node_, "/payload/charger_gripper/gripper_status"),
    px4_(*node_) {}

PortsList GripperUnlatchedInFlightConditionNode::providedPorts() {
    return {
        InputPort<double>(
            "min_open_s", 2.0 * kBoardPeriodS,
            "How long the board must have reported OPEN (at least two frames, no CLOSED in between)"),
        InputPort<double>(
            "hover_thrust_fraction", kReleaseHoverThrustFraction,
            "Minimum PX4 thrust as a fraction of the hover thrust")
    };
}

NodeStatus GripperUnlatchedInFlightConditionNode::tick() {
    double min_open_s = 2.0 * kBoardPeriodS;
    double fraction = kReleaseHoverThrustFraction;
    getInput("min_open_s", min_open_s);
    getInput("hover_thrust_fraction", fraction);
    if (!(min_open_s >= 2.0 * kBoardPeriodS) || !(fraction >= kReleaseHoverThrustFraction)) {
        RCLCPP_ERROR(  // log: once-per-goal (returns FAILURE)
            node_->get_logger(),
            "GripperUnlatchedInFlightConditionNode::tick(): %s: need min_open_s >= %.1f and "
            "hover_thrust_fraction >= %.2f, got %.2f and %.2f",
            name().c_str(), 2.0 * kBoardPeriodS, kReleaseHoverThrustFraction, min_open_s, fraction);
        return NodeStatus::FAILURE;
    }

    const rclcpp::Time now = node_->get_clock()->now();
    const auto board = board_.history();
    std::string reason;
    if (!board.OpenFor(now, min_open_s)) {
        reason = board.Describe(now);
    } else {
        reason = InFlightWithThrustRefusal(px4_.snapshot(), now, fraction);
    }
    if (reason.empty()) {
        RCLCPP_INFO(  // log: once-per-goal (returns SUCCESS)
            node_->get_logger(),
            "GripperUnlatchedInFlightConditionNode::tick(): %s: gripper not latched (%s) and the vehicle is in "
            "flight with thrust.",
            name().c_str(), board.Describe(now).c_str());
        return NodeStatus::SUCCESS;
    }
    if (LogDue(last_failure_log_, now)) {
        RCLCPP_INFO(  // log: throttled by LogDue
            node_->get_logger(),
            "GripperUnlatchedInFlightConditionNode::tick(): %s: the gripper may not be disarmed (opened): %s",
            name().c_str(), reason.c_str());
    }
    return NodeStatus::FAILURE;
}

/*****************************************************************************/
// WaitGripperReleaseConfirmed
/*****************************************************************************/

namespace iii_drone {
namespace behavior {

WaitGripperReleaseConfirmedActionNode::WaitGripperReleaseConfirmedActionNode(
    const std::string & name,
    const NodeConfig & config,
    rclcpp::Node::SharedPtr node
) : StatefulActionNode(name, config),
    node_(node),
    board_(*node_, "/payload/charger_gripper/gripper_status"),
    start_time_(0, 0, node_->get_clock()->get_clock_type()) {}

PortsList WaitGripperReleaseConfirmedActionNode::providedPorts() {
    return {
        InputPort<int>("timeout_ms", 6000, "Fail when the board does not confirm the release within this time"),
        InputPort<int>(
            "settle_ms", 200,
            "How long the release must stay confirmed (Core receives the same frames)")
    };
}

NodeStatus WaitGripperReleaseConfirmedActionNode::onStart() {
    int timeout_ms = 6000;
    int settle_ms = 200;
    getInput("timeout_ms", timeout_ms);
    getInput("settle_ms", settle_ms);
    if (timeout_ms <= 0 || settle_ms < 0 || settle_ms >= timeout_ms) {
        RCLCPP_ERROR(  // log: once-per-goal (returns FAILURE)
            node_->get_logger(),
            "WaitGripperReleaseConfirmedActionNode::onStart(): %s: need 0 <= settle_ms < timeout_ms, got %d and %d",
            name().c_str(), settle_ms, timeout_ms);
        return NodeStatus::FAILURE;
    }
    timeout_s_ = timeout_ms / 1000.0;
    settle_s_ = settle_ms / 1000.0;
    start_time_ = node_->get_clock()->now();
    confirmed_since_.reset();
    return onRunning();
}

NodeStatus WaitGripperReleaseConfirmedActionNode::onRunning() {
    const rclcpp::Time now = node_->get_clock()->now();
    const auto board = board_.history();
    if (board.ReleaseConfirmed(now)) {
        if (!confirmed_since_) confirmed_since_ = now;
        if ((now - *confirmed_since_).seconds() >= settle_s_) {
            RCLCPP_INFO(  // log: once-per-goal (returns SUCCESS)
                node_->get_logger(),
                "WaitGripperReleaseConfirmedActionNode::onRunning(): %s: the board confirms the release (%s) "
                "after %.1f s.",
                name().c_str(), board.Describe(now).c_str(), (now - start_time_).seconds());
            return NodeStatus::SUCCESS;
        }
    } else {
        confirmed_since_.reset();
    }
    if ((now - start_time_).seconds() > timeout_s_) {
        RCLCPP_ERROR(  // log: once-per-goal (returns FAILURE)
            node_->get_logger(),
            "WaitGripperReleaseConfirmedActionNode::onRunning(): %s: the board did not confirm the release "
            "within %.1f s (%s); no take-off.",
            name().c_str(), timeout_s_, board.Describe(now).c_str());
        return NodeStatus::FAILURE;
    }
    return NodeStatus::RUNNING;
}

void WaitGripperReleaseConfirmedActionNode::onHalted() {
    confirmed_since_.reset();
}

} // namespace behavior
} // namespace iii_drone

/*****************************************************************************/
// VehicleDelay, VehicleSleep
/*****************************************************************************/

namespace iii_drone {
namespace behavior {

VehicleDelayDecorator::VehicleDelayDecorator(
    const std::string & name, const NodeConfig & config, rclcpp::Node::SharedPtr node
) : DecoratorNode(name, config), node_(node) {}

PortsList VehicleDelayDecorator::providedPorts() {
    return {InputPort<unsigned>("delay_msec", "Vehicle time to wait before ticking the child, in ms")};
}

NodeStatus VehicleDelayDecorator::tick() {
    if (!delay_complete_) {
        unsigned delay_msec = 0;
        if (!getInput("delay_msec", delay_msec)) {
            throw RuntimeError("VehicleDelay: missing input port [delay_msec]");
        }
        const auto now = iii_drone::utils::VehicleNow(node_->get_clock());
        if (!started_) {
            started_ = now;
            setStatus(NodeStatus::RUNNING);
        }
        if (now - *started_ < std::chrono::milliseconds(delay_msec)) {
            return NodeStatus::RUNNING;
        }
        delay_complete_ = true;
    }
    const NodeStatus child_status = child_node_->executeTick();
    if (child_status != NodeStatus::RUNNING) {
        started_.reset();
        delay_complete_ = false;
        resetChild();
    }
    return child_status;
}

void VehicleDelayDecorator::halt() {
    started_.reset();
    delay_complete_ = false;
    DecoratorNode::halt();
}

VehicleSleepActionNode::VehicleSleepActionNode(
    const std::string & name, const NodeConfig & config, rclcpp::Node::SharedPtr node
) : StatefulActionNode(name, config), node_(node) {}

PortsList VehicleSleepActionNode::providedPorts() {
    return {InputPort<unsigned>("msec", "Vehicle time to sleep, in ms")};
}

NodeStatus VehicleSleepActionNode::onStart() {
    unsigned msec = 0;
    if (!getInput("msec", msec)) {
        throw RuntimeError("VehicleSleep: missing input port [msec]");
    }
    duration_ = std::chrono::milliseconds(msec);
    started_ = iii_drone::utils::VehicleNow(node_->get_clock());
    return onRunning();
}

NodeStatus VehicleSleepActionNode::onRunning() {
    return iii_drone::utils::VehicleNow(node_->get_clock()) - started_ >= duration_
        ? NodeStatus::SUCCESS : NodeStatus::RUNNING;
}

} // namespace behavior
} // namespace iii_drone
