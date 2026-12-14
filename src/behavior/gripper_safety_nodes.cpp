/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <iii_drone_mission/behavior/gripper_safety_nodes.hpp>
#include <iii_drone_core/utils/vehicle_clock.hpp>

#include <iii_drone_mission/mission/fault_injector.hpp>
#include <iii_drone_mission/mission/mission_exit.hpp>

#include <algorithm>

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
            "Minimum PX4 thrust as a fraction of the hover thrust (measured, else PX4's assumed)"),
        InputPort<double>(
            "min_time_since_takeoff_s", kMinTimeSinceTakeoffS,
            "Seconds since PX4 armed and took off before the gripper may open"),
        InputPort<bool>(
            "require_airborne", true,
            "Also require PX4's maybe_landed and ground_contact clear (landed always refuses)")
    };
}

NodeStatus CableReleaseGateActionNode::onStart() {
    int hold_ms = 1000;
    int timeout_ms = 10000;
    getInput("hold_ms", hold_ms);
    getInput("timeout_ms", timeout_ms);
    getInput("hover_thrust_fraction", hover_thrust_fraction_);
    min_time_since_takeoff_s_ = kMinTimeSinceTakeoffS;
    require_airborne_ = true;
    getInput("min_time_since_takeoff_s", min_time_since_takeoff_s_);
    getInput("require_airborne", require_airborne_);
    if (!(min_time_since_takeoff_s_ >= 0.0)) min_time_since_takeoff_s_ = kMinTimeSinceTakeoffS;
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
        evidence, now, hover_thrust_fraction_, min_time_since_takeoff_s_, require_airborne_);

    if (refusal.empty()) {
        if (!ready_since_) ready_since_ = now;
        if ((now - *ready_since_).seconds() >= hold_s_) {
            RCLCPP_INFO(  // log: once-per-goal (returns SUCCESS)
                node_->get_logger(),
                "CableReleaseGateActionNode::onRunning(): %s: release permitted: PX4 armed and in flight for "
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
            "How long a violation must persist before the guard re-closes (filters single samples)"),
        InputPort<bool>(
            "require_airborne", true,
            "Also count PX4's maybe_landed and ground_contact as violations (landed always is)")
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
        bool require_airborne = true;
        getInput("require_airborne", require_airborne);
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
            violation = ReleaseGuardViolation(px4_.snapshot(), now, fraction, require_airborne);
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
// CableLandingReleaseDecision
/*****************************************************************************/

CableLandingReleaseDecisionActionNode::CableLandingReleaseDecisionActionNode(
    const std::string & name,
    const NodeConfig & config,
    rclcpp::Node::SharedPtr node,
    iii_drone::configuration::Configuration::SharedPtr configuration
) : StatefulActionNode(name, config),
    node_(node),
    configuration_(std::move(configuration)),
    board_(*node_, "/payload/charger_gripper/gripper_status"),
    px4_(*node_),
    start_time_(0, 0, node_->get_clock()->get_clock_type()) {}

PortsList CableLandingReleaseDecisionActionNode::providedPorts() {
    return {
        InputPort<int>(
            "hold_ms", 1000,
            "How long PX4 must report the aircraft hovering on its own thrust without a break"),
        InputPort<double>(
            "hover_thrust_fraction", kReleaseHoverThrustFraction,
            "Minimum PX4 thrust as a fraction of the hover thrust (measured, else PX4's assumed)")
    };
}

NodeStatus CableLandingReleaseDecisionActionNode::onStart() {
    int hold_ms = 1000;
    getInput("hold_ms", hold_ms);
    hover_thrust_fraction_ = kReleaseHoverThrustFraction;
    getInput("hover_thrust_fraction", hover_thrust_fraction_);
    // Read at use (every tick): a runtime edit applies at once.
    const double timeout_s = configuration_->GetParameter(kTimeoutParameter).as_double();
    if (hold_ms < 0 || !(timeout_s > hold_ms / 1000.0) ||
        !(hover_thrust_fraction_ >= kReleaseHoverThrustFraction)) {
        RCLCPP_ERROR(  // log: once-per-goal (returns FAILURE)
            node_->get_logger(),
            "CableLandingReleaseDecisionActionNode::onStart(): %s: need 0 <= hold_ms < %s (%.1f s) and "
            "hover_thrust_fraction >= %.2f, got %d and %.2f: the gripper is not opened",
            name().c_str(), kTimeoutParameter, timeout_s, kReleaseHoverThrustFraction, hold_ms,
            hover_thrust_fraction_);
        return NodeStatus::FAILURE;
    }
    hold_s_ = hold_ms / 1000.0;
    start_time_ = node_->get_clock()->now();
    confirmed_since_.reset();
    last_wait_log_.reset();

    // Fault injection (fault-* missions only): this decision sees neither an
    // OPEN from the board nor PX4's own-thrust hover, so its deadline elapses
    // (the gripper is not opened; Hold here).
    injected_unconfirmed_ = false;
    auto & injector = iii_drone::mission::FaultInjector::Instance();
    if (injector.AnyArmed() && injector.Take(iii_drone::mission::FaultKind::ReleaseHoverUnconfirmed)) {
        injected_unconfirmed_ = true;
        RCLCPP_WARN(  // log: once-per-goal (the injected fault)
            node_->get_logger(),
            "FAULT INJECTION release_hover_unconfirmed: %s: ignoring the board's OPEN and PX4's own-thrust hover "
            "until the deadline (%.1f s).",
            name().c_str(), timeout_s);
    }

    // Only a frame received after the failed attempt ended tells what the
    // gripper holds now: the board reports at 1 Hz, and the gripper may have
    // latched after its last frame (soak-4b S018: the last frame, OPEN, was
    // 0.8 s old and the gripper had latched 0.4 s before the attempt ended).
    silent_board_logged_ = false;
    closed_after_attempt_logged_ = false;
    const auto board = board_.history();
    RCLCPP_INFO(  // log: once-per-goal
        node_->get_logger(),
        "CableLandingReleaseDecisionActionNode::onStart(): %s: the last board frame is from before the failed "
        "attempt ended (%s) and is no evidence: an OPEN frame received from now on lets the gripper open; "
        "otherwise PX4 must confirm the aircraft hovers on its own thrust, within %.1f s.",
        name().c_str(), board.Describe(start_time_).c_str(), timeout_s);
    return onRunning();
}

NodeStatus CableLandingReleaseDecisionActionNode::onRunning() {
    const rclcpp::Time now = node_->get_clock()->now();
    const auto board = board_.history();
    if (!injected_unconfirmed_ && board.OpenFrameSince(start_time_, now)) {
        RCLCPP_INFO(  // log: once-per-goal (returns SUCCESS)
            node_->get_logger(),
            "CableLandingReleaseDecisionActionNode::onRunning(): %s: the board reports OPEN in a frame received "
            "%.1f s after the failed attempt ended (%s): the gripper holds nothing; it may be opened.",
            name().c_str(), (*board.LastReceivedAt() - start_time_).seconds(), board.Describe(now).c_str());
        return NodeStatus::SUCCESS;
    }
    if (board.FrameSince(start_time_)) {
        if (!closed_after_attempt_logged_) {
            closed_after_attempt_logged_ = true;
            RCLCPP_INFO(  // log: edge closed_after_attempt_logged_
                node_->get_logger(),
                "CableLandingReleaseDecisionActionNode::onRunning(): %s: the board reports CLOSED after the failed "
                "attempt (%s): the gripper may open only once PX4 confirms the aircraft hovers on its own thrust.",
                name().c_str(), board.Describe(now).c_str());
        }
    } else if (const double wait_s = configuration_->GetParameter(kFreshFrameWaitParameter).as_double();
               !silent_board_logged_ && (now - start_time_).seconds() > wait_s) {
        // The wait is read at use (every tick).
        silent_board_logged_ = true;
        RCLCPP_WARN(  // log: edge silent_board_logged_
            node_->get_logger(),
            "CableLandingReleaseDecisionActionNode::onRunning(): %s: no board frame within %.1f s of the failed "
            "attempt (%s): the gripper is not known to be OPEN; it may open only once PX4 confirms the aircraft "
            "hovers on its own thrust, otherwise the mode hands over without opening.",
            name().c_str(), wait_s, board.Describe(now).c_str());
    }

    if (iii_drone::mission::MissionControl::Process().ExitLatched()) {
        RCLCPP_WARN(  // log: once-per-goal (returns FAILURE)
            node_->get_logger(),
            "CableLandingReleaseDecisionActionNode::onRunning(): %s: Mission Exit: the gripper is not opened.",
            name().c_str());
        return NodeStatus::FAILURE;
    }

    const std::string refusal = injected_unconfirmed_
        ? std::string("FAULT INJECTION release_hover_unconfirmed: own-thrust hover not seen")
        : ReleaseGuardViolation(px4_.snapshot(), now, hover_thrust_fraction_);
    if (refusal.empty()) {
        if (!confirmed_since_) confirmed_since_ = now;
        if ((now - *confirmed_since_).seconds() >= hold_s_) {
            RCLCPP_INFO(  // log: once-per-goal (returns SUCCESS)
                node_->get_logger(),
                "CableLandingReleaseDecisionActionNode::onRunning(): %s: PX4 reports the aircraft hovering on its "
                "own thrust for %.1f s (board: %s): the gripper may be opened.",
                name().c_str(), hold_s_, board.Describe(now).c_str());
            return NodeStatus::SUCCESS;
        }
    } else {
        confirmed_since_.reset();
    }

    const double elapsed = (now - start_time_).seconds();
    const double timeout_s = configuration_->GetParameter(kTimeoutParameter).as_double();
    if (elapsed >= timeout_s) {
        RCLCPP_ERROR(  // log: once-per-goal (returns FAILURE)
            node_->get_logger(),
            "CableLandingReleaseDecisionActionNode::onRunning(): %s: no confirmation within %.1f s that the "
            "aircraft hovers on its own thrust (%s; board: %s): the gripper is NOT opened, no further cable "
            "landing attempt; handing over in Hold here.",
            name().c_str(), timeout_s, refusal.empty() ? "confirmation not yet held" : refusal.c_str(),
            board.Describe(now).c_str());
        return NodeStatus::FAILURE;
    }
    if (!refusal.empty() && LogDue(last_wait_log_, now)) {
        RCLCPP_INFO(  // log: throttled by LogDue
            node_->get_logger(),
            "CableLandingReleaseDecisionActionNode::onRunning(): %s: waiting for own-thrust hover (%.1f of %.1f s): %s",
            name().c_str(), elapsed, timeout_s, refusal.c_str());
    }
    return NodeStatus::RUNNING;
}

void CableLandingReleaseDecisionActionNode::onHalted() {
    confirmed_since_.reset();
    injected_unconfirmed_ = false;
    silent_board_logged_ = false;
    closed_after_attempt_logged_ = false;
}

/*****************************************************************************/
// CableLandingAttempts
/*****************************************************************************/

CableLandingAttemptsDecorator::CableLandingAttemptsDecorator(
    const std::string & name,
    const NodeConfig & config,
    rclcpp::Node::SharedPtr node,
    iii_drone::configuration::Configuration::SharedPtr configuration
) : DecoratorNode(name, config),
    node_(std::move(node)),
    configuration_(std::move(configuration)) {}

PortsList CableLandingAttemptsDecorator::providedPorts() {
    return {
        InputPort<std::string>(
            "outcome", "none",
            "The attempt's outcome: released (its CableLanding failed and the gripper was opened: another "
            "attempt may follow), hold_here (no further attempt) or none (it failed before its CableLanding)"),
        OutputPort<int>("attempt", "The current attempt, 1 for the first")
    };
}

int CableLandingAttemptsDecorator::maxAttempts() const {
    // Read at use: a runtime edit applies to the next decision.
    return std::max<int>(1, static_cast<int>(configuration_->GetParameter(kMaxAttemptsParameter).as_int()));
}

NodeStatus CableLandingAttemptsDecorator::tick() {
    if (status() == NodeStatus::IDLE) {
        attempt_ = 1;
        setOutput("attempt", attempt_);
        RCLCPP_INFO(  // log: once-per-goal
            node_->get_logger(),
            "CableLandingAttemptsDecorator::tick(): %s: cable landing attempt %d of at most %d.",
            name().c_str(), attempt_, maxAttempts());
    }
    setStatus(NodeStatus::RUNNING);
    const NodeStatus child_status = child_node_->executeTick();
    if (child_status == NodeStatus::RUNNING) {
        return NodeStatus::RUNNING;
    }
    resetChild();
    if (child_status == NodeStatus::SUCCESS) {
        attempt_ = 0;
        return NodeStatus::SUCCESS;
    }

    std::string outcome = "none";
    getInput("outcome", outcome);
    const int max_attempts = maxAttempts();
    if (outcome != kRetryOutcome) {
        RCLCPP_WARN(  // log: once-per-goal (returns FAILURE)
            node_->get_logger(),
            "CableLandingAttemptsDecorator::tick(): %s: attempt %d failed (outcome %s): no further cable landing "
            "attempt.",
            name().c_str(), attempt_, outcome.c_str());
        attempt_ = 0;
        return NodeStatus::FAILURE;
    }
    if (attempt_ >= max_attempts) {
        RCLCPP_WARN(  // log: once-per-goal (returns FAILURE)
            node_->get_logger(),
            "CableLandingAttemptsDecorator::tick(): %s: the last cable landing attempt (%d of %d) failed.",
            name().c_str(), attempt_, max_attempts);
        attempt_ = 0;
        return NodeStatus::FAILURE;
    }
    ++attempt_;
    setOutput("attempt", attempt_);
    RCLCPP_INFO(  // log: once-per-goal
        node_->get_logger(),
        "CableLandingAttemptsDecorator::tick(): %s: cable landing attempt %d of at most %d.",
        name().c_str(), attempt_, max_attempts);
    // The next attempt starts at the next tick.
    return NodeStatus::RUNNING;
}

void CableLandingAttemptsDecorator::halt() {
    attempt_ = 0;
    DecoratorNode::halt();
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

WaitGripperReleaseConfirmedActionNode::WaitGripperReleaseConfirmedActionNode(
    const std::string & name,
    const NodeConfig & config,
    rclcpp::Node::SharedPtr node,
    iii_drone::configuration::Configuration::SharedPtr configuration
) : WaitGripperReleaseConfirmedActionNode(name, config, std::move(node)) {
    configuration_ = std::move(configuration);
}

double WaitGripperReleaseConfirmedActionNode::timeoutS() const {
    // With a configuration: /behavior/cable_landing_release_confirm_timeout_s,
    // read at use (every tick).
    return configuration_
        ? configuration_->GetParameter(CableLandingReleaseDecisionActionNode::kTimeoutParameter).as_double()
        : timeout_s_;
}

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
    timeout_s_ = timeout_ms / 1000.0;
    const double timeout_s = timeoutS();
    if (!(timeout_s > 0.0) || settle_ms < 0 || !(settle_ms / 1000.0 < timeout_s)) {
        RCLCPP_ERROR(  // log: once-per-goal (returns FAILURE)
            node_->get_logger(),
            "WaitGripperReleaseConfirmedActionNode::onStart(): %s: need 0 <= settle_ms < the timeout, got %d ms and "
            "%.1f s",
            name().c_str(), settle_ms, timeout_s);
        return NodeStatus::FAILURE;
    }
    settle_s_ = settle_ms / 1000.0;
    start_time_ = node_->get_clock()->now();
    confirmed_since_.reset();

    // Fault injection (fault-* missions only): the board's release
    // confirmation is not seen, so the wait times out.
    injected_unconfirmed_ = false;
    auto & injector = iii_drone::mission::FaultInjector::Instance();
    if (injector.AnyArmed() && injector.Take(iii_drone::mission::FaultKind::ReleaseOpenUnconfirmed)) {
        injected_unconfirmed_ = true;
        RCLCPP_WARN(  // log: once-per-goal (the injected fault)
            node_->get_logger(),
            "FAULT INJECTION release_open_unconfirmed: %s: ignoring the board's release confirmation until the "
            "timeout (%.1f s).",
            name().c_str(), timeout_s);
    }
    return onRunning();
}

NodeStatus WaitGripperReleaseConfirmedActionNode::onRunning() {
    const rclcpp::Time now = node_->get_clock()->now();
    const auto board = board_.history();
    // Only frames received after the OPEN command (this node's start) confirm
    // the release; earlier OPEN frames predate the command (and may predate
    // a latch the board had not reported yet).
    if (!injected_unconfirmed_ && board.ReleaseConfirmedSince(start_time_, now)) {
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
    const double timeout_s = timeoutS();
    if ((now - start_time_).seconds() > timeout_s) {
        RCLCPP_ERROR(  // log: once-per-goal (returns FAILURE)
            node_->get_logger(),
            "WaitGripperReleaseConfirmedActionNode::onRunning(): %s: the board did not confirm the release "
            "within %.1f s (%s); the aircraft does not move away from the conductor.",
            name().c_str(), timeout_s, board.Describe(now).c_str());
        return NodeStatus::FAILURE;
    }
    return NodeStatus::RUNNING;
}

void WaitGripperReleaseConfirmedActionNode::onHalted() {
    confirmed_since_.reset();
    injected_unconfirmed_ = false;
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
