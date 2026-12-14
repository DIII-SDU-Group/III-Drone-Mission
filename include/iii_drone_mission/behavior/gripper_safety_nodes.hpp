#pragma once

#include <chrono>

/*****************************************************************************/
// Behavior-tree nodes that gate the magnetic gripper on the cable (R1-R5, see
// gripper_safety.hpp).
/*****************************************************************************/

#include <memory>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_cpp/condition_node.h>
#include <behaviortree_cpp/decorator_node.h>

#include <magnetic_charger_gripper_interfaces/msg/gripper_command_state.hpp>

#include <iii_drone_configuration/configuration.hpp>

#include <iii_drone_mission/behavior/gripper_safety.hpp>
#include <iii_drone_mission/behavior/latest_message_subscription.hpp>

namespace iii_drone {
namespace behavior {

    /**
     * @brief R1: succeeds when a fresh sample of the charger/gripper node's
     * commanded state (/payload/charger_gripper/gripper_commanded) says it
     * sends `command` (close: the gripper is armed). Stale, single (possibly
     * durable), UNKNOWN or other samples fail.
     */
    class VerifyGripperCommandedConditionNode : public BT::ConditionNode {
    public:
        VerifyGripperCommandedConditionNode(
            const std::string & name,
            const BT::NodeConfig & config,
            rclcpp::Node::SharedPtr node
        );

        static BT::PortsList providedPorts();

        BT::NodeStatus tick() override;

        /** Why `command` is not verified at now; empty when it is. */
        std::string refusal(const rclcpp::Time & now, std::uint8_t command) const;

    private:
        rclcpp::Node::SharedPtr node_;
        LatestMessageSubscription<magnetic_charger_gripper_interfaces::msg::GripperCommandState> commanded_;
        std::optional<rclcpp::Time> last_failure_log_;
    };

    /**
     * @brief R3: the gate in front of the gripper OPEN on the cable. Succeeds
     * once PX4 reports, without interruption for hold_ms, the vehicle armed,
     * airborne (not landed, maybe landed, ground contact or free fall),
     * commanding at least hover_thrust_fraction x the hover thrust (Core's
     * measurement, else PX4's assumed), and past its post-takeoff lockdown
     * and spool-up (COM_LKDOWN_TKO + COM_SPOOLUP_TIME + 1 s since it armed
     * and took off); fails after timeout_ms with the reason.
     */
    class CableReleaseGateActionNode : public BT::StatefulActionNode {
    public:
        CableReleaseGateActionNode(
            const std::string & name,
            const BT::NodeConfig & config,
            rclcpp::Node::SharedPtr node
        );

        static BT::PortsList providedPorts();

        BT::NodeStatus onStart() override;
        BT::NodeStatus onRunning() override;
        void onHalted() override;

    private:
        rclcpp::Node::SharedPtr node_;
        gripper_safety::Px4FlightEvidenceSubscriptions px4_;
        rclcpp::Time start_time_;
        std::optional<rclcpp::Time> ready_since_;
        double hold_s_ = 1.0;
        double timeout_s_ = 10.0;
        double hover_thrust_fraction_ = gripper_safety::kReleaseHoverThrustFraction;
        double min_time_since_takeoff_s_ = gripper_safety::kMinTimeSinceTakeoffS;
        bool require_airborne_ = true;
        std::string last_refusal_;
    };

    /**
     * @brief R3/R5 after the gripper opened: ticks its child (the
     * CableTakeoff attempts) and, until the take-off is accepted
     * (takeoff_state reads ACCEPTED or a later result), checks PX4 before
     * every tick. When PX4 reports the vehicle disarmed, landed, maybe landed
     * or ground contact, its thrust below hover_thrust_fraction x the hover
     * thrust, or its samples go stale, continuously for violation_hold_ms,
     * the child is halted and the decorator fails: the tree re-closes the
     * gripper and fails into Hold (never a disarm). While a violation is
     * being confirmed the child is not ticked, so a take-off never starts
     * from an unsafe state.
     */
    class GuardCableReleaseDecorator : public BT::DecoratorNode {
    public:
        GuardCableReleaseDecorator(
            const std::string & name,
            const BT::NodeConfig & config,
            rclcpp::Node::SharedPtr node
        );

        static BT::PortsList providedPorts();

        BT::NodeStatus tick() override;
        void halt() override;

        /** States the take-off action reports once its goal was accepted. */
        static bool TakeoffAccepted(const std::string & takeoff_state);

    private:
        void reset();

        rclcpp::Node::SharedPtr node_;
        gripper_safety::Px4FlightEvidenceSubscriptions px4_;
        bool released_ = false;
        std::optional<rclcpp::Time> violation_since_;
    };

    /**
     * @brief The release decision after a failed CableLanding (spec
     * 2026-12-11, G1), while Core holds the aircraft in position on its own
     * thrust:
     * - the board reports OPEN in a frame received after the failed attempt
     *   ended (this node's start; an OPEN is always real, so the gripper
     *   holds nothing): SUCCESS, the gripper may open. A frame from before
     *   is no evidence: the board reports at 1 Hz and the gripper may have
     *   latched since its last frame (soak-4b S018);
     * - otherwise (CLOSED, or no frame since; a board silent for
     *   cable_landing_board_fresh_frame_wait_s is logged): SUCCESS once PX4 confirms the
     *   aircraft hovers on its own thrust (armed; not landed, maybe landed,
     *   in ground contact or free fall; commanding at least
     *   hover_thrust_fraction x the hover thrust), held without a break for
     *   hold_ms, within /behavior/cable_landing_release_confirm_timeout_s
     *   (read at each tick). FAILURE when that deadline elapses (or a Mission
     *   Exit is latched): the gripper is not opened, no further attempt is
     *   made, and the mode hands over in Hold where the aircraft is.
     * An OPEN frame received during the wait decides at once. Times run on the
     * node's clock (simulation time in SIM).
     */
    class CableLandingReleaseDecisionActionNode : public BT::StatefulActionNode {
    public:
        CableLandingReleaseDecisionActionNode(
            const std::string & name,
            const BT::NodeConfig & config,
            rclcpp::Node::SharedPtr node,
            iii_drone::configuration::Configuration::SharedPtr configuration
        );

        static BT::PortsList providedPorts();

        BT::NodeStatus onStart() override;
        BT::NodeStatus onRunning() override;
        void onHalted() override;

        static constexpr const char * kTimeoutParameter = "/behavior/cable_landing_release_confirm_timeout_s";
        /** After it without a frame since the failed attempt the board counts as silent (read at use). */
        static constexpr const char * kFreshFrameWaitParameter = "/control/maneuver_controller/cable_landing_board_fresh_frame_wait_s";

    private:
        rclcpp::Node::SharedPtr node_;
        iii_drone::configuration::Configuration::SharedPtr configuration_;
        gripper_safety::GripperBoardStatusSubscription board_;
        gripper_safety::Px4FlightEvidenceSubscriptions px4_;
        rclcpp::Time start_time_;
        std::optional<rclcpp::Time> confirmed_since_;
        std::optional<rclcpp::Time> last_wait_log_;
        double hold_s_ = 1.0;
        double hover_thrust_fraction_ = gripper_safety::kReleaseHoverThrustFraction;
        // Fault injection (release_hover_unconfirmed, fault-* missions only):
        // this decision sees no OPEN and no own-thrust hover until its deadline.
        bool injected_unconfirmed_ = false;
        bool silent_board_logged_ = false;
        bool closed_after_attempt_logged_ = false;
    };

    /**
     * @brief The cable landing attempts (spec 2026-12-11, G): ticks its child
     * (one attempt: the approach or the return to the staging position, the
     * verified CLOSE, CableLanding and, after a failed CableLanding, the
     * release decision and the OPEN) and repeats it while the attempt asks
     * for another one (`outcome` reads kRetryOutcome: its CableLanding
     * failed and the gripper was opened) and fewer than /behavior/cable_landing_max_attempts
     * attempts (the first included; read at each decision) have run.
     * SUCCESS when an attempt succeeds; FAILURE when an attempt fails without
     * asking for another one, or after the last attempt. `attempt` holds the
     * current attempt (1 for the first).
     */
    class CableLandingAttemptsDecorator : public BT::DecoratorNode {
    public:
        CableLandingAttemptsDecorator(
            const std::string & name,
            const BT::NodeConfig & config,
            rclcpp::Node::SharedPtr node,
            iii_drone::configuration::Configuration::SharedPtr configuration
        );

        static BT::PortsList providedPorts();

        BT::NodeStatus tick() override;
        void halt() override;

        static constexpr const char * kMaxAttemptsParameter = "/behavior/cable_landing_max_attempts";
        static constexpr const char * kRetryOutcome = "released";

    private:
        int maxAttempts() const;

        rclcpp::Node::SharedPtr node_;
        iii_drone::configuration::Configuration::SharedPtr configuration_;
        int attempt_ = 0;
    };

    /**
     * @brief After the gripper's OPEN command on the cable, before
     * CableTakeoff: waits until the board confirms the release as Core does
     * before it accepts a take-off (GripperBoardHistory::ReleaseConfirmedSince:
     * fresh OPEN frames over a board period, all received after this node
     * started, i.e. after the OPEN command), held for settle_ms so Core has
     * the same frames. RUNNING meanwhile; FAILURE after timeout_ms (logged
     * once with the board's state). Times are the node's clock (simulation
     * time in SIM). The take-off is then requested once, never against an
     * unconfirmed OPEN.
     *
     * Registered a second time as WaitCableLandingReleaseConfirmed (Reach
     * Cable, after the OPEN that follows a failed cable landing) with a
     * configuration: the timeout is then
     * /behavior/cable_landing_release_confirm_timeout_s, read at every tick,
     * and timeout_ms is ignored. The aircraft leaves the conductor (the
     * FlyToObject back to the staging position) only after the board
     * confirms the release.
     */
    class WaitGripperReleaseConfirmedActionNode : public BT::StatefulActionNode {
    public:
        WaitGripperReleaseConfirmedActionNode(
            const std::string & name,
            const BT::NodeConfig & config,
            rclcpp::Node::SharedPtr node
        );
        WaitGripperReleaseConfirmedActionNode(
            const std::string & name,
            const BT::NodeConfig & config,
            rclcpp::Node::SharedPtr node,
            iii_drone::configuration::Configuration::SharedPtr configuration
        );

        static BT::PortsList providedPorts();

        BT::NodeStatus onStart() override;
        BT::NodeStatus onRunning() override;
        void onHalted() override;

    private:
        rclcpp::Node::SharedPtr node_;
        gripper_safety::GripperBoardStatusSubscription board_;
        double timeoutS() const;

        iii_drone::configuration::Configuration::SharedPtr configuration_;
        rclcpp::Time start_time_;
        std::optional<rclcpp::Time> confirmed_since_;
        double timeout_s_ = 6.0;
        double settle_s_ = 0.2;
        // Fault injection (release_open_unconfirmed, fault-* missions only):
        // this wait does not see the board's release confirmation.
        bool injected_unconfirmed_ = false;
    };

    /**
     * @brief BT.CPP's Delay, timed on the vehicle's time (utils::VehicleNow
     * on the node's clock): simulation time under use_sim_time, the steady
     * clock otherwise (as Delay). The gripper trees' bounded windows (retry x
     * delay) judge the simulated vehicle and world; on Delay's wall clock a
     * simulation slower than real time shortened them (2026-12-10: a latch
     * check before arming ran out after 8 s of wall time, 2 s simulated).
     * Ticks the child after delay_msec; RUNNING until then.
     */
    class VehicleDelayDecorator : public BT::DecoratorNode {
    public:
        VehicleDelayDecorator(const std::string & name, const BT::NodeConfig & config, rclcpp::Node::SharedPtr node);

        static BT::PortsList providedPorts();

        BT::NodeStatus tick() override;
        void halt() override;

    private:
        rclcpp::Node::SharedPtr node_;
        std::optional<std::chrono::steady_clock::time_point> started_;
        bool delay_complete_ = false;
    };

    /**
     * @brief BT.CPP's Sleep on the vehicle's time (see VehicleDelayDecorator):
     * RUNNING for msec, then SUCCESS.
     */
    class VehicleSleepActionNode : public BT::StatefulActionNode {
    public:
        VehicleSleepActionNode(const std::string & name, const BT::NodeConfig & config, rclcpp::Node::SharedPtr node);

        static BT::PortsList providedPorts();

        BT::NodeStatus onStart() override;
        BT::NodeStatus onRunning() override;
        void onHalted() override {}

    private:
        rclcpp::Node::SharedPtr node_;
        std::chrono::steady_clock::time_point started_{};
        std::chrono::milliseconds duration_{0};
    };

} // namespace behavior
} // namespace iii_drone
