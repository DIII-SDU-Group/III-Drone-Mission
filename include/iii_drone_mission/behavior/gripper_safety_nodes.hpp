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
     * @brief Before the gripper is disarmed (opened) after a failed cable
     * landing: succeeds when the board has reported OPEN (not latched) for
     * at least min_open_s over at least two frames without a CLOSED frame in
     * between, its last frame is fresh, and PX4 reports the vehicle in
     * flight with at least hover_thrust_fraction x the hover thrust. A
     * gripper that just latched, or a vehicle that is not for sure flying,
     * is never opened.
     */
    class GripperUnlatchedInFlightConditionNode : public BT::ConditionNode {
    public:
        GripperUnlatchedInFlightConditionNode(
            const std::string & name,
            const BT::NodeConfig & config,
            rclcpp::Node::SharedPtr node
        );

        static BT::PortsList providedPorts();

        BT::NodeStatus tick() override;

    private:
        rclcpp::Node::SharedPtr node_;
        gripper_safety::GripperBoardStatusSubscription board_;
        gripper_safety::Px4FlightEvidenceSubscriptions px4_;
        std::optional<rclcpp::Time> last_failure_log_;
    };

    /**
     * @brief After the gripper's OPEN command on the cable, before
     * CableTakeoff: waits until the board confirms the release as Core does
     * before it accepts a take-off (GripperBoardHistory::ReleaseConfirmed:
     * fresh OPEN frames over a board period), held for settle_ms so Core has
     * the same frames. RUNNING meanwhile; FAILURE after timeout_ms (logged
     * once with the board's state). Times are the node's clock (simulation
     * time in SIM). The take-off is then requested once, never against an
     * unconfirmed OPEN.
     */
    class WaitGripperReleaseConfirmedActionNode : public BT::StatefulActionNode {
    public:
        WaitGripperReleaseConfirmedActionNode(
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
        gripper_safety::GripperBoardStatusSubscription board_;
        rclcpp::Time start_time_;
        std::optional<rclcpp::Time> confirmed_since_;
        double timeout_s_ = 6.0;
        double settle_s_ = 0.2;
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
