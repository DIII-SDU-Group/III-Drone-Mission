#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

/*****************************************************************************/
// Std:

#include <string>
#include <optional>

/*****************************************************************************/
// BT.CPP:

#include <behaviortree_ros2/bt_action_node.hpp>
#include <behaviortree_ros2/plugins.hpp>

/*****************************************************************************/
// III-Drone-Core:

#include <iii_drone_core/control/maneuver/stream_clock.hpp>
#include <iii_drone_core/control/maneuver/maneuver_reference_client.hpp>

#include <iii_drone_core/utils/atomic.hpp>

#include <iii_drone_core/control/reference.hpp>

/*****************************************************************************/
// Class:
/*****************************************************************************/

namespace iii_drone {
namespace behavior {

    /**
     * @brief Abstract base class for maneuver action nodes.
     */
    template <typename ActionT>
    class ManeuverActionNode : public BT::RosActionNode<ActionT> {
    public:
        /**
         * @brief Constructor.
         * 
         * @param name The name of the node.
         * @param conf The node configuration.
         * @param params The ROS node parameters.
         * @param maneuver_reference_client The maneuver reference client.
         */
        ManeuverActionNode(
            const std::string & name, 
            const BT::NodeConfig & conf,
            const BT::RosNodeParams & params,
            iii_drone::control::maneuver::ManeuverReferenceClient::SharedPtr maneuver_reference_client
        );

        /**
         * @brief On goal accepted callback.
         * Calls the StartManeuver() method with the maneuver reference client and sets the maneuver running flag to true.
         */
        void onGoalAccepted() override final;

        BT::NodeStatus tick() override;

        /**
         * @brief Halts the goal; an injected abort (fault-* missions) that
         * sent no goal only ends.
         */
        void halt() override;

        /**
         * @brief Builds and stamps a native request identity before dispatch.
         */
        bool setGoal(typename ActionT::Goal & goal) override final;

        /**
         * @brief On result received callback. Returns the node status based on the result code.
         * Calls the StopManeuver() method with the maneuver reference client and sets the maneuver running flag to false
         * if the maneuver is running.
         * 
         * @param wr The wrapped result.
         * 
         * @return The node status.
         */
        virtual BT::NodeStatus onResultReceived(const typename BT::RosActionNode<ActionT>::WrappedResult & wr) override final;

        BT::NodeStatus onFailure(
            BT::ActionNodeErrorCode error,
            const std::optional<typename BT::RosActionNode<ActionT>::WrappedResult> & result
        ) override final;

        /**
         * @brief On failure callback. Logs the error message and returns the node status.
         * Calls the StopManeuver() method with the maneuver reference client and sets the maneuver running flag to false
         * if the maneuver is running.
         * 
         * @param error The error code.
         * 
         * @return The node status.
         */
        BT::NodeStatus onFailure(BT::ActionNodeErrorCode error) override final;

        // /**
        //  * @brief On feedback callback. Returns the node status based on the feedback.
        //  * Calls the StartManeuver() method with the maneuver reference client and sets the maneuver running flag to true
        //  * if the maneuver is not already running.
        //  * 
        //  * @param feedback The feedback.
        //  * 
        //  * @return The node status.
        //  */
        // BT::NodeStatus onFeedback(const typename std::shared_ptr<const typename BT::RosActionNode<ActionT>::Feedback> feedback) override final;

        /**
         * @brief On halt callback. Sets the maneuver to not running.
         * 
         * @return void
         */
        void onHalt();

        static BT::PortsList providedManeuverActionNodePorts(BT::PortsList additional_ports={});

        /**
         * @brief How long a dispatch waits for a bounded recovery (the
         * reference-loss stop settles in about 2 s, its rebase within
         * /mission/reference_rebase_timeout_ms) before it fails.
         */
        static constexpr int kBoundedRecoveryWaitMs = 15000;

    private:
        /**
         * @brief The maneuver reference client.
         */
        iii_drone::control::maneuver::ManeuverReferenceClient::SharedPtr maneuver_reference_client_;

        /**
         * @brief Maneuver running flag.
         */
        iii_drone::utils::Atomic<bool> maneuver_running_ = false;

        // Set while a non-attached goal has authorized one Core successor but
        // has not yet received its goal-acceptance callback.
        bool goal_handoff_pending_ = false;
        // Since when this node waits, before dispatching, for a bounded
        // recovery (reference-loss stop and rebase) that owns the stream.
        std::optional<iii_drone::control::maneuver::StreamClock::time_point> waiting_for_recovery_since_;
        mutable bool successful_result_ownership_failed_ = false;

        // Fault injection (fault-* missions only): an injected CableLanding
        // abort reported ACCEPTED without sending a goal and reports
        // ACTION_ABORTED on the next tick.
        bool injected_abort_pending_ = false;

        /// The result of an injected fault instead of a dispatch, if one is
        /// armed for this maneuver in the active mode.
        std::optional<BT::NodeStatus> injectFaultInsteadOfDispatch();

        // Generated once per successful goal build, before ROS dispatch.
        // The client retains the identity after a matching stream commits.
        std::string pending_request_identity_;
        // The failed result's stable code and message (ManeuverReasonCode), for
        // the failure line; empty when the server sent none (a rejected goal).
        std::string failure_reason_code_;
        std::string failure_reason_;

        /**
         * @brief Sets the maneuver running flag to true and calls the StartManeuver() method with the maneuver reference client
         * if the maneuver is not already running.
         * 
         * @return bool True if the maneuver is started.
         */
        bool setManeuverRunning();

        std::string makeRequestIdentity() const;

        /**
         * @brief Sets the maneuver running flag to false and calls the StopManeuver() method with the maneuver reference client
         * if the maneuver is running. If stop_maneuver_after_timeout_ms is provided, the method will call the StopManeuverAfterTimeout() instead.
         * 
         * @param stop_maneuver_after_timeout_ms The timeout in milliseconds.
         */
        void setManeuverNotRunning(int stop_maneuver_after_timeout_ms = -1);

        /**
         * @brief Sets the maneuver running flag to false and calls the StopManeuver() method with the maneuver reference client
         * if the maneuver is running with the provided reference. If stop_maneuver_after_timeout_ms is provided, the method will call the StopManeuverAfterTimeout() instead.
         * 
         * @param reference The reference.
         * @param stop_maneuver_after_timeout_ms The timeout in milliseconds.
         */
        void setManeuverNotRunning(
            const iii_drone::control::Reference & reference,
            int stop_maneuver_after_timeout_ms = -1
        );

        void safeSetManeuverNotRunning(const char * context);

        void safeSetManeuverNotRunning(
            int stop_maneuver_after_timeout_ms,
            const char * context
        );

        void safeSetManeuverNotRunning(
            const iii_drone::control::Reference & reference,
            int stop_maneuver_after_timeout_ms,
            const char * context
        );

        /**
         * @brief Callback function to get final reference for subsequent hovering given the action result.
         * If provided, the function should return the final reference for subsequent hovering,
         * which will then be used as the hover reference. If not, the current state will be used as the hover reference.
         * 
         * @param wr The wrapped result.
         * 
         * @return The final reference for subsequent hovering.
         */
        std::function<iii_drone::control::Reference(const typename BT::RosActionNode<ActionT>::WrappedResult &)> get_final_reference_callback_ = nullptr;

    protected:
        void markSuccessfulResultOwnershipFailed() const;
        void clearLocalGoalBookkeeping();
        bool hasCurrentGoalIdentity() const { return !pending_request_identity_.empty(); }
        bool reportTerminalRetentionFailureForCurrentGoal();
        iii_drone::control::maneuver::ManeuverReferenceClient::TerminalHoldRetention
        retainCompletedTerminalHoldForCurrentGoal(int timeout_ms) const;
        /**
         * @brief Method to set the get_final_reference_callback_.
         * 
         * @param callback The callback function.
         */
        void setGetFinalReferenceCallback(std::function<iii_drone::control::Reference(const typename BT::RosActionNode<ActionT>::WrappedResult &)> callback);

        /**
         * @brief Whether a successful action result should stop the maneuver reference stream.
         *
         * Most maneuver nodes are terminal on success and should stop the active maneuver
         * reference stream. FTP blending is the exception: a successful blended segment
         * should let the next queued/near-immediate FTP inherit a live reference path.
         */
        virtual bool shouldStopManeuverOnSuccessfulResult(
            const typename BT::RosActionNode<ActionT>::WrappedResult & wr
        ) const;

        /** Opt in to request-bound completion for a successful empty result. */
        virtual bool shouldCompleteSuccessfulNoReferenceGoal() const;
        bool completeSuccessfulOwnedNoReferenceGoal();

        /**
         * @brief Build the concrete maneuver payload before the base stamps its
         * native request identity. Returning false prevents ROS dispatch.
         */
        virtual bool setManeuverGoal(typename ActionT::Goal & goal) = 0;

        /**
         * @brief Whether this goal may attach to an already-active maneuver reference stream.
         *
         * Normal maneuvers must call StartManeuver() and fail if another stream is
         * active. Blended FTP handoff deliberately keeps the stream active across
         * two BT nodes, so the following FTP may attach instead.
         */
        virtual bool shouldAttachToActiveManeuverStreamOnGoalAccepted() const;

        /**
         * @brief The name of the maneuver action node.
         */
        const std::string name_;

        const std::string action_endpoint_;

        /**
         * @brief Node pointer.
         */
        rclcpp::Node::SharedPtr node_ptr_;

    };

} // namespace behavior
}  // namespace iii_drone
