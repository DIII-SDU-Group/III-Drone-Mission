/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <iii_drone_mission/behavior/action_nodes/gripper_command_action_node.hpp>

#include <iii_drone_core/diagnostics/hil_trace.hpp>
#include <iii_drone_mission/mission/mission_exit.hpp>
#include <iii_drone_mission/mission/fault_injector.hpp>

using namespace iii_drone::behavior;
using namespace BT;

/*****************************************************************************/
// Implementation
/*****************************************************************************/

GripperCommandActionNode::GripperCommandActionNode(
    const std::string & name, 
    const NodeConfig & conf,
    const RosNodeParams & params
) : RosServiceNode<magnetic_charger_gripper_interfaces::srv::GripperCommand>(
        name, 
        conf, 
        params
),  node_ptr_(params.nh.lock()),
    service_endpoint_(params.default_port_value) { }

PortsList GripperCommandActionNode::providedPorts() {

    return providedBasicPorts({
        InputPort<gripper_command_t>("gripper_command"),
        OutputPort<gripper_command_response_t>("gripper_command_response")
    });

}

// log: once-per-goal
BT::NodeStatus GripperCommandActionNode::tick() {
    const bool dispatching = status() == BT::NodeStatus::IDLE;
    // Fault injection (fault-* missions only): a close command reported sent
    // that never reaches the charger/gripper node, for the close
    // verification before CableLanding to catch.
    if (dispatching) {
        gripper_command_t gripper_command = GRIPPER_COMMAND_OPEN;
        auto & injector = iii_drone::mission::FaultInjector::Instance();
        if (getInput("gripper_command", gripper_command) && gripper_command == GRIPPER_COMMAND_CLOSE &&
            injector.AnyArmed() && injector.Take(iii_drone::mission::FaultKind::GripperCloseNotSent)) {
            RCLCPP_WARN(
                node_ptr_->get_logger(),
                "FAULT INJECTION gripper_close_not_sent: %s: not sending the gripper close command, reporting it sent",
                name().c_str()
            );
            setOutput("gripper_command_response", GRIPPER_COMMAND_RESPONSE_SUCCESS);
            return BT::NodeStatus::SUCCESS;
        }
    }
    return iii_drone::mission::guardMissionDispatch(
        dispatching,
        [this]() { return RosServiceNode<magnetic_charger_gripper_interfaces::srv::GripperCommand>::tick(); },
        [this]() {
            RCLCPP_INFO(
                node_ptr_->get_logger(),
                "GripperCommandActionNode::tick(): %s: Mission Exit, not sending gripper command",
                name().c_str()
            );
            return BT::NodeStatus::FAILURE;
        }
    );
}

bool GripperCommandActionNode::setRequest(Request::SharedPtr & request) {

    auto event = iii_drone::diagnostics::HilTrace::event("bt_service_request_attempt");
    event.text("node", name());
    event.text("endpoint", service_endpoint_);
    event.commit();

    RCLCPP_DEBUG(
        node_ptr_->get_logger(),
        "GripperCommandActionNode::setRequest(): Setting request"
    );

    gripper_command_t gripper_command;

    getInput("gripper_command", gripper_command);
    
    switch (gripper_command) {

        case GRIPPER_COMMAND_OPEN:
            RCLCPP_DEBUG(
                node_ptr_->get_logger(),
                "GripperCommandActionNode::setRequest(): Opening gripper"
            );
            request->gripper_command = request->GRIPPER_COMMAND_OPEN;
            break;

        case GRIPPER_COMMAND_CLOSE:
            RCLCPP_DEBUG(
                node_ptr_->get_logger(),
                "GripperCommandActionNode::setRequest(): Closing gripper"
            );
            request->gripper_command = request->GRIPPER_COMMAND_CLOSE;
            break;

        default:
            RCLCPP_ERROR(
                node_ptr_->get_logger(),
                "GripperCommandActionNode::setRequest(): Invalid gripper command"
            );
            return false;

    }

    return true;

}

NodeStatus GripperCommandActionNode::onResponseReceived(const Response::SharedPtr & response) {

    const bool success = response->gripper_command_response ==
        magnetic_charger_gripper_interfaces::srv::GripperCommand::Response::GRIPPER_COMMAND_RESPONSE_SUCCESS;
    auto event = iii_drone::diagnostics::HilTrace::event("bt_service_response");
    event.text("node", name());
    event.text("endpoint", service_endpoint_);
    event.boolean("success", success);
    event.text("bt_status", success ? "SUCCESS" : "FAILURE");
    event.number("response_code", response->gripper_command_response);
    event.commit();

    switch (response->gripper_command_response) {

        case magnetic_charger_gripper_interfaces::srv::GripperCommand::Response::GRIPPER_COMMAND_RESPONSE_SUCCESS:
            RCLCPP_DEBUG(
                node_ptr_->get_logger(),
                "GripperCommandActionNode::onResponseReceived(): Gripper command success"
            );
            setOutput("gripper_command_response", GRIPPER_COMMAND_RESPONSE_SUCCESS);
            return NodeStatus::SUCCESS;

        case magnetic_charger_gripper_interfaces::srv::GripperCommand::Response::GRIPPER_COMMAND_RESPONSE_INVALID_COMMAND:
            RCLCPP_DEBUG(
                node_ptr_->get_logger(),
                "GripperCommandActionNode::onResponseReceived(): Gripper command invalid"
            );
            setOutput("gripper_command_response", GRIPPER_COMMAND_RESPONSE_INVALID_COMMAND);
            return NodeStatus::FAILURE;

        case magnetic_charger_gripper_interfaces::srv::GripperCommand::Response::GRIPPER_COMMAND_RESPONSE_ERROR:
            RCLCPP_WARN(
                node_ptr_->get_logger(),
                "GripperCommandActionNode::onResponseReceived(): %s: Gripper command error: %s",
                name().c_str(),
                response->message.c_str()
            );
            setOutput("gripper_command_response", GRIPPER_COMMAND_RESPONSE_ERROR);
            return NodeStatus::FAILURE;

        case magnetic_charger_gripper_interfaces::srv::GripperCommand::Response::GRIPPER_COMMAND_RESPONSE_TIMEOUT:
            RCLCPP_WARN(
                node_ptr_->get_logger(),
                "GripperCommandActionNode::onResponseReceived(): %s: Gripper command timeout: %s",
                name().c_str(),
                response->message.c_str()
            );
            setOutput("gripper_command_response", GRIPPER_COMMAND_RESPONSE_TIMEOUT);
            return NodeStatus::FAILURE;

        default:
            // REFUSED (4): the charger/gripper node's OPEN gate; message
            // names the failed condition.
            RCLCPP_WARN(
                node_ptr_->get_logger(),
                "GripperCommandActionNode::onResponseReceived(): %s: gripper command refused or failed (response %u): %s",
                name().c_str(),
                static_cast<unsigned int>(response->gripper_command_response),
                response->message.c_str()
            );

            return NodeStatus::FAILURE;

    }

}
