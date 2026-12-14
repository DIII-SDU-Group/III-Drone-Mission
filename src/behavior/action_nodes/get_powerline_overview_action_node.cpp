/*****************************************************************************/
// Includes
/*****************************************************************************/

#include <iii_drone_mission/behavior/action_nodes/get_powerline_overview_action_node.hpp>

using namespace iii_drone::behavior;
using namespace BT;

/*****************************************************************************/
// Implementation
/*****************************************************************************/

GetPowerlineOverviewActionNode::GetPowerlineOverviewActionNode(
    const std::string & name, 
    const NodeConfig & conf,
    const RosNodeParams & params
) : RosServiceNode<iii_drone_interfaces::srv::GetPowerlineOverview>(
        name, 
        conf, 
        params
),  node_ptr_(params.nh.lock()) { }

PortsList GetPowerlineOverviewActionNode::providedPorts() {

    return providedBasicPorts({
        OutputPort<iii_drone_interfaces::msg::Powerline>("stored_powerline"),
        OutputPort<iii_drone_interfaces::msg::LocalFrameOrigin>(
            "stored_powerline_origin",
            "The PX4 EKF origin the stored powerline's world coordinates are in."
        )
    });

}

bool GetPowerlineOverviewActionNode::setRequest(Request::SharedPtr & request) {
    (void)request;

    RCLCPP_INFO(
        node_ptr_->get_logger(),
        "GetPowerlineOverviewActionNode::setRequest(): Setting request"
    );

    return true;

}

NodeStatus GetPowerlineOverviewActionNode::onResponseReceived(const Response::SharedPtr & response) {

    if (!response->success) {

        RCLCPP_ERROR(
            node_ptr_->get_logger(),
            "GetPowerlineOverviewActionNode::onResponseReceived(): No usable powerline overview: %s",
            response->message.empty() ? "the provider gave no reason" : response->message.c_str()
        );

        return NodeStatus::FAILURE;
    }

    if (!response->world_origin.valid) {
        RCLCPP_ERROR(
            node_ptr_->get_logger(),
            "GetPowerlineOverviewActionNode::onResponseReceived(): The powerline overview came without a valid PX4 origin; refusing it"
        );
        return NodeStatus::FAILURE;
    }

    RCLCPP_INFO(
        node_ptr_->get_logger(),
        "GetPowerlineOverviewActionNode::onResponseReceived(): Powerline overview received: %s",
        response->message.c_str()
    );

    setOutput("stored_powerline", response->stored_powerline);
    setOutput("stored_powerline_origin", response->world_origin);

    return NodeStatus::SUCCESS;

}
