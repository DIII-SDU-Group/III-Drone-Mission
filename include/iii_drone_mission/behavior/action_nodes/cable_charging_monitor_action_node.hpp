#pragma once

/*****************************************************************************/
// Includes
/*****************************************************************************/

/*****************************************************************************/
// Std:

#include <memory>

/*****************************************************************************/
// ROS2:

#include <rclcpp/rclcpp.hpp>

/*****************************************************************************/
// III-Drone-Configuration:

#include <iii_drone_configuration/configuration.hpp>

/*****************************************************************************/
// III-Drone-Interfaces:

#include <magnetic_charger_gripper_interfaces/msg/charger_status.hpp>

/*****************************************************************************/
// III-Drone-Mission:

#include <iii_drone_mission/behavior/latest_message_subscription.hpp>
#include <std_msgs/msg/float32.hpp>

/*****************************************************************************/
// BT.CPP:

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_cpp/blackboard.h>

/*****************************************************************************/
// Class:
/*****************************************************************************/

namespace iii_drone {
namespace behavior {

    class CableChargingMonitorActionNode : public BT::StatefulActionNode {
    public:
        CableChargingMonitorActionNode(
            const std::string & name,
            const BT::NodeConfig & config,
            std::shared_ptr<rclcpp::Node> node,
            iii_drone::configuration::Configuration::SharedPtr configuration,
            BT::Blackboard::Ptr global_blackboard
        );

        static BT::PortsList providedPorts();

        BT::NodeStatus onStart() override;
        BT::NodeStatus onRunning() override;
        void onHalted() override;

    private:
        std::shared_ptr<rclcpp::Node> node_;
        iii_drone::configuration::Configuration::SharedPtr configuration_;
        BT::Blackboard::Ptr global_blackboard_;
        LatestMessageSubscription<magnetic_charger_gripper_interfaces::msg::ChargerStatus> charger_status_;
        LatestMessageSubscription<std_msgs::msg::Float32> battery_voltage_;
        bool stop_voltage_logged_ = false;
        rclcpp::Time start_time_;

        double parameterOr(const std::string & name, double fallback) const;
        bool boolParameterOr(const std::string & name, bool fallback) const;
        bool blackboardBool(const std::string & key, bool fallback) const;
        BT::NodeStatus evaluateChargingState();
    };

} // namespace behavior
} // namespace iii_drone
